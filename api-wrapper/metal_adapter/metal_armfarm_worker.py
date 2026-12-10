#!/usr/bin/env python3
"""Persistent, serialized Metal session using commissioned SDK and scene guards."""

import contextlib
from collections import deque
import json
import hashlib
import math
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import threading
import time

from metal_actuator_current_gate import ActuatorCurrentMonitor, JointCurrentPrelimit
from metal_armfarm_bridge import UNPACK_FIELDS, command_admission, error, stop_generation
from metal_motion_audio import MotionAudio
from metal_motion_guard import MotionRouteGuard, RouteCollision, CameraTableClearanceRejected, OperatingBoundRejected
from emma_joint_profile import FOLD, JOINT_LIMITS_DEG, ROOT, fold_issue
from metal_station_arm import ENABLE_FEEDBACK_TIMEOUT_S, IncompleteEnabledFeedback, StationArm
from metal_park_profiles import fold_departure_waypoints
from metal_pair_barrier import check_start, prepare_member
from metal_pair_coordinator import CheckedPath, WorkerLease, connect_to_broker, receive_worker_command, transmit
from metal_peer_state import StationMotionLease, other_arm, read_peer, closed_gripper_lookup_angle
from metal_settings import load_session_settings
from normalized_gripper import MetalStrokeGripper
from metal_motion_trace import MotionTrace
from metal_rental_prepare import OPERATION as RENTAL_PREPARE, invalidate as invalidate_prepared, save as save_prepared


def vendor_ik_error(preview):
    """Retain bounded solver evidence; a timed-out search does not prove infeasibility."""
    stderr = (preview.stderr or '').strip()
    diagnostic = dict(solver_exit_code=preview.returncode,
                      solver_stderr=stderr[:512],
                      solver_stderr_truncated=len(stderr) > 512,
                      solution_record_present=bool(re.search(
                          r'solution_joint_rad\s*\[([^]]+)\]', preview.stdout or '')))
    return ValueError('Vendor IK rejected the requested position and orientation; '
                      'solver_report=' + json.dumps(diagnostic, ensure_ascii=True))


class Paused(RuntimeError):
    pass


class SchedulingDelayed(Paused):
    pass


class TrackingLag(Paused):
    pass


def paused_response(exc, *, hold_confirmed, enabled, fault):
    """Describe known streaming interruptions only after a confirmed safe hold."""
    response = error('paused', str(exc))
    code = {SchedulingDelayed:'scheduling_delayed', TrackingLag:'tracking_lag'}.get(type(exc))
    if code is not None and hold_confirmed is True and enabled is True and not fault:
        response['warning'] = dict(code=code, severity='warning', message=str(exc),
                                   hold_confirmed=True, recovery_required=False,
                                   resume_required=True)
    return response


class ResumeRequired(ValueError):
    """Existing paused guard rejected this operation before controller writes."""
    pass


class PreparationUnavailable(ValueError):
    """Private readiness failed; never enter an actuator recovery/hold path."""
    pass


class PairHoldAcknowledged(Paused):
    pass


class StaleStop(ValueError):
    pass


class FoldRequired(ValueError):
    pass


def confirmed_stationary_hold(samples):
    """Require a continuous 200 ms window within two X0 joint encoder counts."""
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < .2:
        return False
    for previous, current in zip(samples, list(samples)[1:]):
        if not 0 < current[0] - previous[0] <= .06:
            return False
    for _, joints, velocity in samples:
        if (len(joints) != 6 or len(velocity) != 6
                or not all(math.isfinite(q) for q in joints)
                or not all(abs(v) < .02 for v in velocity)):
            return False
    two_counts = 2 * (2 * 6.28 / 65535)
    return all(max(axis) - min(axis) <= two_counts for axis in zip(*(s[1] for s in samples)))


def confirmed_gripper_hold(samples, target):
    """A stopped jaw must settle near its cancellation target, not its old goal."""
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < .2:
        return False
    if any(not 0 < b[0] - a[0] <= .06 for a, b in zip(samples, list(samples)[1:])):
        return False
    if any(not math.isfinite(p) or not math.isfinite(v) or abs(v) >= .02
           or abs(p - target) > 2. for _, p, v in samples):
        return False
    return max(p for _, p, _ in samples) - min(p for _, p, _ in samples) <= 1.


def stable_gripper_contact(samples, hold_target_a, soft_limit_a):
    """Recognize a stationary loaded plateau near the target, not a verified grasp."""
    if len(samples) < 6 or samples[-1][0] - samples[0][0] < .5:
        return False
    if (not math.isfinite(hold_target_a) or hold_target_a <= 0 or
            not math.isfinite(soft_limit_a) or soft_limit_a <= hold_target_a or
            any(not all(math.isfinite(v) for v in sample) for sample in samples)):
        return False
    strokes = [sample[1] for sample in samples]
    currents = [sample[2] for sample in samples]
    return (max(strokes) - min(strokes) <= 1. and
            min(currents) >= max(.5, .9 * hold_target_a) and
            max(currents) < soft_limit_a and
            max(currents) - min(currents) <= .1 * hold_target_a)


def target_pose(target):
    """Wood-frame gripper pose: link6 +X points along the tool approach axis."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    if not isinstance(target, dict) or target.get('frame') != 'wood':
        raise ValueError('target.frame must be wood')
    xyz = target.get('position_mm')
    if (not isinstance(xyz, list) or len(xyz) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in xyz)):
        raise ValueError('target.position_mm must contain three finite coordinates')
    orientation = target.get('orientation')
    if not isinstance(orientation, dict) or orientation.get('mode') not in ('downward', 'tilted', 'matrix'):
        raise ValueError('Supply downward spin, tilted, or matrix orientation')
    if orientation['mode'] == 'matrix':
        rotation = np.asarray(orientation.get('rotation'), dtype=float)
        if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
            raise ValueError('orientation.rotation must be a proper 3x3 rotation matrix')
        return np.array(xyz), rotation
    spin = orientation.get('spin_deg')
    if type(spin) not in (int, float) or not math.isfinite(spin):
        raise ValueError('orientation.spin_deg must be finite')
    angle = math.radians(spin)
    x_axis = [0., 0., -1.]
    y_axis = [math.cos(angle), math.sin(angle), 0.]
    rotation = np.column_stack((x_axis, y_axis, np.cross(x_axis, y_axis)))
    if orientation['mode'] == 'tilted':
        tilt = orientation.get('tilt_deg')
        azimuth = orientation.get('tilt_azimuth_deg')
        if (type(tilt) not in (int, float) or not math.isfinite(tilt)
                or not 0 <= tilt <= 180):
            raise ValueError('orientation.tilt_deg must be in [0,180]')
        if type(azimuth) not in (int, float) or not math.isfinite(azimuth):
            raise ValueError('orientation.tilt_azimuth_deg must be finite')
        bearing = math.radians(azimuth)
        axis = np.array([math.sin(bearing), -math.cos(bearing), 0.])
        rotation = Rotation.from_rotvec(axis * math.radians(tilt)).as_matrix() @ rotation
    return np.array(xyz), rotation


def tool_relative_target(wood_T_link6, jaw_tip_link6_m, adjustment):
    """A small delta in link6 axes: +X forward, +Y right, +Z up."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    if not isinstance(adjustment, dict):
        raise ValueError('adjustment must be an object')
    values = [adjustment.get(name, 0.) for name in
              ('forward_mm', 'right_mm', 'up_mm', 'spin_deg')]
    if any(type(value) not in (int, float) or not math.isfinite(value)
           for value in values):
        raise ValueError('Tool-relative adjustments must be finite numbers')
    if any(abs(value) > 25 for value in values[:3]) or abs(values[3]) > 10:
        raise ValueError('One tool-relative step is limited to 25 mm per axis and 10 degrees spin')
    transform = np.asarray(wood_T_link6, dtype=float)
    tip = np.asarray(jaw_tip_link6_m, dtype=float)
    if transform.shape != (4, 4) or tip.shape != (3,) or not np.isfinite(transform).all():
        raise ValueError('Invalid measured tool transform')
    rotation = transform[:3, :3]
    xyz_mm = (transform[:3, 3] + rotation @ tip) * 1000 + rotation @ np.asarray(values[:3])
    new_rotation = rotation @ Rotation.from_euler('x', values[3], degrees=True).as_matrix()
    return dict(position_mm=xyz_mm.tolist(), frame='wood',
                orientation=dict(mode='matrix', rotation=new_rotation.tolist()))


def maintain_measured_target(target, transform):
    """Resolve the mode-only request using trusted, measured wood-frame FK."""
    import numpy as np
    fields={'position_mm','frame','orientation'}
    if (type(target) is not dict or set(target) not in (fields,fields|{'motion_envelope'})
            or 'motion_envelope' in target and target['motion_envelope'] != 'short_translation'
            or target['orientation'] != {'mode':'maintain'}):
        raise ValueError('Maintain orientation accepts only mode=maintain and a Cartesian position')
    transform = np.asarray(transform,dtype=float)
    if transform.shape != (4,4) or not np.isfinite(transform).all():
        raise ValueError('Measured FK must be a finite 4x4 transform')
    resolved = dict(target,orientation=dict(mode='matrix',rotation=transform[:3,:3].tolist()))
    target_pose(resolved)  # Reuse the existing position/rotation validation.
    return resolved


class ShortTranslationEnvelope:
    """Opt-in owner-fixed limits, supplementing every existing motion guard.

    A fresh move has its own measured origin; no preview route is trusted for
    execution. Inputs never include a caller-supplied path or numeric limits.
    The 5 mm nominal segment has a 0.5 mm capsule (so commanded displacement
    can reach 5.5 mm). Checked feedback is discrete, not a continuous physical
    travel guarantee. Preflight rejects without writing; runtime violations
    take the ordinary measured-hold/fault path, never a historical rollback.
    """
    def __init__(self,bounds,start,target):
        import numpy as np
        from scipy.spatial.transform import Rotation
        self.np,self.Rotation,self.bounds=np,Rotation,bounds
        self.start=self._joints(start)
        self.origin=np.asarray(bounds.check(self.start),dtype=float)
        if self.origin.shape!=(3,) or not np.isfinite(self.origin).all():
            raise ValueError('Short translation requires finite calibrated XYZ')
        transform=bounds.link6_transform_wood(self.start)
        self.rotation=np.asarray(transform[:3,:3],dtype=float)
        maintain_measured_target(target,transform)
        self.delta=np.asarray(target['position_mm'],dtype=float)-self.origin
        if float(np.linalg.norm(self.delta)) > 5.+1e-6:
            raise ValueError('Short translation target exceeds 5 mm from its measured start')
        self.check_point(self.start)
        self.route_digest=None;self.execution_start=None
        self.command_hash=hashlib.sha256();self.command_count=0;self.measured_count=0
        self.command_max=0.;self.measured_max=0.;self.command_travel=0.;self.measured_travel=0.
        self.last_command_xyz=self.origin.copy();self.last_measured_xyz=self.origin.copy()

    def _joints(self,joints):
        np=self.np
        if (not isinstance(joints,(list,tuple,np.ndarray)) or len(joints)!=6
                or any(not isinstance(v,(int,float,np.integer,np.floating))
                       or isinstance(v,(bool,np.bool_)) or not math.isfinite(v) for v in joints)):
            raise ValueError('Short translation requires six finite joint values')
        return np.asarray(joints,dtype=float)

    def check_point(self,joints):
        np=self.np;q=self._joints(joints)
        if any(not lo<=math.degrees(value)<=hi for value,(lo,hi) in zip(q,JOINT_LIMITS_DEG)):
            raise ValueError('Short translation exceeds the installed joint limits')
        if float(max(abs(q-self.start))) > math.radians(3.)+1e-10:
            raise ValueError('Short translation exceeds 3 degrees from its measured start')
        xyz=np.asarray(self.bounds.check(q),dtype=float)
        if xyz.shape!=(3,) or not np.isfinite(xyz).all():
            raise ValueError('Short translation FK position is invalid')
        length2=float(self.delta@self.delta)
        fraction=0. if length2==0 else min(1.,max(0.,float((xyz-self.origin)@self.delta)/length2))
        if float(np.linalg.norm(xyz-(self.origin+fraction*self.delta))) > .5+1e-6:
            raise ValueError('Short translation leaves its 0.5 mm straight-segment corridor')
        rotation=self.bounds.link6_transform_wood(q)[:3,:3]
        if self.Rotation.from_matrix(self.rotation.T@rotation).magnitude() > math.radians(1.)+1e-10:
            raise ValueError('Short translation rotates more than 1 degree from measured orientation')

    def check_route(self,route):
        if not isinstance(route,(list,tuple)) or not 1<=len(route)<=1024:
            raise ValueError('Short translation requires a bounded complete route')
        previous=self._joints(route[0]);self.check_point(previous)
        for point in route[1:]:
            point=self._joints(point)
            self.check_point(point)
            count=max(1,math.ceil(float(max(abs(point-previous)))/math.radians(.25)))
            for fraction in self.np.linspace(0.,1.,count+1):self.check_point(previous+(point-previous)*fraction)
            previous=point

    def runtime_check(self,route,phase='runtime_route'):
        try:self.check_route(route)
        except (ValueError,TypeError,OverflowError) as exc:
            trace = getattr(self, 'trace', None)
            if trace is not None:
                trace.add('guard_failure', guard_phase=phase,
                          route=route, error=str(exc)[:512])
            # Input rejection after movement begins must enter measured hold,
            # not leave the last SDK target running or attempt a rollback.
            raise RuntimeError('Short translation runtime guard: '+str(exc)) from exc

    def bind_route(self,route):
        if self.route_digest is not None:raise ValueError('Short translation route is already bound')
        points=[self._joints(q).tolist() for q in route]
        self.route_digest=hashlib.sha256(json.dumps(points,separators=(',',':'),allow_nan=False).encode()).hexdigest()
        self.execution_start=points[0]

    def record_measurement(self,joints):
        self.runtime_check([list(joints)],phase='measured_feedback')
        xyz=self.np.asarray(self.bounds.check(joints))
        self.measured_count+=1
        self.measured_max=max(self.measured_max,float(self.np.linalg.norm(xyz-self.origin)))
        self.measured_travel+=float(self.np.linalg.norm(xyz-self.last_measured_xyz))
        self.last_measured_xyz=xyz.copy()

    def record_command(self,joints):
        self.runtime_check([list(joints)],phase='commanded_setpoint')
        xyz=self.np.asarray(self.bounds.check(joints))
        self.command_count+=1
        self.command_max=max(self.command_max,float(self.np.linalg.norm(xyz-self.origin)))
        self.command_travel+=float(self.np.linalg.norm(xyz-self.last_command_xyz))
        self.last_command_xyz=xyz.copy()
        self.command_hash.update(json.dumps(self._joints(joints).tolist(),separators=(',',':'),allow_nan=False).encode()+b'\n')

    def receipt(self,*,executed=False):
        return dict(name='short_translation',protocol=1,executed=executed,
            anchor_start_rad=self.start.tolist(),checked_route_start_rad=self.execution_start,
            origin_mm=self.origin.tolist(),target_mm=(self.origin+self.delta).tolist(),
            limits=dict(target_distance_mm=5.,corridor_radius_mm=.5,joint_delta_deg=3.,orientation_delta_deg=1.),
            checked_waypoint_route_sha256=self.route_digest,commanded_setpoints_sha256=self.command_hash.hexdigest(),
            commanded_setpoint_count=self.command_count,checked_feedback_reads=self.measured_count,
            max_commanded_displacement_mm=self.command_max,max_sampled_displacement_mm=self.measured_max,
            commanded_setpoint_travel_mm=self.command_travel,sampled_travel_mm=self.measured_travel,
            sampled_basis='fresh raw snapshot reads; retained frames may repeat; not continuous travel',
            route_digest_basis='JSON six-joint rad waypoint lists, compact separators; SHA256',
            command_digest_basis='compact JSON six-joint rad setpoint list plus newline per SDK target call')

    @staticmethod
    def runtime_sample(motor):
        try:return motor.measured_enabled_sample()
        except (ValueError,TypeError,RuntimeError) as exc:
            trace = getattr(motor, 'motion_trace', None)
            if trace is not None:
                trace.add('guard_failure', guard_phase='fresh_measured_feedback', error=str(exc)[:512])
            raise RuntimeError('Short translation measured feedback unavailable') from exc


def cartesian_candidate(side, frame_path, urdf, bounds, limits, target, start, departure):
    """Generate the candidate checked by the live scene guard before use."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    xyz, wood_rotation = target_pose(target)
    bounds.check_xyz(xyz)
    frame = json.loads(frame_path.read_text())
    base_t_wood = np.linalg.inv(np.asarray(frame[f'wood_T_{side}_base']))
    model_xyz = xyz.copy()
    correction = [0., 0., 0.]
    rotation = base_t_wood[:3, :3] @ wood_rotation
    tip = np.asarray(frame[f'{side}_link6_T_jaw_midpoint_translation_m'])
    pose = np.r_[(base_t_wood @ np.r_[np.asarray(model_xyz) / 1000, 1])[:3] - rotation @ tip,
                 Rotation.from_matrix(rotation).as_euler('xyz')]
    seed = departure[-1] if departure else start
    offsets = bounds.model_offsets_rad
    preview = subprocess.run([str(Path.home() / 'preview-metal-xyz'), str(urdf),
                              *map(str, np.asarray(seed) + offsets), *map(str, pose)],
                             capture_output=True, text=True, timeout=15)
    match = re.search(r'solution_joint_rad\s*\[([^]]+)\]', preview.stdout)
    if preview.returncode or match is None:
        raise vendor_ik_error(preview)
    joints = np.fromstring(match[1], sep=',') - offsets
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise ValueError('Vendor IK returned invalid joints')
    if any(not lo <= math.degrees(q) <= hi for q, (lo, hi) in zip(joints, limits)):
        raise ValueError('IK target is outside SDK limits')
    route = list(departure) + [joints.tolist()]
    return dict(target=target, joint_deg=list(map(math.degrees, joints)), route=route,
                correction_mm=list(correction), start_rad=list(start))


class Session:
    def _idle_feedback_context(self):
        if (not self.enabled or self.fault or self.state not in ('fold','holding')
                or self.current_monitor is None or self.current_monitor.fault is not None
                or self.current_monitor.soft_trip or self.lease is None
                or self.stop_path.exists() or self.gripper_target_active
                or self.motion_trace is not None or self.prepared_binding is not None):
            return False
        self.lease.check()
        return True

    def _idle_feedback_event(self, kind):
        try:
            text=json.dumps(dict(event='stationary_feedback_grace',arm=self.side,phase=kind,maximum_age_ms=1000))
            print(text,file=sys.stderr,flush=True)
            self.motor.recording.event(text)
        except (OSError,ValueError,TypeError,AttributeError):pass

    def idle_sample(self):
        """Track qualified idle evidence without changing the strict sample API."""
        result=self.sample()
        pending=getattr(self,'_idle_feedback_pending',False)
        try:
            if self.stop_path.exists():
                self._idle_full_feedback=None;self._idle_feedback_pending=False
                return result  # Preserve the existing priority Stop path below.
            if not self._idle_feedback_context():raise ValueError('Not an eligible idle controller')
            sample=self.passive_park_sample()
            now=time.monotonic()
            previous=getattr(self,'_idle_full_feedback',None)
            position=tuple(sample['joints_rad'])+(sample['gripper']['position_rad'],)
            if pending and (previous is None or not 0<=now-previous[0]<=1.0
                    or max(abs(a-b) for a,b in zip(position,previous[1]))>2*(2*6.28/65535)):
                raise ValueError('Stationary feedback recovery changed or expired')
            self._idle_full_feedback=(now,position)
            self._idle_feedback_pending=False
            if pending:self._idle_feedback_event('recovered')
        except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError) as exc:
            self._idle_full_feedback=None
            if pending:raise RuntimeError('Stationary feedback grace could not recover safely') from exc
        return result

    def defer_idle_feedback(self):
        """Idle-only bounded wait; never qualify stale data or write a new target."""
        try:
            previous=getattr(self,'_idle_full_feedback',None);now=time.monotonic();wall=time.time()
            if previous is None or not 0<=now-previous[0]<=1.0 or not self._idle_feedback_context():return False
            codes=list(self.motor.sdk.GetJointErrorCode())
            if len(codes)!=7 or any(type(code)is not int or code!=1 for code in codes):return False
            raw=self.motor.feedback.raw_snapshot()
            if type(raw)is not dict or set(raw)!=set(range(1,8)):return False
            fresh=0;joints=[]
            for i in range(1,8):
                stamp,payload=raw[i]
                if (type(stamp)not in(int,float)or not math.isfinite(stamp)or not 0<=wall-stamp<=1.0
                        or type(payload)is not bytes or len(payload)!=8 or payload[0]!=0x10+i):return False
                fresh+=wall-stamp<=.5
                decoded=self.motor.recording.feedback_decoder(self.motor.bus,0x10+i,payload)
                if(type(decoded)is not dict or decoded.get('id')!=i or decoded.get('status')!=1
                        or decoded.get('connected')is not True or decoded.get('faults')!=[]
                        or any(type(decoded.get(k))not in(int,float)or not math.isfinite(decoded[k])for k in('current_a','temperature_c'))
                        or abs(decoded['current_a'])>=self.current_monitor.limits[i-1].instant_a):return False
                q=(int.from_bytes(payload[1:3],'big')/65535*2-1)*6.28
                velocity=(((payload[3]<<4)|(payload[4]>>4))/4095*2-1)*(10 if i<=4 else 30)
                if abs(velocity)>=.02:return False
                if i<=6:
                    if not self.limits[i-1][0]<=math.degrees(q)<=self.limits[i-1][1]:return False
                    joints.append(q)
                else:
                    angles=self.motor.recording.gripper_angles
                    lookup=closed_gripper_lookup_angle(q,angles)
                    if not -.055<=lookup<=angles[-1]+.5:return False
                    joints.append(q)
            if not fresh or max(abs(a-b)for a,b in zip(joints,previous[1]))>2*(2*6.28/65535):return False
            for name,field in (('GetJointPosition','position'),('GetJointVelocity','velocity'),('GetMotorCurrent','current')):
                values=list(getattr(self.motor.sdk,name)())
                if len(values)!=7 or any(type(v)not in(int,float)or not math.isfinite(v)for v in values):return False
                if field=='position'and(any(not lo<=math.degrees(q)<=hi for q,(lo,hi)in zip(values[:6],self.limits))or not 0<=values[6]<=80):return False
                if field=='velocity'and any(abs(v)>=.02 for v in values):return False
                if field=='current'and any(abs(v)>=limit.instant_sdk for v,limit in zip(values,self.current_monitor.limits)):return False
            if not getattr(self,'_idle_feedback_pending',False):
                self._idle_feedback_pending=True
                # The stationary SDK target is already active. Without fresh
                # seven-motor proof, hold() cannot confirm a replacement:
                # retain that target, write nothing, and manufacture no ACK.
                self._idle_feedback_event('entered')
            return True
        except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError,IndexError):return False

    def poll_idle(self):
        try:
            self.idle_sample()
            if not self.stop_path.with_suffix('.ack').exists():self.check_stop()
        except Paused:
            self.state='holding';self.paused=True
            self.hold_and_acknowledge()
        except (OSError,RuntimeError) as exc:
            if isinstance(exc,IncompleteEnabledFeedback) and self.defer_idle_feedback():return
            self.invalidate_preparation()
            self.fault=str(exc);self.state='fault'
            self.hold()
            self.persist_startup_fault()
            self.audio.fault()

    def persist_startup_fault(self):
        """Called AFTER protective hold; never put disk I/O before the stop."""
        if getattr(self,'fault',None) and not getattr(self,'_startup_fault_persisted',False):
            try:
                from metal_startup_policy import StartupPolicy
                StartupPolicy(Path.home()/'armfarm/profiles/motor-startup',self.side).fault()
                self._startup_fault_persisted=True
            except (OSError,ValueError):
                # Never suppress existing hold/stop handling. The broker's
                # durable active-session marker also fences an uncertain reboot.
                print('Startup fault latch unavailable; operator review required',file=sys.stderr,flush=True)

    @staticmethod
    def collision_stroke(stroke):
        """Model bounded feedback drift at the calibrated operating endpoint."""
        if not math.isfinite(stroke) or not -2 <= stroke <= 82:
            raise RuntimeError('Gripper stroke feedback is far outside its calibrated range')
        return min(80., max(0., stroke))

    def __init__(self, side, stop_path):
        self.side, self.stop_path = side, Path(stop_path)
        self.state = 'disabled'
        self.enabled = False
        self.fault = None
        self.fault_stop_retries = 0
        self.fault_stop_feedback_lost = False
        self.paused = False
        self.lease = None
        self.guard = None
        self.motor = None
        self.current_monitor = None
        self.command_lock = threading.RLock()
        self.feedback_lock = threading.Lock()
        self.watch_stop = threading.Event()
        self.watch_thread = None
        self.history = []
        self.last_target = None
        self.confirmed_pose = None
        self.gripper_target_active = False
        self.gripper_stop_stroke = None
        self.audio = MotionAudio(announce_motion=(Path.home() / 'metal-audio/physical-only').is_file())
        self.audio.start_voice = 'right_move' if side == 'right' else 'move'
        self.profile, self.settings = load_session_settings()
        self.motion_trace = None
        self.prepared_binding = None
        self.park_confirmation = None
        self.park_hold_generation = None
        self.owner_prepared = False

    def invalidate_preparation(self):
        if not hasattr(self, 'stop_path') or getattr(self, 'side', None) not in ('left', 'right'):
            return
        try:
            with command_admission(self.stop_path.parent):
                invalidate_prepared(self.stop_path.parent, self.side, os.getpid())
        except (OSError, ValueError):
            pass  # Unavailable metadata must never suppress an existing hold/fault.

    def qualify_owner_park_anchor(self, expected_generation, *, commissioned_park=False):
        """Qualify passive feedback after Enable or a successful controlled Park."""
        from metal_session_recording import normalize_motor_feedback
        self.owner_prepared = False
        self.park_confirmation = None
        self.park_hold_generation = None
        prepared = getattr(self, 'prepared_binding', None)
        commissioned_pose = None; departure = None
        samples = deque()
        deadline = time.monotonic() + 1.  # Existing measured-hold budget/cadence.
        while time.monotonic() < deadline:
            self.check_stop()
            self.lease.check()
            if (not self.enabled or self.paused or self.fault or self.current_monitor.fault is not None
                    or getattr(self.current_monitor,'soft_trip',None)):
                raise ValueError('Post-enable stationary confirmation unavailable')
            sample = normalize_motor_feedback(self.motor.bus,self.motor.feedback.raw_snapshot(),
                self.motor.recording.gripper_angles,self.motor.recording.feedback_decoder,
                self.motor.recording.provenance['os_boot_id'],now=time.time(),monotonic=time.monotonic())
            now = time.monotonic()
            q = sample['joints_rad']; velocity = [motor['velocity_rad_s'] for motor in sample['motors']]
            if (any(motor['status']!=1 for motor in sample['motors']) or max(map(abs,velocity))>=.02
                    or any(not lo<=math.degrees(joint)<=hi for joint,(lo,hi) in zip(q,self.limits))):
                samples.clear()
            else:
                self.require_folded_start([*q,sample['gripper']['stroke_mm']])
                samples.append((now,tuple(q),tuple(velocity[:6])))
                while len(samples)>1 and now-samples[1][0]>=.2:samples.popleft()
                if confirmed_stationary_hold(samples):
                    if commissioned_park and commissioned_pose is None:
                        commissioned_pose = [*q,sample['gripper']['stroke_mm']]
                        # Reuse the SAME initial-enable forward/reverse guarded
                        # corridor commissioning, outside Stop's admission lock.
                        departure = self.checked_fold_departure(commissioned_pose)
                        samples.clear()
                        deadline = time.monotonic()+1.  # Same fresh-window budget after normal route checks.
                        time.sleep(.02)
                        continue  # Reconfirm the raw window after route checking.
                    with command_admission(self.stop_path.parent), self.command_lock:
                        self.check_stop();self.lease.check()
                        if (not self.enabled or self.fault or self.current_monitor.fault is not None or self.paused
                                or getattr(self.current_monitor,'soft_trip',None)
                                or stop_generation(self.stop_path.parent,self.side)!=expected_generation):
                            raise ValueError('Stop or fault superseded post-enable confirmation')
                        if commissioned_park:
                            if getattr(self,'prepared_binding',None)!=prepared:
                                raise ValueError('Rental owner superseded park commissioning')
                            fresh = self.passive_park_sample();fresh_q=fresh['joints_rad']
                            if fresh['gripper']['stroke_mm']!=commissioned_pose[6]:
                                raise ValueError('Park gripper geometry changed during commissioning')
                            if (time.monotonic()-now>.06
                                    or max(abs(a-b) for a,b in zip(fresh_q,commissioned_pose[:6]))>2*(2*6.28/65535)
                                    or any(max(abs(a-b) for a,b in zip(row[1],commissioned_pose[:6]))>2*(2*6.28/65535) for row in samples)):
                                raise ValueError('Qualified measured park changed before commissioning')
                            self.require_folded_start([*fresh_q,fresh['gripper']['stroke_mm']])
                            self.check_stop();self.lease.check()
                            if (not self.enabled or self.paused or self.fault or self.current_monitor.fault is not None
                                    or getattr(self.current_monitor,'soft_trip',None)
                                    or stop_generation(self.stop_path.parent,self.side)!=expected_generation
                                    or getattr(self,'prepared_binding',None)!=prepared):
                                raise ValueError('Park commissioning superseded after fresh feedback')
                            self.origin = tuple(commissioned_pose)
                            self.departure = departure
                            self.confirmed_pose = list(commissioned_pose[:6])
                            self.history = [list(commissioned_pose[:6])]
                            self.park_confirmation = list(fresh_q)
                            self.state = 'fold'
                            self.motor.recording.set_stage('fold')
                            return
                        self.park_confirmation = list(q)
                        self.owner_prepared = True
                        return
            time.sleep(.02)
        raise ValueError('Post-enable stationary confirmation timed out')

    def passive_park_sample(self):
        """Read the existing qualified receiver in the park anchor's raw basis."""
        from metal_session_recording import normalize_motor_feedback
        sample = normalize_motor_feedback(self.motor.bus,self.motor.feedback.raw_snapshot(),
            self.motor.recording.gripper_angles,self.motor.recording.feedback_decoder,
            self.motor.recording.provenance['os_boot_id'],now=time.time(),monotonic=time.monotonic())
        if (any(motor['status']!=1 or abs(motor['velocity_rad_s'])>=.02 for motor in sample['motors'])
                or any(not lo<=math.degrees(q)<=hi for q,(lo,hi) in zip(sample['joints_rad'],self.limits))):
            raise ValueError('Healthy stationary park feedback required')
        return sample

    def discrete_park_prehold(self, generation):
        anchor = getattr(self,'park_confirmation',None)
        previous = getattr(self,'park_hold_generation',None)
        if anchor is None or (previous is not None and generation<=previous) or self.fault:
            return None
        try:
            sample = self.passive_park_sample()
            if max(abs(a-b) for a,b in zip(sample['joints_rad'],anchor))<=2*(2*6.28/65535):
                return list(anchor)
        except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError):pass
        return None

    def confirm_discrete_park_hold(self, generation, predecessor):
        """Certify one explicit Stop-generation hold within fixed park bounds."""
        samples = deque();deadline = time.monotonic()+1.
        while time.monotonic()<deadline:
            self.lease.check()
            if (not self.enabled or self.fault or self.current_monitor.fault is not None
                    or getattr(self.current_monitor,'soft_trip',None)
                    or stop_generation(self.stop_path.parent,self.side)!=generation or not self.stop_path.exists()):
                raise ValueError('Stop or fault changed during park hold confirmation')
            sample = self.passive_park_sample();q=sample['joints_rad'];now=time.monotonic()
            self.require_folded_start([*q,sample['gripper']['stroke_mm']])
            if (len(self.origin)!=7 or not all(map(math.isfinite,self.origin))
                    or max(abs(a-b) for a,b in zip(q,self.origin[:6]))>math.radians(.5)
                    or self.departure!=fold_departure_waypoints(self.origin[:6])):
                raise ValueError('Commissioned park corridor changed during hold')
            samples.append((now,tuple(q),tuple(motor['velocity_rad_s'] for motor in sample['motors'][:6])))
            while len(samples)>1 and now-samples[1][0]>=.2:samples.popleft()
            if confirmed_stationary_hold(samples):
                with command_admission(self.stop_path.parent),self.command_lock:
                    self.lease.check()
                    if (not self.enabled or self.fault or self.current_monitor.fault is not None
                            or getattr(self.current_monitor,'soft_trip',None)
                            or stop_generation(self.stop_path.parent,self.side)!=generation or not self.stop_path.exists()):
                        raise ValueError('Park hold proof superseded')
                    # A concurrent SDK hold can own command_lock after our raw
                    # window. Never certify that now-stale window on release.
                    if (time.monotonic()-now>.06 or not 0<=time.time()-sample['sample_unix_time_second']<=.5):
                        samples.clear()
                        continue
                    fresh = self.passive_park_sample();fresh_q=fresh['joints_rad']
                    self.require_folded_start([*fresh_q,fresh['gripper']['stroke_mm']])
                    if (max(abs(a-b) for a,b in zip(fresh_q,self.origin[:6]))>math.radians(.5)
                            or self.departure!=fold_departure_waypoints(self.origin[:6])):
                        raise ValueError('Commissioned park corridor changed before certification')
                    previous = getattr(self,'park_hold_generation',None)
                    if previous is not None and generation<=previous:
                        winner = getattr(self,'park_confirmation',None)
                        if (previous==generation and winner is not None
                                and max(abs(a-b) for a,b in zip(fresh_q,winner))<=2*(2*6.28/65535)
                                and all(max(abs(a-b) for a,b in zip(row[1],winner))<=2*(2*6.28/65535) for row in samples)):
                            return  # Preserve the exact winner; do not refresh/rebase.
                        raise ValueError('Existing park certificate conflicts with this hold')
                    if any(max(axis)-min(axis)>2*(2*6.28/65535) for axis in zip(*(row[1] for row in samples),fresh_q)):
                        samples.clear()
                        continue
                    # predecessor was captured before the sole existing hold
                    # write; retries of this same Stop cannot advance its anchor.
                    if len(predecessor)!=6:raise ValueError('Known park predecessor required')
                    self.park_confirmation=list(q);self.park_hold_generation=generation
                    return
            time.sleep(.02)
        raise ValueError('Discrete park hold confirmation timed out')

    def prepare_rental(self, request):
        """Trusted pipe handoff only: fresh passive feedback, metadata, no SDK writes."""
        self.preparation_stage = 'frame'
        from metal_rental import read_json
        from metal_session_recording import normalize_motor_feedback
        data = request.get('preparation')
        fields = {'session_id', 'generation', 'expires_at', 'profile_generation', 'boot_id',
                  'source_revision', 'predecessor', 'lease_path', 'station_id'}
        if type(data) is not dict or set(data) != fields:
            raise ValueError('Unknown private preparation fields')
        generation = request.get('expected_stop_generation')
        binding = {key: data[key] for key in fields - {'lease_path', 'station_id'}}
        with command_admission(self.stop_path.parent), self.command_lock:
            self.preparation_stage = 'controller_ready'
            actual_generation = stop_generation(self.stop_path.parent, self.side)
            if (type(generation) is not int or generation != actual_generation
                    or not self.enabled or self.fault or self.state not in ('fold', 'holding')
                    or self.current_monitor is None or self.current_monitor.fault is not None
                    or getattr(self, 'gripper_target_active', False)):
                # Fixed owner-only facts identify the rejecting predicate without
                # request bodies, exception text, credentials or actuator calls.
                try:
                    print(json.dumps(dict(event='rental_prepare_controller_unready',
                        state=self.state if self.state in ('fold','holding','disabled','moving','fault','disabling') else 'unknown',
                        expected_stop_generation=generation if type(generation) is int else None,
                        actual_stop_generation=actual_generation,
                        enabled=bool(self.enabled),fault_latched=bool(self.fault),
                        current_monitor_present=self.current_monitor is not None,
                        current_monitor_fault=self.current_monitor is not None and self.current_monitor.fault is not None,
                        gripper_target_active=bool(getattr(self,'gripper_target_active',False)))),file=sys.stderr,flush=True)
                except OSError:pass
                raise ValueError('Controller is not ready for a private rental handoff')
            self.preparation_stage = 'peer_lease'
            self.lease.check()
            self.preparation_stage = 'canonical_starting'
            lease = read_json(data['lease_path'])
            if (lease.get('status') != 'starting' or lease.get('arm') != self.side
                    or lease.get('station_id') != data['station_id']
                    or any(lease.get(key) != data[key] for key in ('session_id', 'generation', 'expires_at'))
                    or not time.time() < data['expires_at']):
                raise ValueError('New canonical starting owner changed')
            self.preparation_stage = 'worker_identity'
            provenance = self.motor.recording.provenance
            if (provenance['worker_pid'] != os.getpid() or provenance['os_boot_id'] != data['boot_id']
                    or provenance['source_revision'] != data['source_revision']):
                raise ValueError('Worker identity changed')
            self.preparation_stage = 'passive_feedback'
            sample = normalize_motor_feedback(self.motor.bus, self.motor.feedback.raw_snapshot(),
                self.motor.recording.gripper_angles, self.motor.recording.feedback_decoder,
                provenance['os_boot_id'], now=time.time(), monotonic=time.monotonic())
            self.preparation_stage = 'stationary_limits'
            if (any(motor['status'] != 1 or abs(motor['velocity_rad_s']) >= .02 for motor in sample['motors'])
                    or any(not lo <= math.degrees(q) <= hi for q, (lo, hi) in zip(sample['joints_rad'], self.limits))):
                raise ValueError('Seven healthy stationary enabled motors required')
            repeat = getattr(self, 'prepared_binding', None) == (binding, generation)
            if repeat:
                self.preparation_stage = 'repeat_pause'
                if self.paused or self.stop_path.exists() or self.stop_path.with_suffix('.ack').exists():
                    raise ValueError('A new pause or Stop superseded preparation')
            elif data['predecessor'] is None:
                self.preparation_stage = 'first_tenant_pause'
                if self.paused or self.stop_path.exists() or self.stop_path.with_suffix('.ack').exists():
                    raise ValueError('Unknown first-tenant pause requires owner preparation')
            else:
                self.preparation_stage = 'inherited_pause_or_owner_park'
                fresh_owner = (getattr(self,'owner_prepared',False) and not self.paused
                    and not self.stop_path.exists() and not self.stop_path.with_suffix('.ack').exists()
                    and getattr(self,'park_confirmation',None) is not None
                    and max(abs(a-b) for a,b in zip(sample['joints_rad'],self.park_confirmation)) <= 2*(2*6.28/65535))
                if not fresh_owner:
                    if not self.paused or not self.stop_path.exists() or not self.stop_path.with_suffix('.ack').exists():
                        raise ValueError('Inherited End hold is not confirmed')
                    self.preparation_stage = 'clear_inherited_markers'
                    self.stop_path.unlink(); self.stop_path.with_suffix('.ack').unlink()
                    descriptor = os.open(self.stop_path.parent, os.O_DIRECTORY)
                    try: os.fsync(descriptor)
                    finally: os.close(descriptor)
                    self.paused = False
            self.preparation_stage = 'park_evidence'
            confirmed = getattr(self, 'park_confirmation', None)
            two_counts = 2 * (2 * 6.28 / 65535)
            if confirmed is not None and max(abs(a-b) for a,b in zip(sample['joints_rad'], confirmed)) <= two_counts:
                self.state = 'fold'
            elif self.state == 'fold':
                self.state = 'holding'
            self.preparation_stage = 'fault_recheck'
            if self.fault or self.current_monitor.fault is not None:
                raise ValueError('Controller fault superseded preparation')
            proof = dict(schema_version=1, prepared=True, arm=self.side, **binding,
                stop_generation=generation, worker_pid=os.getpid(), worker_starttime=provenance['worker_starttime'],
                prepared_monotonic_s=time.monotonic(), sample_unix_time_second=sample['sample_unix_time_second'],
                sample_monotonic_time_second=sample['sample_monotonic_time_second'], resume_required=False)
            self.prepared_binding = (binding, generation)
            self.owner_prepared = False
            self.preparation_stage = 'proof_write'
            save_prepared(self.stop_path.parent, self.side, proof)
            return proof

    def finish_motion_trace(self, response):
        trace = getattr(self, 'motion_trace', None)
        if trace is None:
            return
        trace.add('request_result', ok=response.get('ok'), state=self.state,
                  error=str(response.get('error'))[:512])
        # execute has finished, including existing priority hold/error handling.
        # Persistence is owner-only; it never changes the customer response.
        trace.persist(self.motor.recording, dict(ok=response.get('ok'), state=self.state))
        self.motor.motion_trace = None
        self.motion_trace = None

    def initialize(self):
        home = Path.home()
        frame_name = 'camera-wood-frame-provisional.json' if self.side == 'left' else 'right-camera-wood-frame-provisional.json'
        self.frame_path = ROOT / frame_name
        preview = home / 'preview-metal-xyz'
        if not os.access(preview, os.X_OK):
            raise ValueError(f'Cartesian planner is missing or not executable: {preview}')
        from metal_kinematic_model import select_model
        model = select_model(self.frame_path)
        self.urdf = model.sdk_urdf
        probe = subprocess.run([str(preview), str(self.urdf), '0', '-0.5', '0.5', '0', '0', '0'],
                               capture_output=True, text=True, timeout=5, check=False)
        if probe.returncode:
            raise ValueError(f'Cartesian planner failed its offline startup check: {probe.stderr.strip()[-300:]}')
        self.lease = StationMotionLease(self.side)
        if self.lease.pose.source != 'measured':
            raise ValueError('Independent mode requires fresh disabled feedback from the peer arm')
        self.guard = MotionRouteGuard(self.frame_path, self.urdf, station_lease=self.lease)
        model_options = {'urdf_path': self.urdf} if model.calibrated else {}
        self.motor = StationArm(self.side, preflight=self.checked_fold_departure, **model_options)
        self.gripper = MetalStrokeGripper(self.motor.sdk)
        self.origin = tuple(self.motor.disabled_pose())
        self.departure = self.checked_fold_departure(self.origin)
        self.history = [list(self.origin[:6])]
        self.confirmed_pose = list(self.origin[:6])
        self.limits = JOINT_LIMITS_DEG

    def checked_fold_departure(self, pose):
        self.require_folded_start(pose)
        departure = fold_departure_waypoints(pose[:6])
        route = [list(pose[:6])] + departure
        stroke = self.collision_stroke(pose[6])
        self.guard.check_route(route, stroke, fold_release_origin=pose[:6])
        self.guard.check_route(route[::-1], stroke, fold_release_origin=pose[:6])
        return departure

    def require_folded_start(self, pose):
        if len(pose) != 7 or not all(map(math.isfinite, pose)):
            raise ValueError('Invalid disabled motor feedback')
        issue = fold_issue(tuple(map(math.degrees, pose[:6])))
        if issue:
            raise FoldRequired(issue)

    def sample(self):
        if self.fault or (self.current_monitor is not None and self.current_monitor.fault):
            raise RuntimeError(self.fault or self.current_monitor.fault)
        if self.current_monitor is not None and self.current_monitor.soft_trip:
            raise JointCurrentPrelimit(self.current_monitor.soft_trip)
        self.lease.check()
        with self.feedback_lock:
            joints, velocity, currents = self.motor.sample()
        if any(not lo <= math.degrees(q) <= hi for q, (lo, hi) in zip(joints, self.limits)):
            raise RuntimeError('Measured joint angle is outside the installed SDK limits')
        return joints, velocity

    def gripper_feedback(self):
        """Read the opening and inferred phase current from one feedback sample."""
        self.sample()  # Preserve the normal fault, lease, and joint-limit checks.
        with self.feedback_lock:
            joints, _, currents = self.motor.sample()
        if len(joints) != 7 or len(currents) != 7:
            raise RuntimeError('Incomplete gripper feedback')
        stroke = joints[6]
        current = abs(currents[6]) / self.current_monitor.limits[6].sdk_per_phase_amp
        if not math.isfinite(stroke) or not math.isfinite(current):
            raise RuntimeError('Invalid gripper opening or current feedback')
        stroke = self.collision_stroke(stroke)
        return stroke, current

    def command_gripper_stroke(self, stroke, velocity_ratio=1):
        gate = getattr(self, 'gripper_pair_gate', None)
        if gate is not None:
            gate.prepare()
        with self.command_lock:
            self.check_stop()
            original_ratio = self.gripper.velocity_ratio
            try:
                self.gripper.velocity_ratio = velocity_ratio
                def sdk_write(value):
                    # Only a submitted command creates a cancellable jaw target.
                    # A pre-write abort must preserve an earlier contact hold.
                    self.gripper_target_active = True
                    self.gripper_stop_stroke = None
                    return self.gripper.set_opening(value)
                def send(value):
                    return self.lease.command(self.current_monitor.command, sdk_write, value)
                if gate is None:
                    send(stroke / self.gripper.MAX_STROKE_MM)
                else:
                    with command_admission(self.stop_path.parent):
                        gate.validate()
                        self.lease.command(self.current_monitor.command,
                            lambda value: gate.submit(sdk_write,value),
                            stroke / self.gripper.MAX_STROKE_MM)
            finally:
                self.gripper.velocity_ratio = original_ratio

    def recover_operating_gripper(self):
        """Return a small feedback overshoot inside 80 mm before the next command."""
        actual, velocity = self.sample()
        self.collision_stroke(actual[6])
        if actual[6] <= 80:
            return False
        if any(abs(speed) >= .02 for speed in velocity[:6]):
            raise Paused('Arm is not stationary for gripper stroke recovery')
        # The backend permits 2 mm endpoint error. A 79 mm target can settle
        # at 81 mm; keep that tolerance inside the existing 80 mm boundary.
        self.command_gripper_stroke(78.)
        deadline = time.monotonic() + 8
        while True:
            self.check_stop()
            actual, _ = self.sample()
            with self.feedback_lock:
                _, _, currents = self.motor.sample()
            if abs(currents[6]) >= self.current_monitor.limits[6].instant_sdk * (2 / 3):
                raise RuntimeError('Gripper stroke recovery met current limit')
            if actual[6] <= 80:
                self.wait_gripper_still()
                self.motor.event('armfarm_gripper_stroke_recovered',
                                 'Returned bounded feedback overshoot inside 80 mm')
                return True
            if time.monotonic() >= deadline:
                raise RuntimeError('Gripper did not return inside 80 mm')
            time.sleep(.05)

    def close_gripper_to_contact(self, target_stroke):
        """Approach a requested opening in bounded steps; relax at soft current."""
        started = time.monotonic()
        timeout_s = self.settings.get('gripper_close_timeout_s', 90.)
        if (type(timeout_s) not in (int, float) or not math.isfinite(timeout_s)
                or not 5 <= timeout_s <= 180):
            raise ValueError('Gripper close timeout must be between 5 and 180 seconds')
        deadline = started + timeout_s
        target_stroke = math.floor(target_stroke + .5)
        settle_s = self.settings.get('gripper_step_settle_s', 8.)
        if (type(settle_s) not in (int, float) or not math.isfinite(settle_s)
                or not 2 <= settle_s <= 15):
            raise ValueError('Invalid station gripper step settle time')
        soft_limit = self.current_monitor.limits[6].instant_a * (2 / 3)
        hold_target_a = min(2., soft_limit * .8)
        # The vendor SDK rounds both commanded and measured stroke to 1 mm.
        # A direct slow trajectory avoids repeatedly restarting the SDK's
        # gripper planner in free air. Short moves and loaded contact use 1 mm.
        ambient_step = self.settings.get('gripper_ambient_step_mm', 2.)
        if (type(ambient_step) not in (int, float) or not math.isfinite(ambient_step)
                or ambient_step not in (1, 2, 3)):
            raise ValueError('Invalid station gripper free-air step')
        ambient_velocity = self.settings.get('gripper_ambient_velocity_ratio', 5.)
        if (type(ambient_velocity) not in (int, float) or not math.isfinite(ambient_velocity)
                or int(ambient_velocity) != ambient_velocity or not 1 <= ambient_velocity <= 10):
            raise ValueError('Invalid station gripper free-air velocity')
        step_mm = 1.
        slowdown = self.settings.get('gripper_slowdown_factor', .8)
        if type(slowdown) not in (int, float) or not math.isfinite(slowdown) or not 0 <= slowdown <= 1:
            raise ValueError('Invalid station gripper slowdown factor')
        stroke, current = self.gripper_feedback()
        starting_stroke = stroke
        peak = current
        def timed_out():
            # End the inward request at the latest sampled position, retaining
            # motor torque. No automatic opening, lifting, retry or disable.
            self.command_gripper_stroke(stroke)
            return dict(opening=stroke / self.gripper.MAX_STROKE_MM,
                        stroke_mm=stroke, current_a=current, peak_current_a=peak,
                        soft_limit_a=soft_limit, reached=False, current_limited=False,
                        completed=False, timed_out=True, timeout_seconds=timeout_s,
                        elapsed_seconds=time.monotonic() - started,
                        hold_requested_at_measured_stroke=True,
                        warning='Gripper close time budget expired; measured-position hold requested.')
        if current < .5 and stroke - target_stroke >= ambient_step:
            self.guard.check_gripper_sweep(self.sample()[0][:6], stroke, target_stroke)
            if time.monotonic() >= deadline:
                return timed_out()
            self.command_gripper_stroke(target_stroke, int(ambient_velocity))
            progress_deadline = time.monotonic() + settle_s
            retried = False
            while stroke > target_stroke + .5 and current < .5:
                self.check_stop()
                time.sleep(.05)
                measured, current = self.gripper_feedback()
                peak = max(peak, current)
                if measured < stroke - .5:
                    progress_deadline = time.monotonic() + settle_s
                    retried = False
                stroke = measured
                if (current < .5 and stroke < starting_stroke - .5
                        and stroke <= target_stroke + 2):
                    return dict(opening=stroke / self.gripper.MAX_STROKE_MM,
                                stroke_mm=stroke, current_a=current, peak_current_a=peak,
                                soft_limit_a=soft_limit, reached=True,
                                current_limited=False, completed=True)
                if current >= .5:
                    self.command_gripper_stroke(stroke)
                    break
                if time.monotonic() >= deadline:
                    return timed_out()
                if time.monotonic() >= progress_deadline:
                    if not retried and time.monotonic() < deadline:
                        self.command_gripper_stroke(target_stroke, int(ambient_velocity))
                        progress_deadline = time.monotonic() + settle_s
                        retried = True
                        continue
                    self.command_gripper_stroke(stroke)
                    return dict(opening=stroke / self.gripper.MAX_STROKE_MM,
                                stroke_mm=stroke, current_a=current, peak_current_a=peak,
                                soft_limit_a=soft_limit, reached=False,
                                current_limited=False, completed=False,
                                warning='Gripper made no measured progress in free air')
        while stroke > target_stroke + .5:
            self.check_stop()
            if current >= soft_limit:
                break
            if time.monotonic() >= deadline:
                return timed_out()
            next_stroke = max(target_stroke, stroke - step_mm)
            self.guard.check_gripper_sweep(self.sample()[0][:6], stroke, next_stroke)
            if time.monotonic() >= deadline:
                return timed_out()
            self.command_gripper_stroke(next_stroke)
            step_deadline = time.monotonic() + settle_s
            # The SDK may report a stationary jaw at a 1 mm setpoint while
            # producing too little holding current to grip an object. Probe
            # at most 6 mm beyond measured contact, one millimetre at a time.
            # The independent current gate remains active on every command.
            probe_depth_mm = 1
            retried = False
            contact_samples = deque(maxlen=20)
            while True:
                self.check_stop()
                time.sleep(.05)
                measured, current = self.gripper_feedback()
                contact_samples.append((time.monotonic(), measured, current))
                peak = max(peak, current)
                if current >= soft_limit:
                    stroke = measured
                    break
                if time.monotonic() >= deadline:
                    stroke = measured
                    return timed_out()
                if measured < stroke - .5 or measured <= next_stroke:
                    stroke = measured
                    break
                if time.monotonic() >= step_deadline:
                    if not retried:
                        self.command_gripper_stroke(next_stroke)
                        step_deadline = time.monotonic() + settle_s
                        retried = True
                        continue
                    if current >= hold_target_a:
                        # Keep the bounded inward target so the jaw maintains
                        # contact during the agent's lift verification.
                        return dict(opening=measured / self.gripper.MAX_STROKE_MM,
                                    stroke_mm=measured, current_a=current,
                                    peak_current_a=peak, soft_limit_a=soft_limit,
                                    reached=False, current_limited=False,
                                    completed=True, contact_hold=True,
                                    hold_target_a=hold_target_a, hold_target_met=True,
                                    requires_lift_verification=True)
                    if probe_depth_mm < 6 and next_stroke > target_stroke:
                        probe_depth_mm += 1
                        next_stroke = max(target_stroke, stroke - probe_depth_mm)
                        self.guard.check_gripper_sweep(self.sample()[0][:6], measured, next_stroke)
                        if time.monotonic() >= deadline:
                            stroke = measured
                            return timed_out()
                        self.command_gripper_stroke(next_stroke)
                        step_deadline = time.monotonic() + min(settle_s, 2.)
                        continue
                    if (measured > target_stroke + 2 and
                            stable_gripper_contact(contact_samples, hold_target_a, soft_limit)):
                        # All bounded probes are exhausted. Preserve their last
                        # inward target instead of relaxing real contact merely
                        # because quantized feedback falls just below 2 A.
                        return dict(opening=measured / self.gripper.MAX_STROKE_MM,
                                    stroke_mm=measured, current_a=current,
                                    peak_current_a=peak, soft_limit_a=soft_limit,
                                    reached=False, current_limited=False,
                                    completed=True, contact_hold=True,
                                    hold_target_a=hold_target_a, hold_target_met=False,
                                    contact_acceptance='stable_near_target',
                                    requires_lift_verification=True,
                                    warning='Stable contact below target')
                    self.command_gripper_stroke(measured)
                    return dict(opening=measured / self.gripper.MAX_STROKE_MM,
                                stroke_mm=measured, current_a=current,
                                peak_current_a=peak, soft_limit_a=soft_limit,
                                reached=False, current_limited=False,
                                completed=False, warning='Gripper made no measured progress')
            if current >= soft_limit:
                break
            # Wait longer between integer-sized close steps as load rises. The
            # hard current monitor remains independent and runs during this wait.
            time.sleep(.25 * slowdown * min(1., current / soft_limit) ** 2)
            stroke, current = self.gripper_feedback()
            peak = max(peak, current)
        if current >= soft_limit:
            # Ease open only as far as needed to leave a stable hold below the
            # soft threshold. This remains bounded and cannot run indefinitely.
            for _ in range(10):
                release = min(self.gripper.MAX_STROKE_MM, stroke + step_mm)
                self.guard.check_gripper_sweep(self.sample()[0][:6], stroke, release)
                self.command_gripper_stroke(release)
                settled = 0
                for _ in range(20):
                    self.check_stop()
                    time.sleep(.05)
                    stroke, current = self.gripper_feedback()
                    peak = max(peak, current)
                    settled = settled + 1 if current < soft_limit and stroke >= release else 0
                    if settled >= 3:
                        return dict(opening=stroke / self.gripper.MAX_STROKE_MM,
                                    stroke_mm=stroke, current_a=current,
                                    peak_current_a=peak, soft_limit_a=soft_limit,
                                    reached=False, current_limited=True, completed=True)
            raise RuntimeError('Gripper current remained high after bounded backing off')
        return dict(opening=stroke / self.gripper.MAX_STROKE_MM,
                    stroke_mm=stroke, current_a=current, peak_current_a=peak,
                    soft_limit_a=soft_limit, reached=True,
                    current_limited=False, completed=True)

    def notice(self, kind, message):
        self.motor.event('armfarm_' + kind, message)
        if kind == 'fault':
            self.invalidate_preparation()
            self.fault = message
            self.state = 'fault'
            self.hold()
            Session.persist_startup_fault(self)
            self.audio.fault()

    def watch(self):
        while not self.watch_stop.wait(.05):
            if not self.enabled or self.state == 'disabling':
                continue
            if self.fault:
                # The short-translation guard may reject measured tracking after
                # the SDK accepted a setpoint. Its first hold can still be settling
                # when a priority Stop arrives. Retry only that exact fault and
                # only with fresh enabled feedback; never acknowledge an unheld arm.
                if (self.fault.startswith('Short translation runtime guard:')
                        and self.stop_path.exists()
                        and not self.stop_path.with_suffix('.ack').exists()
                        and self.fault_stop_retries < 3
                        and not self.fault_stop_feedback_lost):
                    try:
                        self.motor.measured_enabled_sample()
                    except (OSError, RuntimeError, ValueError):
                        # An E-stop or lost receiver ends automatic attempts;
                        # a later reset must not restart motion on its own.
                        self.fault_stop_feedback_lost = True
                        continue
                    self.fault_stop_retries += 1
                    self.paused = True
                    self.hold_and_acknowledge()
                continue
            codes = list(self.motor.sdk.GetJointErrorCode())
            if codes != [1] * 7:
                self.notice('fault', f'Motor protection status changed: {codes}')
            elif self.lease.fault:
                self.notice('fault', self.lease.fault)
            elif self.stop_path.exists() and not self.stop_path.with_suffix('.ack').exists():
                self.state = 'holding'
                self.paused = True
                self.hold_and_acknowledge()

    def hold_and_acknowledge(self):
        with command_admission(self.stop_path.parent):
            generation = stop_generation(self.stop_path.parent, self.side) if self.stop_path.exists() else None
            prepared = getattr(self, 'prepared_binding', None)
            predecessor = (self.discrete_park_prehold(generation)
                if generation is not None and not self.stop_path.with_suffix('.ack').exists() else None)
        held = self.hold()
        if held and predecessor is not None:
            try:self.confirm_discrete_park_hold(generation,predecessor)
            except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError) as exc:
                try:self.failed_park_hold_confirmation(generation, prepared, type(exc).__name__)
                except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError):
                    # The physical hold ran, but an unavailable ownership fence
                    # cannot produce a clean handoff ACK or mutate another owner.
                    return False
        if held and generation is not None:
            with command_admission(self.stop_path.parent):
                if self.stop_path.exists() and generation == stop_generation(self.stop_path.parent, self.side):
                    self.stop_path.with_suffix('.ack').touch()
        return held

    def failed_park_hold_confirmation(self, generation, prepared, failure_type):
        """A failed old callback cannot erase another callback's checked winner."""
        verdict = 'cleared';current = None;winner_generation = None
        with command_admission(self.stop_path.parent), self.command_lock:
            current = stop_generation(self.stop_path.parent, self.side)
            winner_generation = getattr(self, 'park_hold_generation', None)
            # Preparation changed the owner phase under this same admission
            # lock. This old Stop callback has no authority to mutate its RAM.
            if current != generation:
                verdict = 'superseded_generation'
            elif (getattr(self, 'prepared_binding', None) != prepared
                    and not self.paused and not self.stop_path.exists()):
                verdict = 'superseded_preparation'
            else:
                try:
                    self.lease.check()
                    winner = getattr(self, 'park_confirmation', None)
                    if (not self.enabled or self.fault or self.current_monitor.fault is not None
                            or getattr(self.current_monitor,'soft_trip',None)
                            or not self.stop_path.exists() or type(winner) not in (list,tuple) or len(winner)!=6
                            or not all(type(value) in (int,float) and math.isfinite(value) for value in winner)
                            or winner_generation != current):
                        raise ValueError('No current park winner')
                    sample = self.passive_park_sample();q = sample['joints_rad']
                    self.require_folded_start([*q,sample['gripper']['stroke_mm']])
                    if (len(self.origin)!=7 or not all(map(math.isfinite,self.origin))
                            or max(abs(a-b) for a,b in zip(q,winner))>2*(2*6.28/65535)
                            or max(abs(a-b) for a,b in zip(q,self.origin[:6]))>math.radians(.5)
                            or self.departure!=fold_departure_waypoints(self.origin[:6])):
                        raise ValueError('Current park winner is no longer qualified')
                    verdict = 'preserved_current_winner'  # No assignment/rebase/refresh.
                except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError):
                    self.park_confirmation = None
        try:
            print(json.dumps(dict(event='park_hold_confirmation_failed',arm=self.side,
                attempt_generation=generation,current_generation=current,winner_generation=winner_generation,
                verdict=verdict,failure_type=failure_type,phase='confirmation')),file=sys.stderr,flush=True)
        except OSError:pass  # Owner diagnostics never change a completed fence decision.

    def stop_acknowledged(self):
        return self.stop_path.exists() and self.stop_path.with_suffix('.ack').exists()

    def hold(self):
        trace = getattr(self, 'motion_trace', None)
        if trace is not None:
            trace.add('hold_enter')
        # Keep gravity compensation active. A lost link never commands torque removal.
        if self.enabled and (self.current_monitor is None or self.current_monitor.fault is None):
            try:
                with self.command_lock:
                    with self.feedback_lock:
                        joints, _, _ = self.motor.sample()
                    if len(joints) == 7 and all(math.isfinite(q) for q in joints):
                        self.motor.target(joints[:6])
                        stop_gripper = getattr(self, 'gripper_target_active', False)
                        if stop_gripper and getattr(self, 'gripper_stop_stroke', None) is None:
                            # Replace only an outstanding jaw trajectory. Completed
                            # contact holds retain their inward target during arm stops.
                            stroke = self.collision_stroke(joints[6])
                            original_ratio = self.gripper.velocity_ratio
                            try:
                                self.gripper.velocity_ratio = 1
                                self.lease.command(self.current_monitor.command,
                                                   self.gripper.set_opening, stroke / 80.)
                                self.gripper_stop_stroke = stroke
                            finally:
                                self.gripper.velocity_ratio = original_ratio
                        samples = deque()
                        jaw_samples = deque()
                        deadline = time.monotonic() + 1.
                        while time.monotonic() < deadline:
                            time.sleep(.02)
                            with self.feedback_lock:
                                position, velocity, _ = self.motor.sample()
                            now = time.monotonic()
                            if trace is not None:
                                trace.add('hold_sample', joints_rad=list(position), velocity_rad_s=list(velocity))
                            samples.append((now, tuple(position[:6]), tuple(velocity[:6])))
                            if stop_gripper:
                                if len(position) != 7 or len(velocity) != 7:
                                    return False
                                jaw_samples.append((now, position[6], velocity[6]))
                                while len(jaw_samples) > 1 and now - jaw_samples[1][0] >= .2:
                                    jaw_samples.popleft()
                            while len(samples) > 1 and now - samples[1][0] >= .2:
                                samples.popleft()
                            jaw_held = not stop_gripper or confirmed_gripper_hold(
                                jaw_samples, self.gripper_stop_stroke)
                            if confirmed_stationary_hold(samples) and jaw_held:
                                self.gripper_target_active = False
                                self.gripper_stop_stroke = None
                                if getattr(self, 'park_confirmation', None) is not None:
                                    two_counts = 2 * (2 * 6.28 / 65535)
                                    try:park_position=self.passive_park_sample()['joints_rad']
                                    except (OSError,RuntimeError,ValueError,AttributeError,KeyError,TypeError):park_position=None
                                    if park_position is None or max(abs(a-b) for a,b in zip(park_position,self.park_confirmation)) > two_counts:
                                        self.park_confirmation = None
                                if trace is not None:
                                    trace.add('hold_result', confirmed=True)
                                return True
            except (OSError, RuntimeError, ValueError):
                pass
        if trace is not None:
            trace.add('hold_result', confirmed=False)
        return False

    def check_stop(self):
        gate = getattr(self, 'gripper_pair_gate', None)
        if gate is not None and (gate.permission.revoked or gate.permission.sequence >= 0):
            gate.permission.check(time.monotonic())
        if self.stop_path.exists():
            raise Paused('Operator requested a measured-position hold')

    def write(self, joints, *, translation_envelope=None):
        with self.command_lock:
            self.check_stop()
            actual, _ = self.sample()
            send=self.motor.target
            if translation_envelope is not None:
                def send(target):
                    self.check_stop()
                    measured,_,_=translation_envelope.runtime_sample(self.motor)
                    translation_envelope.runtime_check([list(measured[:6]),list(target)],
                                                       phase='prewrite_measured_to_target')
                    translation_envelope.record_measurement(measured[:6])
                    translation_envelope.record_command(target)
                    self.check_stop()  # Do not write after Stop during the extra FK checks.
                    return self.motor.target(target)
            self.lease.command(self.current_monitor.command, send, joints)
            return actual

    def pair_write_admission(self):
        return command_admission(self.stop_path.parent)

    def write_pair(self, joints, path, *, first_setpoint=False):
        with self.command_lock:
            self.check_stop()
            sampled_at = time.monotonic()
            actual, velocity = self.sample()
            if first_setpoint:
                check_start((actual, velocity), path.points[0], path.stroke, path.stroke_bounds)
            def send_after_current_check(target):
                with self.pair_write_admission():
                    self.check_stop()
                    return self.lease.command_pair(path,actual,sampled_at,target,self.motor.target)
            self.current_monitor.command(send_after_current_check,joints)

    def run_pair_stage(self, channel, identity, path, peer_path, permission, speed, start_state="parked", payload=None, member=None):
        """Serve one screened, fixed-stroke stage over the private worker channel."""
        sequence = 0
        def report(event, **values):
            nonlocal sequence
            transmit(channel, dict(identity, event=event, sequence=sequence, **values))
            sequence += 1

        def feedback(event):
            stamp = time.monotonic()
            q, velocity = self.sample()
            report(event, q=list(q[:6]), velocity=list(velocity[:6]), stroke_mm=q[6],
                   monotonic_s=stamp)

        outcome = {}
        def stream():
            try:
                goals = [list(point) for point in path.points[1:]]
                outcome.update(self.stream(goals, speed, pair_path=path))
            except Exception as exc:
                outcome["error"] = str(exc)

        thread = None
        active = False
        hold_confirmed = None
        payload_guard = None
        try:
            channel.settimeout(15)
            receive_worker_command(channel, identity, permission, "prepare")
            if identity["arm"] != self.side or not Session.pair_state_matches(self, start_state):
                raise ValueError("Pair stage requires its measured stationary start state")
            if payload is not None and member is None:
                raise ValueError("Loaded runtime preparation requires its complete screened member")
            runtime_member = member if member is not None else dict(
                start_state=start_state, start_rad=path.points[0], fixed_stroke_mm=path.stroke,
                gripper_stroke_bounds_mm=list(path.stroke_bounds))
            prepare_member(self.side, dict(identity, route=path.points[1:], member=runtime_member),
                           self.sample, self.guard)
            report("ready")
            receive_worker_command(channel, identity, permission, "start")
            from metal_pair_payload import payload_scope
            payload_guard = payload_scope(self.guard, payload)
            payload_guard.__enter__()
            self.lease.begin_pair_motion(path, peer_path, permission)
            active = True
            thread = threading.Thread(target=stream)
            thread.start()
            while True:
                if select.select([channel], [], [], .025)[0]:
                    command = receive_worker_command(channel, identity, permission, "renew", "finish")
                    if command == "finish":
                        permission.check(time.monotonic())
                        if thread.is_alive() or not outcome.get("reached"):
                            raise ValueError("Worker cannot finish before reaching its endpoint")
                        stamp = time.monotonic()
                        q, velocity = self.sample()
                        self.lease.end_motion()
                        self.lease.check()
                        active = False
                        permission.revoke()
                        report("finished", q=list(q[:6]), velocity=list(velocity[:6]),
                               stroke_mm=q[6], monotonic_s=stamp)
                        return outcome
                permission.check(time.monotonic())
                if thread.is_alive():
                    feedback("feedback")
                elif outcome.get("reached"):
                    feedback("settled")
                else:
                    raise RuntimeError(outcome.get("error") or "Pair worker missed its endpoint")
        except Exception as exc:
            permission.revoke()
            with contextlib.suppress(OSError, RuntimeError):
                report("fault", reason=str(exc))
            if active:
                self.paused = True
                hold_confirmed = self.hold_and_acknowledge()
                if hold_confirmed and self.stop_acknowledged():
                    raise PairHoldAcknowledged('Pair stage stopped at measured hold') from exc
                raise RuntimeError(f"Paired motion interrupted: {exc}") from exc
            raise
        finally:
            # Fence delayed writes even if the stream is inside a scene check.
            permission.revoke()
            if thread is not None:
                thread.join()
            if active:
                self.lease.end_motion()
                self.state = "holding" if hold_confirmed else "fault"
            if payload_guard is not None:
                payload_guard.__exit__(None, None, None)

    def stream(self, goals, speed, fold_contact_origin=None, *, pair_path=None, translation_envelope=None):
        actual, _ = self.sample()
        if translation_envelope is not None:
            if pair_path is not None:raise ValueError('Short translation cannot use a paired path')
            actual,velocity,_=self.motor.measured_enabled_sample()
            if max(map(abs,velocity))>=.02:raise ValueError('Short translation start is not stationary')
            translation_envelope.check_route([list(actual[:6]),*goals])
            translation_envelope.check_route(list(reversed([list(actual[:6]),*goals])))
            translation_envelope.bind_route([list(actual[:6]),*goals])
            translation_envelope.record_measurement(actual[:6])
        stroke = self.collision_stroke(actual[6])
        release = self.origin[:6] if self.state == 'fold' else fold_contact_origin
        if pair_path is not None:
            if (tuple(map(tuple,goals)) != pair_path.points[1:] or
                    max(abs(a-b) for a,b in zip(actual[:6],pair_path.points[0])) > math.radians(.5)):
                raise ValueError('Pair stream differs from its staged start or waypoints')
            pair_path.check(actual[:6],actual[6])
        route = [list(actual[:6])] + goals
        options = dict(fold_release_origin=release)
        if pair_path is not None:
            options['gripper_stroke_bounds_mm'] = list(pair_path.stroke_bounds)
        self.guard.check_route(route, stroke, **options)
        self.guard.check_route(list(reversed(route)), stroke, **options)
        if pair_path is None:
            self.audio.begin()
        self.state = 'moving'
        self.park_confirmation = None
        self.owner_prepared = False
        self.motor.recording.set_stage('armfarm_moving')
        for index, goal in enumerate(goals):
            start, _ = self.sample()
            if translation_envelope is not None:
                start,_,_=translation_envelope.runtime_sample(self.motor)
                translation_envelope.runtime_check([list(start[:6]),list(goal)])
                translation_envelope.record_measurement(start[:6])
            if pair_path is not None:
                pair_path.check(start[:6],start[6])
                start = pair_path.points[index]
            count = max(1, math.ceil(max(abs(a - b) for a, b in zip(start[:6], goal)) / math.radians(speed * .1)))
            deadline = time.monotonic()
            last_target = list(start[:6])
            for tick in range(1, count + 1):
                trace = getattr(self, 'motion_trace', None)
                if trace is not None:
                    trace.add('stream_tick', segment=index, tick=tick, count=count,
                              deadline_monotonic=deadline, start_rad=list(start[:6]), goal_rad=list(goal))
                time.sleep(max(0, deadline - time.monotonic()))
                if time.monotonic() - deadline > .5:
                    raise SchedulingDelayed('Command scheduling was delayed')
                observed, _ = self.sample()
                # Stop on measured camera clearance before another target is sent;
                # a small joint-tracking error can consume the nominal scene margin.
                try:
                    self.guard.check_camera_table(observed[:6])
                except ValueError as exc:
                    raise Paused('Measured ' + str(exc)) from exc
                if max(abs(a - b) for a, b in zip(observed[:6], last_target)) > math.radians(12.0):
                    raise TrackingLag('Tracking lag exceeded streaming allowance')
                last_target = [a + (b - a) * tick / count for a, b in zip(start[:6], goal)]
                if pair_path is None:
                    if translation_envelope is None:self.write(last_target)
                    else:self.write(last_target,translation_envelope=translation_envelope)
                else:
                    self.write_pair(last_target, pair_path, first_setpoint=(index == 0 and tick == 1))
                self.last_target = last_target
                deadline += .1
            self.history.append(list(goal))
        stable = 0
        for _ in range(100):
            self.check_stop()
            time.sleep(.1)
            actual, velocity = self.sample()
            if translation_envelope is not None:
                actual,velocity,_=translation_envelope.runtime_sample(self.motor)
                translation_envelope.record_measurement(actual[:6])
            residual = max(abs(math.degrees(a - b)) for a, b in zip(actual[:6], goals[-1]))
            still = max(map(abs, velocity[:6])) < .02
            stable = stable + 1 if still else 0
            if stable >= 5:
                # Report the actual residual; the next move always plans from this measurement.
                endpoint = [list(actual[:6])]
                if fold_contact_origin is None:
                    self.guard.check_route(endpoint, self.collision_stroke(actual[6]))
                else:
                    # Retain a collision-free approach sample when checking modeled fold contact.
                    self.guard.check_route(route[:-1] + endpoint, self.collision_stroke(actual[6]),
                                           fold_release_origin=fold_contact_origin,
                                           measured_fold_settle=residual <= 2)
                self.state = 'holding'
                self.motor.recording.set_stage('armfarm_holding')
                if pair_path is not None:
                    pair_path.check(actual[:6],actual[6])
                    recovered = False
                else:
                    recovered = self.recover_operating_gripper()
                if pair_path is None:
                    self.audio.finish(True)
                result=dict(endpoint_error_deg=residual, reached=residual <= 2,
                            warning=('Gripper stroke returned inside 80 mm' if recovered else
                                     None if residual <= 2 else 'Goal completed with a stationary residual'))
                if translation_envelope is not None:
                    result['motion_envelope_receipt']=translation_envelope.receipt(executed=True)
                return result
        raise Paused('Endpoint is still moving; holding measured position')

    def recover_prelimit(self, reason):
        self.lease.begin_motion()
        try:
            self.guard.refresh_peer()
            return self._recover_prelimit(reason)
        finally:
            self.lease.end_motion()

    def _recover_prelimit(self, reason):
        """One guarded rollback; any repeat or failed check becomes a hard fault."""
        self.state = 'recovering'
        if not self.hold():
            raise RuntimeError(f'{reason}; measured hold could not be confirmed')
        deadline = time.monotonic() + 3
        while True:
            self.check_stop()
            try:
                self.current_monitor.clear_prelimit()
                break
            except RuntimeError:
                if self.current_monitor.fault or time.monotonic() >= deadline:
                    raise RuntimeError(f'{reason}; current did not settle for recovery')
                time.sleep(.05)
        previous = list(self.confirmed_pose)
        actual, _ = self.sample()
        if max(abs(a-b) for a,b in zip(actual[:6], previous)) > math.radians(.5):
            if not self.stream([previous], self.settings['fold_deg_s'])['reached']:
                raise RuntimeError(f'{reason}; rollback did not reach the previous pose')
        self.state = 'recovering'
        actual, _ = self.sample()
        self.guard.check_gripper_sweep(actual[:6], self.collision_stroke(actual[6]), 80.)
        self.command_gripper_stroke(80.)
        for _ in range(80):
            self.check_stop()
            time.sleep(.05)
            actual, _ = self.sample()
            if actual[6] >= 78:
                break
        else:
            raise RuntimeError(f'{reason}; gripper did not open for recovery')
        if not self.stream(self.park_route(), self.settings['fold_deg_s'],
                           fold_contact_origin=self.origin[:6])['reached']:
            raise RuntimeError(f'{reason}; park did not reach the folded pose')
        self.state = 'fold'
        self.motor.recording.set_stage('fold')
        self.history = [list(self.origin[:6])]
        self.confirmed_pose = list(self.origin[:6])
        self.motor.event('armfarm_prelimit_recovered', reason)
        return {'recovered': True, 'warning': reason, 'parked': True}

    def recover_overopen_gripper(self, excess_rad):
        if excess_rad <= 0:
            return
        # Preserve the 80 mm feedback requirement, including SDK tolerance.
        with self.command_lock:
            self.check_stop()
            self.gripper_target_active = True
            self.gripper_stop_stroke = None
            self.current_monitor.command(self.gripper.set_opening, 78. / 80.)
        deadline = time.monotonic() + 8
        while True:
            self.check_stop()
            joints, _, currents = self.motor.sample()
            if self.current_monitor.fault:
                raise RuntimeError(self.current_monitor.fault)
            if abs(currents[6]) >= self.current_monitor.limits[6].instant_sdk * (2 / 3):
                raise RuntimeError('Over-open gripper recovery met current limit')
            if joints[6] <= 80:
                self.wait_gripper_still()
                self.motor.event('armfarm_gripper_overopen_recovered',
                                 f'Returned from {excess_rad:.3f} rad over operating endpoint')
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('Over-open gripper did not return toward 80 mm')
            time.sleep(.05)

    def wait_gripper_still(self):
        """Check measured stroke as well as SDK velocity before handoff."""
        deadline = time.monotonic() + 10
        stable_since = None
        anchor = None
        while time.monotonic() < deadline:
            self.check_stop()
            actual, velocity = self.sample()
            stroke = self.collision_stroke(actual[6])
            now = time.monotonic()
            # Stroke is quantized to 1 mm. A low SDK velocity alone can be
            # reported while the opening trajectory is still progressing.
            if (not math.isfinite(velocity[6]) or abs(velocity[6]) >= .02):
                stable_since = None
                anchor = None
            elif anchor is None or abs(stroke - anchor) > 1.:
                anchor, stable_since = stroke, now
            if stable_since is not None and now - stable_since >= 1.:
                with self.command_lock:
                    self.check_stop()
                    self.gripper_target_active = False
                    self.gripper_stop_stroke = None
                return
            time.sleep(.1)
        raise RuntimeError('Gripper did not become stationary before releasing motion turn')

    def finish_gripper_opening(self, opening, stroke):
        """Keep motion ownership until the opening settles or is cancelled."""
        started = time.monotonic()
        timeout_s = self.settings.get('gripper_open_timeout_s', 90.)
        if (type(timeout_s) not in (int, float) or not math.isfinite(timeout_s)
                or not 5 <= timeout_s <= 180):
            raise ValueError('Gripper open timeout must be between 5 and 180 seconds')
        deadline = started + timeout_s
        self.check_stop()
        self.command_gripper_stroke(stroke)
        while True:
            self.check_stop()
            actual, _ = self.sample()
            measured = self.collision_stroke(actual[6])
            # A near endpoint still needs a measured settling window. Do not
            # hand off a far-away unfinished opening with reached=false.
            if self.gripper.at_opening(measured, opening):
                self.wait_gripper_still()
                actual, _ = self.sample()
                measured = self.collision_stroke(actual[6])
                if self.gripper.at_opening(measured, opening):
                    self.audio.finish(True)
                    return dict(opening=measured / 80, stroke_mm=measured,
                                reached=self.gripper.at_opening(measured, opening),
                                completed=True, timed_out=False,
                                stationary_confirmed=True,
                                elapsed_seconds=time.monotonic() - started)
            if time.monotonic() >= deadline:
                hold_stroke = measured
                self.command_gripper_stroke(hold_stroke)
                self.wait_gripper_still()
                actual, _ = self.sample()
                measured = self.collision_stroke(actual[6])
                if abs(measured - hold_stroke) > 2.:
                    raise RuntimeError('Gripper opening timed out; measured-position hold was not confirmed')
                self.audio.finish(False)
                return dict(opening=measured / 80, stroke_mm=measured,
                            reached=self.gripper.at_opening(measured, opening),
                            completed=False, timed_out=True, timeout_seconds=timeout_s,
                            elapsed_seconds=time.monotonic() - started,
                            stationary_confirmed=True,
                            hold_requested_at_measured_stroke=True,
                            hold_request_stroke_mm=hold_stroke,
                            warning='Gripper opening time budget expired; measured-position hold confirmed.')
            time.sleep(.1)

    def park_route(self, fold_target=None):
        """Choose a checked route to fold without replaying the move history."""
        actual, _ = self.sample()
        start = list(actual[:6])
        fold = list(self.origin[:6] if fold_target is None else fold_target)
        departure = self.departure if fold_target is None else fold_departure_waypoints(fold)
        corridor = [list(point) for point in reversed(departure)]
        corridor.append(fold)
        for route in ([fold], corridor):
            checked = [start] + route
            try:
                stroke = self.collision_stroke(actual[6])
                self.guard.check_route(checked, stroke, fold_release_origin=fold)
                self.guard.check_route(list(reversed(checked)), stroke, fold_release_origin=fold)
                return route
            except RuntimeError as error:
                if isinstance(error, RouteCollision) or str(error).startswith((
                        'Operating bound rejected route:', 'Shared joint limit rejected',
                        'Fold release route never reaches a collision-free sample')):
                    continue
                raise
        raise ValueError('No checked direct or fold-corridor park route')

    def plan(self, target):
        actual, _ = self.sample()
        maintained = (isinstance(target,dict) and isinstance(target.get('orientation'),dict)
                      and target['orientation'].get('mode') == 'maintain')
        resolved = target
        if maintained:
            actual, velocity, _ = self.motor.measured_enabled_sample()
            if (len(actual) != 7 or len(velocity) != 7 or not all(map(math.isfinite,(*actual,*velocity)))
                    or max(map(abs,velocity)) >= .02
                    or any(not lo <= math.degrees(q) <= hi for q,(lo,hi) in zip(actual[:6],self.limits))):
                raise ValueError('Maintain orientation requires fresh stationary in-limit measured feedback')
            resolved = maintain_measured_target(target,self.guard.bounds.link6_transform_wood(actual[:6]))
        envelope=None
        if isinstance(target,dict) and 'motion_envelope' in target:
            if not maintained or target['motion_envelope']!='short_translation':
                raise ValueError('Short translation requires measured maintain orientation')
            envelope=ShortTranslationEnvelope(self.guard.bounds,actual[:6],target)
        candidate = cartesian_candidate(self.side, self.frame_path, self.urdf, self.guard.bounds,
                                        self.limits, resolved, actual[:6],
                                        self.departure if self.state == 'fold' else [])
        if maintained:candidate['target'] = target
        route = candidate['route']
        if envelope is not None:
            envelope.check_route([list(actual[:6]),*route])
            envelope.check_route(list(reversed([list(actual[:6]),*route])))
            envelope.bind_route([list(actual[:6]),*route])
            candidate['motion_envelope_receipt']=envelope.receipt()
        stroke = self.collision_stroke(actual[6])
        release = self.origin[:6] if self.state == 'fold' else None
        self.guard.check_route([list(actual[:6])] + route, stroke,
                               fold_release_origin=release)
        self.guard.check_route(list(reversed([list(actual[:6])] + route)), stroke,
                               fold_release_origin=release)
        return dict(candidate, fixed_stroke_mm=stroke)

    def pair_state_matches(self, start_state):
        return ((start_state == 'parked' and self.state == 'fold')
                or (start_state == 'holding' and self.state == 'holding'))

    def stationary_start_sample(self, parked_only=False):
        if not self.enabled or self.paused or self.state not in ('fold', 'holding'):
            raise ValueError('An enabled, stationary parked or holding session is required')
        if parked_only and self.state!='fold':
            raise FoldRequired('A confirmed parked state is required before unpack')
        self.check_stop()
        joints, velocities = self.sample()
        if (len(joints) != 7 or len(velocities) != 7
                or not all(math.isfinite(v) for v in (*joints, *velocities))
                or max(map(abs, velocities)) >= .02 or not 0 <= joints[6] <= 80):
            raise ValueError('Stationary, finite in-range feedback is required')
        result = dict(start_rad=list(joints[:6]), fixed_stroke_mm=joints[6],
                      start_state='parked' if self.state == 'fold' else 'holding')
        if self.state == 'holding':
            result['gripper_stroke_bounds_mm'] = [max(0., joints[6]-1.), min(80., joints[6]+1.)]
        return result

    def pair_start_sample(self, parked_only=False):
        return Session.stationary_start_sample(self, parked_only=parked_only)

    def execute(self, request, *, startup_only=False):
        if startup_only and request.get('operation')!='enable':raise ValueError('Startup authorization enables only')
        # The worker command pipe is serialized. Any intervening command invalidates
        # the prepared stage, including a failed or mismatched execution attempt.
        staged = getattr(self, 'prepared_pair', None)
        self.prepared_pair = None
        if request['operation'] == '_run_gripper_pair_member':
            from metal_gripper_pair import run_gripper_worker
            if set(request) != {'operation','arm','stage_id','preview_sha256','pair_channel',
                                'broker_pid','opening','stop_generations'}:
                raise ValueError('Invalid gripper pair worker request')
            generations=request['stop_generations']
            if (set(generations) != {'left','right'}
                    or any(type(g) is not int or g<0 for g in generations.values())):
                raise ValueError('Invalid gripper pair stop generations')
            with connect_to_broker(request['pair_channel'],request['broker_pid'],timeout=2) as channel:
                return run_gripper_worker(self,channel,
                    {k:request[k] for k in ('arm','stage_id','preview_sha256')},
                    generations,request['opening'],acknowledged_hold=PairHoldAcknowledged)
        if request['operation'] == '_gripper_pair_start_sample':
            try:
                return dict(self.pair_start_sample(),worker_pid=os.getpid())
            except JointCurrentPrelimit as exc:
                raise ValueError('Current prelimit during gripper pair observation') from exc
        if request['operation'] == '_run_pair_member':
            if (not staged or set(request) != {'operation', 'arm', 'stage_id', 'preview_sha256',
                                               'pair_channel', 'broker_pid', 'speed_deg_s'}
                    or any(request[k] != v for k, v in staged['identity'].items())
                    or request['broker_pid'] != staged['broker_pid']):
                raise ValueError('No matching prepared pair stage for execution')
            if not self.enabled or self.paused or not Session.pair_state_matches(self, staged['start_state']):
                raise ValueError('Pair execution requires its measured stationary start state')
            self.check_stop()
            if any(stop_generation(self.stop_path.parent, side) != generation
                   for side, generation in staged['generations'].items()):
                raise StaleStop('Stop superseded the prepared pair stage')
            speed = request['speed_deg_s']
            if type(speed) not in (float, int) or not .5 <= speed <= 1.5:
                raise ValueError('Invalid paired reach speed')
            with connect_to_broker(request['pair_channel'], staged['broker_pid'], timeout=2) as channel:
                return self.run_pair_stage(channel, staged['identity'], staged['path'], staged['peer_path'],
                                           WorkerLease(.5), speed, staged['start_state'], staged.get('payload'), staged['member'])
        if request['operation'] in ('_pair_parked_sample', '_pair_start_sample'):
            try:
                return self.pair_start_sample(parked_only=request['operation'] == '_pair_parked_sample')
            except JointCurrentPrelimit as exc:
                raise ValueError('Current prelimit during pair observation') from exc
        if request['operation'] == '_prepare_pair_member':
            if (not self.enabled or self.paused
                    or not Session.pair_state_matches(self, request['member']['start_state'])):
                raise ValueError('Pair preparation requires its measured stationary start state')
            self.check_stop()
            if request['expected_stop_generation'] != stop_generation(self.stop_path.parent, self.side):
                raise StaleStop('Stop superseded preparation')
            self.lease.begin_motion()
            try:
                self.guard.refresh_peer()
                record = prepare_member(self.side, request, self.sample, self.guard)
                try:
                    with connect_to_broker(request['pair_channel'], request['broker_pid'], timeout=2) as channel:
                        transmit(channel, record)
                except IncompleteEnabledFeedback as exc:
                    hold_confirmed = session.hold_and_acknowledge()
                    if session.last_target is not None:
                        session.history.append(session.last_target)
                    session.state = 'holding' if session.enabled else 'disabled'
                    session.paused = True
                    response = paused_response(Paused(str(exc)), hold_confirmed=hold_confirmed,
                                               enabled=session.enabled, fault=session.fault)
                except (OSError, RuntimeError) as exc:
                    raise ValueError('Pair readiness channel closed before acknowledgement') from exc
                def checked(member, route):
                    return CheckedPath([member['start_rad'], *route],
                                       member['joint_margin_rad'], member['fixed_stroke_mm'],
                                       member.get('gripper_stroke_bounds_mm'))
                self.prepared_pair = dict(
                    identity={k: record[k] for k in ('arm', 'stage_id', 'preview_sha256')},
                    broker_pid=request['broker_pid'], start_state=request['member']['start_state'],
                    payload=request['member'].get('payload'), member=request['member'],
                    generations={self.side: request['expected_stop_generation'],
                                 other_arm(self.side): request['peer_stop_generation']},
                    path=checked(request['member'], request['route']),
                    peer_path=checked(request['peer_member'], request['peer_route']))
                return record
            except JointCurrentPrelimit as exc:
                raise ValueError('Current prelimit during preparation') from exc
            finally:
                self.lease.end_motion()
        if request['operation'] in ('plan', 'move', 'nudge_plan', 'nudge_move', 'gripper', 'park', 'unpack') and self.lease:
            if request['operation'] == 'gripper' and request.get('_concurrent_gripper') is True:
                self.lease.begin_gripper_motion()
            else:
                self.lease.begin_motion()
            try:
                self.guard.refresh_peer()
                return self._execute(request)
            except JointCurrentPrelimit as exc:
                if request['operation'] == 'gripper' and request.get('_concurrent_gripper') is True:
                    # Independent auto-recovery would move/open one member while the other is active.
                    raise RuntimeError('Concurrent gripper prelimit: '+str(exc)) from exc
                target=request.get('target')
                if isinstance(target,dict) and target.get('motion_envelope')=='short_translation':
                    raise RuntimeError('Short translation current prelimit; measured hold active') from exc
                raise
            finally:
                self.lease.end_motion()
        return self._execute(request,startup_only=True) if startup_only else self._execute(request)

    def _execute(self, request, *, startup_only=False):
        operation = request['operation']
        if operation == RENTAL_PREPARE:
            try:
                return self.prepare_rental(request)
            except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
                # Private owner log only: fixed internal phase, never payload or
                # exception text. Logging failure cannot enter an SDK hold path.
                try:
                    print(json.dumps(dict(event='rental_prepare_worker_unconfirmed',
                        stage=self.preparation_stage,exception_type=type(exc).__name__,
                        request_id=request.get('request_id'),worker_pid=os.getpid())),file=sys.stderr,flush=True)
                except OSError: pass
                self.invalidate_preparation()
                self.prepared_binding = None
                self.paused = True
                raise PreparationUnavailable('Private rental preparation is unconfirmed') from exc
        if operation == 'unpack':
            if set(request) - UNPACK_FIELDS:
                raise ValueError('unpack accepts no target, speed or other overrides')
            if 'resume_after_pause' in request and type(request['resume_after_pause']) is not bool:
                raise ValueError('resume_after_pause must be a boolean')
        if operation in ('enable', 'move', 'nudge_move', 'gripper', 'park', 'unpack'):
            with command_admission(self.stop_path.parent):
                expected = request.get('expected_stop_generation')
                if expected is not None and (type(expected) is not int or expected != stop_generation(self.stop_path.parent, self.side)):
                    raise StaleStop('expected_stop_generation does not match current stop_generation')
                if operation != 'enable':
                    if (self.paused or self.stop_path.exists()) and request.get('resume_after_pause') is not True:
                        raise ResumeRequired('Arm is paused; resume_after_pause was not set')
                    if request.get('resume_after_pause') is True and expected is None:
                        raise ValueError('resume_after_pause requires expected_stop_generation')
                    invalidate_prepared(self.stop_path.parent, self.side, os.getpid())
                    self.stop_path.unlink(missing_ok=True)
                    self.stop_path.with_suffix('.ack').unlink(missing_ok=True)
                    self.paused = False
        if operation == 'enable':
            if self.enabled:
                raise ValueError('This arm is already enabled')
            self.initialize()
            measured = self.motor.disabled_pose()
            disabled_gripper = read_peer(self.side, self.motor.angles, require_gripper_range=startup_only)
            if disabled_gripper is None:
                raise RuntimeError('No fresh disabled gripper feedback')
            if startup_only and (disabled_gripper.overopen_rad>0 or not 0<=measured[6]<=80):
                raise ValueError('Clean startup requires a gripper needing no recovery motion')
            self.require_folded_start(measured)
            if max(abs(a - b) for a, b in zip(measured[:6], self.origin[:6])) > math.radians(.5):
                raise ValueError('Supported start changed after collision checking')
            if not self.audio.available:
                raise ValueError('Station start cue is unavailable')
            self.audio.begin()
            with command_admission(self.stop_path.parent):
                self.check_stop()
                expected = request.get('expected_stop_generation')
                if expected is not None and expected != stop_generation(self.stop_path.parent, self.side):
                    raise StaleStop('A newer stop superseded enable during preflight')
                enabled_generation = stop_generation(self.stop_path.parent,self.side)
                self.lease.command(self.motor.target, measured[:6])
                self.enabled = True
                self.lease.command(self.motor.enable)
            deadline = time.monotonic() + ENABLE_FEEDBACK_TIMEOUT_S
            while True:
                self.check_stop()
                try:
                    self.sample()
                    break
                except IncompleteEnabledFeedback:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.01)
            rx_path = Path('/sys/class/net') / self.motor.bus / 'statistics/rx_packets'
            self.current_monitor = ActuatorCurrentMonitor(
                self.motor.bus, self.motor.sdk.GetMotorCurrent,
                lambda: int(rx_path.read_text()), self.notice, self.settings,
                is_moving=lambda: self.state == 'moving',
                read_temperature=self.motor.sdk.GetRotorTemperature)
            self.current_monitor.start()
            if not startup_only:
                self.recover_overopen_gripper(disabled_gripper.overopen_rad)
                self.recover_operating_gripper()
            elif not 0<=self.motor.sample()[0][6]<=80:
                raise RuntimeError('Enabled gripper requires supervised recovery')
            self.watch_thread = threading.Thread(target=self.watch, daemon=True)
            self.watch_thread.start()
            self.state = 'fold'
            self.qualify_owner_park_anchor(enabled_generation)
            self.motor.recording.set_stage('fold')
            self.audio.finish(True)
            return {'joints_deg': list(map(math.degrees, measured[:6]))}
        if operation == 'disable':
            if request.get('operator_confirmed') is not True:
                raise ValueError('Confirm physical support before removing torque')
            self.state = 'disabling'
            self.motor.disable()
            time.sleep(.2)
            self.motor.disabled_pose()
            self.enabled = False
            self.watch_stop.set()
            self.state = 'disabled'
            self.motor.event('disabled', 'Verified seven motors disabled')
            return {'disabled': True}
        if self.fault:
            raise RuntimeError(self.fault)
        if not self.enabled:
            raise ValueError('Enable a supervised session first')
        if operation in ('plan', 'move', 'nudge_plan', 'nudge_move'):
            if operation in ('move', 'nudge_move'):
                self.recover_operating_gripper()
            target = request.get('target')
            if operation in ('nudge_plan', 'nudge_move'):
                actual, _ = self.sample()
                transform = self.guard.bounds.link6_transform_wood(actual[:6])
                frame = json.loads(self.frame_path.read_text())
                tip = frame[f'{self.side}_link6_T_jaw_midpoint_translation_m']
                target = tool_relative_target(transform, tip, request.get('adjustment'))
            plan = self.plan(target)
            if operation in ('plan', 'nudge_plan'):
                return plan
            if isinstance(target, dict) and target.get('orientation', {}).get('mode') == 'maintain':
                self.motion_trace = MotionTrace(dict(side=self.side, operation=operation,
                    request_id=str(request.get('request_id', ''))[:128],
                    profile=getattr(self, 'profile', None), settings=dict(self.settings), plan=plan))
                self.motor.motion_trace = self.motion_trace
            if target.get('motion_envelope')=='short_translation':
                envelope=ShortTranslationEnvelope(self.guard.bounds,plan['start_rad'],target)
                envelope.trace = getattr(self, 'motion_trace', None)
                result=self.stream(plan['route'],self.settings['broad_deg_s'],translation_envelope=envelope)
            else:result = self.stream(plan['route'], self.settings['broad_deg_s'])
            return {**result, 'target': plan['target']}
        if operation == 'unpack':
            # Reuse the initialized, commissioned fold corridor. No client geometry,
            # speed, enable or alternative departure route is accepted here.
            start = self.stationary_start_sample(parked_only=True)
            measured = start['start_rad'] + [start['fixed_stroke_mm']]
            self.require_folded_start(measured)
            if (len(self.origin) != 7 or not all(map(math.isfinite, self.origin))
                    or max(abs(a-b) for a, b in zip(measured[:6], self.origin[:6])) > math.radians(.5)):
                raise ValueError('Supported start changed after collision checking')
            departure = fold_departure_waypoints(self.origin[:6])
            if not departure or self.departure != departure:
                raise ValueError('The commissioned departure corridor is unavailable or changed')
            # stream checks the entire measured route forward and backward before
            # writing, and retains the normal peer/current/stop guards per target.
            result = self.stream(departure, self.settings['fold_deg_s'])
            if not result.get('reached'):
                raise Paused('Departure endpoint was not reached')
            final = self.stationary_start_sample()
            endpoint = final['start_rad']
            if max(abs(a-b) for a, b in zip(endpoint, departure[-1])) > math.radians(2):
                raise Paused('Departure endpoint changed after settling')
            self.guard.check_route([endpoint], self.collision_stroke(final['fixed_stroke_mm']))
            self.check_stop()
            self.confirmed_pose = endpoint.copy()
            return {**result, 'unpacked': True}
        if operation == 'park':
            nominal = request.get('at_nominal_zero', FOLD.get('park_at_nominal_zero', False))
            if request.get('at_nominal_zero') is True and request.get('operator_confirmed') is not True:
                raise ValueError('Confirm physical support at nominal zero')
            fold = [0.] * 6 if nominal else list(self.origin[:6])
            park_generation = stop_generation(self.stop_path.parent,self.side)
            self.recover_operating_gripper()
            result = self.stream(self.park_route(fold if nominal else None),
                                 self.settings['fold_deg_s'], fold_contact_origin=fold)
            if nominal:
                result['fold_target_deg'] = [0.] * 6
            if result['reached']:
                self.state = 'holding'
                self.qualify_owner_park_anchor(park_generation,commissioned_park=True)
                try:
                    print(json.dumps(dict(event='park_origin_commissioned',arm=self.side,
                        request_id=str(request.get('request_id',''))[:128],
                        stop_generation=park_generation,declared_target_deg=list(map(math.degrees,fold)),
                        measured_origin_rad=list(self.origin[:6]),gripper_stroke_mm=self.origin[6],
                        guarded_departure=True,unix_time_second=time.time(),monotonic_time_second=time.monotonic())),
                        file=sys.stderr,flush=True)
                except (OSError,ValueError,TypeError):pass  # Owner evidence cannot change the terminal result.
            return result
        if operation == 'gripper':
            opening = request.get('opening')
            if type(opening) not in (int, float):
                raise ValueError('opening must be a number in [0,1]')
            stroke = self.gripper.stroke_for_opening(opening)
            self.recover_operating_gripper()
            actual, _ = self.sample()
            if stroke < actual[6]:
                options = {'fold_origin': self.origin[:6]} if self.state == 'fold' else {}
                self.guard.check_gripper_sweep(actual[:6], self.collision_stroke(actual[6]), stroke,
                                               **options)
                self.audio.begin()
                result = self.close_gripper_to_contact(stroke)
                self.wait_gripper_still()
                self.audio.finish(result['completed'])
                return result
            return self.open_gripper(opening, stroke)
        raise ValueError('Unknown session operation')

    def open_gripper(self, opening, stroke):
        actual, _ = self.sample()
        options = {'fold_origin': self.origin[:6]} if self.state == 'fold' else {}
        self.guard.check_gripper_sweep(actual[:6], self.collision_stroke(actual[6]), stroke,
                                       **options)
        self.audio.begin()
        return self.finish_gripper_opening(opening, stroke)

    def close(self):
        self.invalidate_preparation()
        self.watch_stop.set()
        if self.watch_thread is not None:
            self.watch_thread.join(timeout=1)
        if self.current_monitor is not None:
            self.current_monitor.stop()
        if self.motor is not None:
            self.motor.close()
        if self.guard is not None:
            self.guard.close()
        if self.lease is not None:
            self.lease.close()


def main():
    import secrets
    startup_token=os.environ.pop('ARMFARM_INTERNAL_STARTUP_TOKEN',None)
    side, stop_path = sys.argv[1:]
    output = os.fdopen(os.dup(sys.stdout.fileno()), 'w', buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    with contextlib.redirect_stdout(sys.stderr):
        session = Session(side, stop_path)
        try:
            while True:
                if not select.select([sys.stdin], [], [], .05)[0]:
                    if session.enabled and not session.fault:
                        session.poll_idle()
                    continue
                line = sys.stdin.readline()
                if not line:
                    if not session.enabled:
                        break
                    session.invalidate_preparation()
                    session.hold()
                    session.state = 'fault'
                    session.fault = 'Broker disconnected; operator closeout is required'
                    session.persist_startup_fault()
                    time.sleep(.2)
                    continue
                try:
                    request = json.loads(line)
                    authorization=request.pop('_startup_token',None)
                    startup_only=authorization is not None
                    if startup_only and (not isinstance(authorization,str) or not startup_token
                            or not secrets.compare_digest(authorization,startup_token)):
                        raise ValueError('Invalid private startup authorization')
                    if startup_only:startup_token=None
                    result = session.execute(request,startup_only=True) if startup_only else session.execute(request)
                    response = dict(ok=True, state=session.state, result=result)
                except (RouteCollision, CameraTableClearanceRejected, OperatingBoundRejected) as exc:
                    if session.state == 'moving':
                        hold_confirmed = session.hold_and_acknowledge()
                        session.state = 'holding' if session.enabled else 'disabled'
                        session.paused = True
                        response = paused_response(Paused(str(exc)), hold_confirmed=hold_confirmed,
                                                   enabled=session.enabled, fault=session.fault)
                    else:
                        response = error('rejected', str(exc))
                except StaleStop as exc:
                    response = error('stale_stop_generation', str(exc))
                except FoldRequired as exc:
                    response = error('fold_required', str(exc), False)
                except ResumeRequired as exc:
                    response = error('resume_required', str(exc))
                except PreparationUnavailable as exc:
                    response = error('preparation_unavailable', str(exc), False)
                except (ValueError, subprocess.SubprocessError) as exc:
                    response = error('rejected', str(exc))
                except JointCurrentPrelimit as exc:
                    try:
                        result = session.recover_prelimit(str(exc))
                        response = error('prelimit_recovered', str(exc))
                        response['result'] = result
                    except (OSError, RuntimeError, ValueError, Paused) as recovery_error:
                        session.hold()
                        session.fault = f'{exc}; recovery stopped: {recovery_error}'
                        session.state = 'fault'
                        session.audio.fault()
                        response = error('hardware_fault', session.fault, False)
                except Paused as exc:
                    hold_confirmed = False
                    if not isinstance(exc, PairHoldAcknowledged) or not session.stop_acknowledged():
                        hold_confirmed = session.hold_and_acknowledge()
                    if session.last_target is not None:
                        session.history.append(session.last_target)
                    session.state = 'holding' if session.enabled else 'disabled'
                    session.paused = True
                    response = paused_response(exc, hold_confirmed=hold_confirmed,
                                               enabled=session.enabled, fault=session.fault)
                except IncompleteEnabledFeedback as exc:
                    hold_confirmed = session.hold_and_acknowledge()
                    if session.last_target is not None:
                        session.history.append(session.last_target)
                    session.state = 'holding' if session.enabled else 'disabled'
                    session.paused = True
                    response = paused_response(Paused(str(exc)), hold_confirmed=hold_confirmed,
                                               enabled=session.enabled, fault=session.fault)
                except (OSError, RuntimeError) as exc:
                    session.invalidate_preparation()
                    held = session.hold()
                    session.fault = str(exc)
                    session.state = 'fault' if session.enabled else 'disabled'
                    if session.motor is not None:
                        session.motor.event('armfarm_fault_hold',
                                            'confirmed' if held else 'unconfirmed')
                    session.audio.fault()
                    response = error('hardware_fault', str(exc), False)
                if session.fault:session.persist_startup_fault()
                session.finish_motion_trace(response)
                response['paused'] = session.paused
                response['owner_prepared'] = getattr(session,'owner_prepared',False)
                if request.get('operation')=='enable' and response.get('ok') is True and response['owner_prepared']:
                    response['owner_park_joints_rad'] = list(session.park_confirmation)
                response['state'] = session.state
                print(json.dumps(response, allow_nan=False), file=output, flush=True)
                if not session.enabled:
                    break
        finally:
            if not session.enabled:
                session.close()


if __name__ == '__main__':
    main()
