#!/usr/bin/env python3
"""Local ArmFarm broker with guarded, station-owned clean-start enable policy."""

import argparse
import contextlib
from collections import deque
import hashlib
import json
import math
import os
import platform
from pathlib import Path
import re
import select
import socket
import socketserver
import sqlite3
import stat
import subprocess
import sys
import threading
import time
from uuid import UUID, uuid4

from metal_actuator_current_gate import actuator_limits
from metal_pair_barrier import prepare_both
from metal_pair_coordinator import CheckedPath, accept_worker, coordinate, listen_for_worker, receive
from metal_peer_state import other_arm, verify_disabled_motors
from metal_motion_audio import MotionAudio
from metal_settings import read_profiles
from metal_rental import RentalAdmission, RentalDenied, MOTIONS as RENTAL_MOTIONS
from metal_rental_reads import NativeReads, READ_OPERATIONS, camera_capabilities, validate_read_request
from metal_rental_prepare import OPERATION as RENTAL_PREPARE, invalidate as invalidate_prepared, proof_path, MAX_AGE_S, SAMPLE_MAX_AGE_S


ARMS = ('left', 'right')
PAIR_STAGE_OPERATIONS = ('plan_pair', 'stage_pair', 'execute_pair', 'gripper_pair')
STOP_ACK_TIMEOUT_S = 2
MAX_MOTION_QUEUE_WAIT_S = 900
OPERATIONS = ('capabilities', 'observe', 'enable', 'plan', 'move', 'nudge_plan', 'nudge_move',
              'gripper', 'park', 'unpack', 'disable', 'stop', 'reset_broker', 'super_reset',
              'turn_start', 'turn_end', 'telemetry', 'camera_frame', 'project_pixel')
UNPACK_FIELDS = frozenset(('operation', 'arm', 'request_id', 'expected_stop_generation', 'resume_after_pause'))
DEFAULT_SOCKET = Path.home() / '.cache/armfarm-metal/control.sock'


def source_hashes():
    root = Path(__file__).parent
    return {name: hashlib.sha256((root / name).read_bytes()).hexdigest()
            for name in ('metal_armfarm_bridge.py', 'metal_armfarm_worker.py',
                         'metal_peer_state.py', 'metal_motion_guard.py', 'metal_gripper_pair.py', 'metal_pair_barrier.py', 'metal_pair_coordinator.py', 'metal_pair_payload.py',
                         'metal_peer_scene.py', 'metal_station_arm.py', 'emma_joint_profile.py', 'metal_rental.py', 'metal_rental_reads.py', 'metal_rental_prepare.py', 'metal_projection.py',
                         'metal_kinematic_model.py', 'metal_move_group.launch.py',
                         'metal_session_recording.py', 'metal_evidence.py', 'metal_motion_trace.py',
                         'metal_startup_policy.py', 'metal_ownership.py', 'metal_operator_access.py',
                         'run-metal-armfarm-worker.sh', '../shared-joint-profile.json',
                         '../left-gravity-offsets.txt', '../right-gravity-offsets.txt',
                         '../camera-wood-frame-provisional.json', '../right-camera-wood-frame-provisional.json',
                         '../metal_sdk/lib/x64/libmetal_sdk_x64.so')}


def public_workspace_geometry(arm, root=None):
    # Identical physical datum choice to LeftJawOperatingBounds; no camera-pixel
    # calibration is asserted and fitted model bases never override a datum.
    root=Path(root) if root is not None else Path(__file__).resolve().parent.parent
    path=root/('camera-wood-frame-provisional.json' if arm=='left' else 'right-camera-wood-frame-provisional.json')
    try:
        if arm not in ARMS or path.is_symlink() or path.stat().st_size>65536:
            return {}
        raw=path.read_bytes();frame=json.loads(raw)
        if frame.get('frame')!='camera_wood' or frame.get('arm','left')!=arm:
            return {}
        physical='physical_datum_wood_T_'+arm+'_base'
        matrix=frame.get(physical,frame.get('wood_T_'+arm+'_base'))
        if (type(matrix) is not list or len(matrix)!=4 or any(type(row) is not list or len(row)!=4 for row in matrix)
                or any(type(v) not in (int,float) or not math.isfinite(v) for row in matrix for v in row)
                or matrix[3]!=[0,0,0,1]):
            return {}
        j1=[matrix[0][3]*1000,matrix[1][3]*1000]
        if not all(math.isfinite(v) for v in j1):return {}
        return dict(workspace_geometry=dict(frame='wood',units='mm',
            j1_xy_mm=j1,source='commissioned_operating_bounds',
            datum_kind='physical_datum' if physical in frame else 'model_base_fallback',
            calibration_sha256=hashlib.sha256(raw).hexdigest(),pixel_calibration_known=False))
    except (OSError,ValueError,TypeError,KeyError):
        return {}


def read_boot_id():
    try:
        return str(UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip()))
    except (OSError, ValueError):
        return None


@contextlib.contextmanager
def command_admission(root):
    import fcntl
    with (Path(root) / 'command-admission.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def stop_generation(root, arm):
    try:
        value = json.loads((Path(root) / f'stop-generation-{arm}.json').read_text())
    except FileNotFoundError:
        return 0
    if type(value) is not int or value < 0:
        raise ValueError('Invalid persisted stop generation')
    return value


def error(code, message, recoverable=True):
    return {'ok': False, 'error': {'code': code, 'message': message, 'recoverable': recoverable}}


def correlated(request, response):
    """Correlation only: an echoed ID never certifies execution or completion."""
    result = dict(response)
    for field in ('arm', 'operation', 'request_id'):
        result.setdefault(field, request[field])
    return result


def pair_capabilities(result, *, execution_available):
    """Describe the active pair profile and the operations this backend serves."""
    result.update(modes=['cooperative'], cooperative='paired execution' if execution_available else 'paired preparation',
                  members=list(ARMS), paired_execution_available=execution_available)
    result['concurrent_grippers'] = execution_available
    result['synchronized_gripper_start'] = execution_available
    result['operations'].extend(('plan_pair', 'stage_pair', 'stop_pair'))
    if execution_available:
        result['operations'].extend(('execute_pair','gripper_pair'))
        result['scheduling'] = 'One staged pair action coordinates both worker trajectories'
    else:
        result['scheduling'] = 'Individual moves take turns. Both parked workers can prepare a shared plan.'
    return result


def validate_request(request):
    if not isinstance(request, dict) or request.get('arm') not in ARMS:
        raise ValueError('arm must be left or right')
    if request.get('operation') not in (*OPERATIONS, 'stop_pair', RENTAL_PREPARE, *PAIR_STAGE_OPERATIONS):
        raise ValueError('Unknown Metal operation')
    if 'operator_access' in request:
        if request['operator_access'] is not True or '_rental' in request:
            raise ValueError('Explicit separate owner operator intent required')
        checked = dict(request); checked.pop('operator_access')
        validate_request(checked)
        return request
    if '_startup_token' in request:
        raise ValueError('Startup authorization is native-broker internal only')
    if request['operation'] == RENTAL_PREPARE:
        if (set(request) != {'arm','operation','request_id','_rental','expires_at','predecessor','expected_stop_generation'}
                or not _finite(request['expires_at']) or type(request['expected_stop_generation']) is not int
                or request['expected_stop_generation'] < 0):
            raise ValueError('Private rental preparation requires its exact bound frame')
    if request['operation'] in READ_OPERATIONS: validate_read_request(request)
    if request['operation'] in ('plan','move'):
        target=request.get('target')
        orientation=target.get('orientation') if isinstance(target,dict) else None
        if isinstance(target,dict) and 'motion_envelope' in target:
            if target['motion_envelope']!='short_translation' or orientation!={'mode':'maintain'}:
                raise ValueError('Only the owner-fixed short_translation maintain preset is supported')
        if isinstance(orientation,dict):
            if orientation.get('mode') == 'maintain' and orientation != {'mode':'maintain'}:
                raise ValueError('Maintain orientation accepts only mode=maintain')
            if '_rental' in request and orientation.get('mode') == 'matrix':
                raise ValueError('Rental clients cannot supply rotation matrices')
    if request['operation'] == 'unpack':
        if set(request) - UNPACK_FIELDS - {'_rental'}:
            raise ValueError('unpack accepts no target, speed or other overrides')
        if 'resume_after_pause' in request and type(request['resume_after_pause']) is not bool:
            raise ValueError('resume_after_pause must be a boolean')
    if request['operation'] in ('enable', 'disable', 'reset_broker', 'super_reset') and request.get('operator_confirmed') is not True:
        raise ValueError('Operator confirmation is required for enable, supported disable or broker reset')
    if request['operation'] == 'super_reset':
        if (set(request) - {'operation','arm','request_id','operator_confirmed','expected_stop_generation'}
                or type(request.get('expected_stop_generation')) is not int or request['expected_stop_generation'] < 0):
            raise ValueError('Super reset requires an exact Stop generation and accepts no overrides')
    if 'expected_stop_generations' in request:
        expected = request['expected_stop_generations']
        if (request['operation'] not in ('stop_pair', 'gripper_pair') or not isinstance(expected, dict)
                or set(expected) != set(ARMS)
                or any(type(value) is not int or value < 0 for value in expected.values())):
            raise ValueError('Conditional pair stop requires both nonnegative integer generations')
    if '_concurrent_gripper' in request or '_gripper_barrier' in request:
        raise ValueError('Concurrent gripper mode is broker-owned')
    if 'at_nominal_zero' in request:
        if request['operation'] != 'park' or type(request['at_nominal_zero']) is not bool:
            raise ValueError('at_nominal_zero must be a boolean on a park request')
        if request['at_nominal_zero'] and request.get('operator_confirmed') is not True:
            raise ValueError('Explicit zero park requires confirmed physical support at zero')
    if request['operation'] in ('turn_start', 'turn_end'):
        turn = request.get('turn_id')
        if not isinstance(turn, str) or not 1 <= len(turn) <= 128:
            raise ValueError('Turn audio requires a turn_id of 1..128 characters')
    return request


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _process_starttime(pid):
    return Path('/proc/%d/stat' % pid).read_text().rsplit(')', 1)[1].split()[19]


def _recording_identity(arm, row, stack, path, expected):
    """Validate the owner/current-worker identity independently of motor health."""
    if (not isinstance(expected.get('source_revision'), str)
            or not re.fullmatch('[0-9a-f]{40}', expected['source_revision'])
            or type(expected.get('feedback_source_sha256')) is not dict
            or set(expected['feedback_source_sha256']) != {'decoder', 'sdk_header'}
            or any(not isinstance(value, str) or not re.fullmatch('[0-9a-f]{64}', value)
                   for value in expected['feedback_source_sha256'].values())):
        raise ValueError('Installed native source and calibration provenance required')
    bus = {'left': 'can0', 'right': 'can1'}[arm]
    session = row.get('recording_session_id')
    if (not isinstance(session, str) or path.name != session + '.sqlite3'
            or stack.get('recording_session_id') != session or row.get('bus') != bus
            or stack.get('arm', {}).get('bus') != bus):
        raise ValueError('Recording identity mismatch')
    for field in ('os_boot_id', 'adapter_source_sha256', 'feedback_source_sha256', 'source_revision'):
        if row.get(field) != expected[field] or stack.get(field) != expected[field]:
            raise ValueError('Recording provenance mismatch')
    pid = row.get('worker_pid')
    if type(pid) is not int or pid <= 0 or stack.get('worker_pid') != pid:
        raise ValueError('Recording worker missing')
    started = row.get('worker_starttime')
    if (not isinstance(started, str) or not started.isdecimal() or stack.get('worker_starttime') != started
            or _process_starttime(pid) != started):
        raise ValueError('Recording worker process identity changed')
    if os.getpgid(pid) != expected['worker_pid']:
        raise ValueError('Recording worker changed')
    return pid, started


def _qualified_snapshot(arm, row, stack, path, expected, now, monotonic):
    """Validate retained native replies; never query hardware or refresh a sample."""
    pid, started = _recording_identity(arm, row, stack, path, expected)
    session = row['recording_session_id']
    sample = row.get('motor_feedback')
    if (type(sample) is not dict or set(sample) != {'schema_version', 'source', 'boot_id',
            'sample_unix_time_second', 'sample_monotonic_time_second', 'motors', 'joints_rad', 'joints_deg', 'gripper'}
            or type(sample['schema_version']) is not int or sample['schema_version'] != 1
            or sample['source'] != 'native_motor_feedback' or sample['boot_id'] != expected['os_boot_id']):
        raise ValueError('Complete native feedback envelope required')
    timestamp, captured = sample['sample_unix_time_second'], sample['sample_monotonic_time_second']
    if (not _finite(timestamp) or not 0 <= now - timestamp <= .5
            or not _finite(captured) or not 0 <= monotonic - captured <= .5):
        raise ValueError('Native feedback expired or future dated')
    motors = sample['motors']
    if (type(motors) is not list or len(motors) != 7 or
            any(type(motor) is not dict or type(motor.get('id')) is not int for motor in motors)
            or {motor['id'] for motor in motors} != set(range(1, 8))):
        raise ValueError('Seven unique motor replies required')
    motors = sorted(motors, key=lambda motor: motor['id'])
    received, statuses, decoded = [], [], []
    for motor in motors:
        instant = motor.get('received_unix_time_second')
        if not _finite(instant) or not 0 <= now - instant <= .5:
            raise ValueError('One motor reply expired or future dated')
        received.append(instant)
        raw = bytes.fromhex(motor['raw_reply_hex'])
        if len(raw) != 8 or raw[0] & 15 != motor['id']:
            raise ValueError('Raw motor reply identity mismatch')
        status = raw[0] >> 4
        if (type(motor.get('status')) is not int or motor['status'] != status or status not in (0, 1)
                or motor.get('connected') is not True or motor.get('faults') != []):
            raise ValueError('Unhealthy native motor feedback')
        statuses.append(status)
        position = (int.from_bytes(raw[1:3], 'big') / 65535 * 2 - 1) * 6.28
        bits = raw[3] << 4 | raw[4] >> 4
        velocity = (bits / 4095 * 2 - 1) * (10 if motor['id'] <= 4 else 30)
        for field, value in (('position_rad', position), ('velocity_rad_s', velocity)):
            if not _finite(motor.get(field)) or abs(motor[field] - value) > 1e-12:
                raise ValueError('Motor normalization does not match retained reply')
        if (not _finite(motor.get('current_a')) or not _finite(motor.get('temperature_c'))
                or motor['temperature_c'] != raw[7] or motor.get('current_source') != 'inferred_phase_current'):
            raise ValueError('Incomplete native motor measurements')
        decoded.append(dict(motor, age_seconds=now - instant))
    if len(set(statuses)) != 1 or timestamp != min(received):
        raise ValueError('Mixed motor power or refreshed sample timestamp')
    for field, values in (('joints_rad', [motor['position_rad'] for motor in decoded[:6]]),
                          ('joints_deg', [math.degrees(motor['position_rad']) for motor in decoded[:6]])):
        if (type(sample[field]) is not list or len(sample[field]) != 6
                or any(not _finite(value) or abs(value - actual) > 1e-10 for value, actual in zip(sample[field], values))):
            raise ValueError('Joint normalization mismatch')
    gripper = sample['gripper']
    if (type(gripper) is not dict or set(gripper) != {'opening', 'stroke_mm', 'position_rad', 'velocity_rad_s'}
            or any(not _finite(value) for value in gripper.values())
            or not 0 <= gripper['stroke_mm'] <= 80 or gripper['opening'] != gripper['stroke_mm'] / 80
            or gripper['position_rad'] != decoded[6]['position_rad']
            or gripper['velocity_rad_s'] != decoded[6]['velocity_rad_s']):
        raise ValueError('Current gripper measurement required')
    return dict(arm=arm, state=row.get('control_stage', 'unknown'), source='native_motor_feedback',
                sample_unix_time_second=timestamp, age_seconds=now - timestamp, fresh=True,
                recording_path=str(path), recording_session_id=session, worker_pid=pid,
                worker_starttime=started,
                os_boot_id=expected['os_boot_id'], adapter_source_sha256=expected['adapter_source_sha256'],
                source_revision=expected['source_revision'],
                sdk_header_sha256=expected['feedback_source_sha256']['sdk_header'],
                feedback_source_sha256=expected['feedback_source_sha256'], motors=decoded,
                joints_rad=sample['joints_rad'], joints_deg=sample['joints_deg'], gripper=dict(gripper), warnings=[])


def current_recording(arm, expected, root=None):
    """Read only the current worker's existing recording, including fault data."""
    root = Path(root or Path.home() / 'metal-recordings')
    for path in sorted(root.glob('*.sqlite3'), reverse=True)[:40]:
        try:
            with contextlib.closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True, timeout=.2)) as db:
                row = db.execute('SELECT data_json FROM telemetry ORDER BY monotonic_s DESC LIMIT 1').fetchone()
                stack = db.execute("SELECT value FROM metadata WHERE key='stack'").fetchone()
            if row is None or stack is None: continue
            row, stack = json.loads(row[0]), json.loads(stack[0])
            _recording_identity(arm, row, stack, path, expected)
            return dict(path=path, row=row, stack=stack, expected=expected)
        except (sqlite3.Error, OSError, KeyError, ValueError, TypeError, AttributeError, IndexError):
            continue
    return None


def latest_snapshot(arm, root=None, *, expected=None):
    root = Path(root or Path.home() / 'metal-recordings')
    bus = {'left': 'can0', 'right': 'can1'}[arm]
    for path in sorted(root.glob('*.sqlite3'), reverse=True)[:40]:
        try:
            with contextlib.closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True, timeout=.2)) as db:
                record = db.execute('SELECT data_json FROM telemetry ORDER BY monotonic_s DESC LIMIT 1').fetchone()
                if expected is not None:
                    metadata = db.execute("SELECT value FROM metadata WHERE key='stack'").fetchone()
            if record is None:
                continue
            row = json.loads(record[0])
            if row.get('bus') != bus:
                continue
            if expected is not None:
                if metadata is None: continue
                return _qualified_snapshot(arm, row, json.loads(metadata[0]), path, expected, time.time(), time.monotonic())
            age = time.time() - row['sample_unix_time_second']
            fresh = _finite(age) and 0 <= age <= .5 and row.get('can_fresh_boolean') is True
            limits = actuator_limits(bus)
            motors = []
            for index, limit in enumerate(limits):
                motors.append(dict(id=index + 1, name=limit.name,
                                   position_rad=row['joint_position_radian'][index] if index < 6 else None,
                                   velocity_rad_s=row['joint_velocity_radian_per_second'][index] if index < 6 else None,
                                   current_a=row['motor_current_sdk'][index] / limit.sdk_per_phase_amp,
                                   current_source='inferred_phase_current',
                                   temperature_c=row['rotor_temperature_celsius'][index],
                                   status=row['motor_status'][index], connected=fresh,
                                   faults=[] if row['motor_status'][index] in (0, 1)
                                   else [f"Motor reported status {row['motor_status'][index]}"]))
            return dict(arm=arm, state=row.get('control_stage', 'unknown'), source='metal_session_recording',
                        sample_unix_time_second=row['sample_unix_time_second'], age_seconds=age,
                        fresh=fresh, recording_path=str(path), motors=motors,
                        joints_rad=row['joint_position_radian'][:6],
                        joints_deg=list(map(math.degrees, row['joint_position_radian'][:6])),
                        gripper=dict(opening=row['gripper_stroke_mm'] / 80,
                                     stroke_mm=row['gripper_stroke_mm']),
                        warnings=[] if fresh else ['Latest recorded feedback is stale'])
        except (sqlite3.Error, OSError, KeyError, ValueError, IndexError, TypeError, AttributeError, OverflowError):
            continue
    return dict(arm=arm, state='unknown', source='metal_session_recording', fresh=False,
                age_seconds=None, motors=[], warnings=['No recorded feedback is available'])


def recent_rated_current_warning(snapshot):
    if snapshot.get('state') == 'armfarm_current_over_rated':
        return True
    path = snapshot.get('recording_path')
    if not path:
        return False
    try:
        with contextlib.closing(sqlite3.connect(Path(path).resolve().as_uri() + '?mode=ro',
                                                uri=True, timeout=.2)) as db:
            return db.execute('SELECT 1 FROM events WHERE unix_s > ? AND '
                              'description LIKE ? LIMIT 1',
                              (time.time() - 180, '%current above timed threshold for ten seconds.%'))\
                     .fetchone() is not None
    except (OSError, sqlite3.Error):
        return False


def completed_gripper(response):
    """Contact hold is a valid close outcome; incomplete/unknown routines are not."""
    result = response.get('result', {})
    return (response.get('ok') is True and result.get('completed') is True
            and result.get('timed_out') is not True and result.get('current_limited') is not True
            and (result.get('reached') is True or result.get('contact_hold') is True))


class Broker:
    def startup_policy(self,arm):
        from metal_startup_policy import StartupPolicy
        return StartupPolicy(self.startup_directory,arm)

    def latch_startup_fault(self,arm,reason='fault'):
        try:self.startup_policy(arm).fault(reason)
        except (OSError,ValueError):
            # Existing active-session markers also fence an uncertain restart.
            print('Could not persist startup fault latch; owner review required',file=sys.stderr,flush=True)

    def startup_status(self,arm):
        path=self.startup_directory/('clean-startup-'+arm+'.json')
        if not path.exists() and not path.is_symlink():return dict(reset_required=False,reason='clean')
        try:
            value=self.startup_policy(arm).load()
            worker=self.workers[arm]
            required=(value['phase']=='latched' or value['phase'] in ('pending','running')
                      and (worker is None or worker.poll() is not None))
            return dict(reset_required=required,reason=value['reason'])
        except (OSError,ValueError,TypeError,KeyError):return dict(reset_required=True,reason='unknown_metadata')

    def startup_history(self,arm,*,recovering=False):
        """Recognize retained historical recovery receipts without deleting them."""
        if self.active_paths[arm].exists() or self.active_paths[arm].is_symlink():raise ValueError('Native session still recorded')
        path=self.interrupted_paths[arm]
        if not path.exists() and not path.is_symlink():return None
        info=path.lstat()
        if path.is_symlink() or info.st_uid!=os.getuid() or info.st_nlink!=1 or info.st_mode&0o022 or info.st_size>65536:raise ValueError('Unknown historical native marker')
        value=json.loads(path.read_bytes())
        if (type(value) is not dict or type(value.get('session')) is not dict or value['session'].get('arm')!=arm):raise ValueError('Unknown historical native identity')
        resolved=value.get('reset_on_boot') or value.get('enable_verified_on_boot')
        if resolved is not None:str(UUID(resolved))
        if not recovering and resolved is None:raise ValueError('Historical motor session needs explicit recovery')
        return value

    def retire_startup_warning(self,arm):
        value=self.startup_history(arm,recovering=True)
        if value is not None:
            if self.boot_id is None:raise ValueError('Current boot identity is unavailable')
            self.save_receipt(self.interrupted_paths[arm],dict(value,reset_on_boot=self.boot_id,reset_unix_s=time.time()))
        self.recovery_warnings[arm]=None

    def startup_deferred(self):
        updates=Path.home()/'armfarm/updates'
        protected=Path.home()/'armfarm/protected-rental'
        paths=(updates/'transaction.json',updates/'station-maintenance/active.json',
               protected/'.station-install-lock',protected/'.camera-network-lock',
               protected/'CAMERA_NETWORK_BLOCKED.json',protected/'.disabled-reconciliation-lock',
               *(proof_path(self.root,arm) for arm in ARMS))
        return any(path.exists() or path.is_symlink() for path in paths) or bool(self.pending_preparations)

    def startup_evidence(self,arm,ownership,*,reserved=False,recovering=False):
        """Actual local provenance and feedback only; never human assertions."""
        from protected_rental.qualify_feedback import FeedbackQualification
        from metal_peer_state import read_motor_replies,MOTOR_IDS
        if ownership is None:raise ValueError('Native ownership configuration required')
        profile=ownership.selection()
        expected='emma' if platform.node()=='emma-x0' else platform.node()
        if profile['station']!=expected or profile['mode']!='dual':raise ValueError('Exact dual ownership required')
        ownership.rental.transition()  # Existing read-only no-owner/history guard.
        # Stop acknowledgement is not an E-stop reset. An explicit emergency
        # latch remains blocked until the existing operator recovery path clears it.
        for side in (() if recovering else ARMS):
            known=self.startup_policy(side).load()
            if known is not None and known['phase']=='latched':raise ValueError('Station fault latch requires explicit recovery')
        sides=(arm,) if recovering else ARMS
        if (any(self.recovery_required[side] for side in sides) or any(self.current_care[side] for side in sides)
                or any(self.states[side] in ('fault','stopping') for side in sides)
                or self.workers[arm] is not None or self.motion_queue
                or self.motion_owner not in ((None,arm) if reserved else (None,))):raise ValueError('Native session is not clean')
        self.startup_history(arm,recovering=recovering)
        if (self.root/'emergency-stop.json').exists() or (self.root/'emergency-stop.json').is_symlink():
            self.startup_policy(arm).fault('emergency_stop')
            raise ValueError('Emergency stop requires owner recovery')
        record=json.loads((Path.home()/'armfarm/updates/installed.json').read_bytes())
        header=Path.home()/'metal-python-ros/metal_sdk/native/can_manager.h'
        FeedbackQualification().check(record['source'],hashlib.sha256(header.read_bytes()).hexdigest())
        from emma_joint_profile import ROOT
        from metal_kinematic_model import select_model
        frame=ROOT/('camera-wood-frame-provisional.json' if arm=='left' else 'right-camera-wood-frame-provisional.json')
        model=select_model(frame)
        assets=(header,frame,ROOT/(arm+'-gravity-offsets.txt'),ROOT/'shared-joint-profile.json',Path(model.sdk_urdf))
        physical={str(index):hashlib.sha256(path.read_bytes()).hexdigest() for index,path in enumerate(assets)}
        hardware_identity=hashlib.sha256(json.dumps(dict(station=expected,arm=arm,assets=physical),sort_keys=True).encode()).hexdigest()
        started=time.monotonic();previous=None
        for _ in range(2):
            replies=read_motor_replies(arm)
            if set(replies)!=MOTOR_IDS:raise ValueError('Seven fresh disabled samples required')
            positions=[]
            for index,data in sorted(replies.items()):
                velocity=(((data[3]<<4)|(data[4]>>4))/4095*2-1)*(10 if index<=4 else 30)
                if data[0]>>4!=0 or not math.isfinite(velocity) or abs(velocity)>=.02:raise ValueError('Fresh stationary disabled feedback required')
                positions.append(int.from_bytes(data[1:3],'big')/65535*12.56-6.28)
            if previous is not None and any(abs(a-b)>.005 for a,b in zip(previous,positions)):raise ValueError('Disabled pose is moving')
            previous=positions
            if _==0:time.sleep(.02)
        return dict(identity_healthy=True,calibration_healthy=True,feedback_fresh=True,stationary=True,
                    motors_disabled=True,no_owners=True,no_reset=True,no_recovery=True,
                    no_emergency_stop=True,clean_history=True,sample_age_seconds=time.monotonic()-started,hardware_identity=hardware_identity)

    def clean_startup(self,ownership,*,arms=ARMS):
        """One startup attempt per arm; no public request can invoke this path."""
        results={}
        if ownership is None:return dict(blocked='ownership_unavailable')
        if self.startup_deferred():return {arm:dict(eligible=False,reason='maintenance_or_preparation_pending') for arm in arms}
        from metal_startup_policy import update_guard
        for arm in arms:
            attempt=None
            phase='worker_enable';response=None
            try:
                policy=self.startup_policy(arm)
                with update_guard(Path.home()),self.locks[arm],ownership.lock(False):
                    if self.startup_deferred():raise ValueError('Maintenance or preparation is pending')
                    if self.workers[arm] is not None and self.workers[arm].poll() is None:
                        results[arm]=dict(eligible=False,reason='controller_already_active');continue
                    preliminary=policy.check({})
                    if preliminary['reason'] not in ('incomplete_evidence','clean'):
                        results[arm]=preliminary;continue
                    if self.recovery_required[arm] or self.active_paths[arm].exists():
                        policy.fault('interrupted');raise ValueError('Interrupted native session')
                    try:self.startup_history(arm)
                    except (OSError,ValueError,TypeError,KeyError,AttributeError):
                        policy.fault('interrupted');raise ValueError('Unresolved historical native session')
                    evidence=self.startup_evidence(arm,ownership)
                    decision=policy.check(evidence)
                    if not decision['eligible']:results[arm]=decision;continue
                    expected=stop_generation(self.root,arm)
                    with self.motion:
                        if self.motion_owner is not None or self.motion_queue:raise ValueError('Another native operation was admitted')
                        self.motion_owner=arm
                    try:
                        evidence=self.startup_evidence(arm,ownership,reserved=True)
                        if self.startup_deferred():raise ValueError('Maintenance began during startup checks')
                        attempt=policy.begin(evidence)
                        response=self._send_worker(dict(operation='enable',arm=arm,
                            expected_stop_generation=expected),startup_token=attempt)
                        if response.get('ok') is not True or response.get('state') not in ('fold','parked'):raise ValueError('Clean startup enable unconfirmed')
                        phase='policy_complete'
                        policy.complete(attempt)
                        results[arm]=dict(eligible=True,enabled=True)
                    finally:self._release_motion(arm)
            except (OSError,ValueError,TypeError,KeyError,AttributeError,RuntimeError,subprocess.SubprocessError) as exc:
                if attempt is not None:
                    reply=response if type(response) is dict else {}
                    failure=reply.get('error');code=failure.get('code') if type(failure) is dict else None
                    codes=('hardware_fault','rejected','recovery_required','controller_exited','collision_state',
                           'stale_stop_generation','paused','fold_required','resume_required','preparation_unavailable',
                           'source_changed','outcome_unknown','invalid_request','disabled')
                    event=dict(event='clean_startup_failed',arm=arm,phase=phase,
                        exception_type=type(exc).__name__[:64],worker_reply=dict(
                            ok=reply.get('ok') if type(reply.get('ok')) is bool else None,
                            state=reply.get('state') if reply.get('state') in ('fold','parked','holding','moving','disabled','fault','enabling','disabling') else None,
                            error_code=code if code in codes else None))
                    try:print(json.dumps(event),file=sys.stderr,flush=True)
                    except OSError:pass  # Diagnostics must not prevent the durable safety latch.
                    finally:self.latch_startup_fault(arm)
                results[arm]=dict(eligible=False,reason='startup_requires_owner_review')
        return results

    def clean_startup_loop(self,ownership):
        """Retry only eligibility/deferred startup, never an uncertain actuation."""
        completed=set()
        if ownership is None:return
        while len(completed)<len(ARMS):
            result=self.clean_startup(ownership,arms=tuple(arm for arm in ARMS if arm not in completed))
            for arm,row in result.items():
                if type(row) is dict and (row.get('enabled') is True or row.get('reason')=='controller_already_active'):
                    completed.add(arm)
            if len(completed)<len(ARMS):time.sleep(1)

    def __init__(self, root, *, adapter_sources=None):
        self.root = Path(root)
        self.startup_directory=Path.home()/'armfarm/profiles/motor-startup'
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.locks = {arm: threading.Lock() for arm in ARMS}
        self.motion = threading.Condition()
        self.motion_queue = deque()
        self.motion_owner = None
        self.gripper_owners = set()
        self.concurrent_grippers = lambda: False
        self.pair_plan = None
        self.pair_executor = None
        self.pending_preparations = {}
        self.workers = {arm: None for arm in ARMS}
        self.worker_paused = {arm: None for arm in ARMS}
        self.owner_prepared_workers = {arm: None for arm in ARMS}
        self.rental_guard = None
        self.states = {arm: 'disabled' for arm in ARMS}
        self.turns = {arm: set() for arm in ARMS}
        self.turn_failed = {arm: False for arm in ARMS}
        self.audio = {arm: MotionAudio() for arm in ARMS}
        self.audio['right'].start_voice = 'right_move'
        self.sources = source_hashes() if adapter_sources is None else adapter_sources
        self.qualified_feedback_required = lambda arm: False
        self.reads = NativeReads()
        self.stop_paths = {arm: self.root / f'stop-{arm}' for arm in ARMS}
        self.receipts = self.root / 'requests'
        self.receipts.mkdir(exist_ok=True, mode=0o700)
        self.active_paths = {arm: self.root / f'active-session-{arm}.json' for arm in ARMS}
        self.interrupted_paths = {arm: self.root / f'interrupted-session-{arm}.json' for arm in ARMS}
        self.boot_id = read_boot_id()
        self.recovery_warnings = {arm: None for arm in ARMS}
        self.current_care = {arm: None for arm in ARMS}
        self.recovery_required = {arm: self._recover_interrupted_session(arm) for arm in ARMS}
        for arm in ARMS:
            if self.recovery_required[arm]:
                self.states[arm] = 'recovery_required'

    def _recover_interrupted_session(self, arm):
        path = self.active_paths[arm]
        legacy = self.root / 'active-session.json'
        if legacy.exists():
            try:
                if json.loads(legacy.read_text()).get('arm') == arm:
                    path = legacy
            except (OSError, ValueError, AttributeError):
                return True
        try:
            active = json.loads(path.read_text())
        except FileNotFoundError:
            pass
        except (OSError, ValueError):
            return True
        else:
            try:
                if active['arm'] != arm:
                    return True
                previous_boot = str(UUID(active['boot_id']))
            except (KeyError, TypeError, ValueError, AttributeError):
                return True
            if self.boot_id is None or previous_boot == self.boot_id:
                return True
            self.save_receipt(self.interrupted_paths[arm], {
                'session': active,
                'recovered_on_boot': self.boot_id,
            })
            path.unlink()
            print(f'Warning: archived interrupted {arm} motor session from previous boot {previous_boot}',
                  file=sys.stderr, flush=True)

        try:
            archived = json.loads(self.interrupted_paths[arm].read_text())
            if (self.boot_id is not None and archived['recovered_on_boot'] == self.boot_id
                    and archived.get('enable_verified_on_boot') != self.boot_id):
                self.recovery_warnings[arm] = ('Previous boot interrupted a motor session. '
                                               'Enable requires fresh disabled feedback in the folded position.')
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return False

    def _owner_park_predecessor(self, arm, worker, generation, anchor):
        """Broker-local live proof; never accepted from a rental request."""
        if (worker is None or self.workers[arm] is not worker or worker.poll() is not None
                or self.recovery_required[arm] or self.current_care[arm]
                or self.states[arm] != 'fold' or self.worker_paused[arm] != (worker,False)
                or self.stop_paths[arm].exists() or self.stop_paths[arm].with_suffix('.ack').exists()
                or stop_generation(self.root,arm) != generation
                or len(anchor) != 6 or any(not _finite(q) for q in anchor)):
            return False
        sample = self._observe_snapshot(arm,required=True)
        joints = sample.get('joints_rad',[]); motors = sample.get('motors',[])
        return (sample.get('fresh') is True and len(joints)==6 and all(_finite(q) for q in joints)
            and len(motors)==7 and all(motor.get('status')==1 and _finite(motor.get('velocity_rad_s'))
                and abs(motor['velocity_rad_s'])<.02 for motor in motors)
            and max(abs(a-b) for a,b in zip(joints,anchor)) <= 2*(2*6.28/65535)
            and self.workers[arm] is worker and worker.poll() is None
            and stop_generation(self.root,arm)==generation and self.worker_paused[arm]==(worker,False)
            and not self.stop_paths[arm].exists() and not self.stop_paths[arm].with_suffix('.ack').exists())

    def _preparation_available(self, arm):
        """Bounded cached-feedback/owner-metadata attestation; never a worker call."""
        worker = self.workers[arm]
        if self.rental_guard is None: return False, 'no_delegation'
        if worker is None or worker.poll() is not None: return False, 'no_worker'
        if self.recovery_required[arm] or self.current_care[arm] or self.states[arm] not in ('fold','holding'):
            return False, 'controller_not_ready'
        with self.motion:
            if self.motion_owner is not None or self.motion_queue: return False, 'busy'
        paused = self.worker_paused[arm]
        if paused is None or paused[0] is not worker: return False, 'worker_state_unknown'
        try:
            config = self.rental_guard.config()
            if config is None or arm not in config['leases']: return False, 'no_delegation'
            lease = self.rental_guard._lease(config['station_id'],arm,config['leases'][arm])
            if lease is not None and lease['status'] != 'ended': return False, 'side_reserved'
            predecessor = None if lease is None else {key:lease[key] for key in ('session_id','generation','expires_at')}
            with self.rental_guard.mutex, command_admission(self.root):
                generation = stop_generation(self.root,arm)
                prepared = self.owner_prepared_workers[arm]
                owner_park = (None if prepared is None or prepared[0] is not worker else
                    lambda: self.owner_prepared_workers[arm] is prepared
                        and self._owner_park_predecessor(arm,worker,generation,prepared[1]))
                self.rental_guard.prepare_predecessor(arm,predecessor,generation,owner_park=owner_park)
                if predecessor is None:
                    if paused[1] or self.stop_paths[arm].exists() or self.stop_paths[arm].with_suffix('.ack').exists():
                        return False, 'unknown_pause'
                elif not paused[1] or not self.stop_paths[arm].exists() or not self.stop_paths[arm].with_suffix('.ack').exists():
                    prepared = self.owner_prepared_workers[arm]
                    if (paused[1] or self.stop_paths[arm].exists() or self.stop_paths[arm].with_suffix('.ack').exists()
                            or prepared is None or prepared[0] is not worker):
                        return False, 'predecessor_hold_unconfirmed'
            sample = self._observe_snapshot(arm,required=True)
            motors = sample.get('motors',[])
            if (sample.get('fresh') is not True or len(motors)!=7
                    or any(motor.get('status')!=1 or not _finite(motor.get('velocity_rad_s'))
                           or abs(motor['velocity_rad_s'])>=.02 for motor in motors)):
                return False, 'feedback_unavailable'
            if self.workers[arm] is not worker or worker.poll() is not None: return False, 'worker_changed'
            if predecessor is not None and not paused[1]:
                prepared = self.owner_prepared_workers[arm]
                if (prepared is None or prepared[0] is not worker or
                        max(abs(a-b) for a,b in zip(sample['joints_rad'],prepared[1])) > 2*(2*6.28/65535)):
                    return False, 'owner_park_changed'
            return True, None
        except (OSError,ValueError,KeyError,TypeError):
            return False, 'predecessor_unconfirmed'

    def _prepare_rental(self, request, admission):
        arm = request['arm']; base = dict(arm=arm,operation=RENTAL_PREPARE)
        if admission is None: return dict(base,**error('ownership_unavailable','Private rental context required',False))
        if not self.locks[arm].acquire(blocking=False): return dict(base,**error('busy','Worker is busy'))
        reserved = False
        stage = 'worker_precheck'; worker = None; proof_pid = None
        def diagnostic(kind,worker_error_code=None):
            # Owner stderr only: no payload, lease, credentials or exception text.
            record = dict(event='rental_prepare_unconfirmed',stage=stage,exception_type=kind,
                          request_id=request['request_id'],proof_pid=proof_pid if type(proof_pid) is int else None,
                          launcher_pid=getattr(worker,'pid',None))
            if isinstance(worker_error_code,str) and re.fullmatch('[a-z_]{1,64}',worker_error_code):
                record['worker_error_code'] = worker_error_code
            try: print(json.dumps(record),file=sys.stderr,flush=True)
            except OSError: pass
        try:
            worker = self.workers[arm]
            if (worker is None or worker.poll() is not None or self.recovery_required[arm]
                    or self.current_care[arm] or self.states[arm] not in ('holding','fold')):
                raise ValueError('Current enabled worker is not ready')
            with self.motion:
                if self.motion_owner is not None or self.motion_queue:
                    raise ValueError('A command is active or queued')
                self.motion_owner = arm; reserved = True
            stage = 'source_identity'
            from metal_session_recording import installed_source_revision
            from metal_rental import read_json
            revision = installed_source_revision()
            if not isinstance(revision,str) or not re.fullmatch('[0-9a-f]{40}',revision):
                raise ValueError('Pinned installed source unavailable')
            context = request['_rental']; generation = request['expected_stop_generation']
            stage = 'authority_precheck'
            with admission.guard.mutex, command_admission(self.root):
                prepared = self.owner_prepared_workers[arm]
                # Capture only the exact broker-certified owner anchor. The
                # metadata-only handoff retains it for same-successor retries.
                anchor = None if prepared is None or prepared[0] is not worker else tuple(prepared[1])
                owner_park = (None if anchor is None else
                    lambda: self.owner_prepared_workers[arm] is prepared
                        and self._owner_park_predecessor(arm,worker,generation,anchor))
                config,lease = admission.guard.prepare(arm,context,request['expires_at'],request['predecessor'],generation,
                    owner_park=owner_park)
                if stop_generation(self.root,arm)!=generation or source_hashes()!=self.sources:
                    raise ValueError('Stop or source changed before preparation')
            preparation = dict(context,expires_at=lease['expires_at'],source_revision=revision,
                predecessor=request['predecessor'],lease_path=config['leases'][arm],station_id=config['station_id'])
            stage = 'worker_request'
            response = self._send_worker(dict(arm=arm,operation=RENTAL_PREPARE,request_id=request['request_id'],
                expected_stop_generation=generation,preparation=preparation))
            if response.get('ok') is not True:
                worker_error = response.get('error')
                diagnostic('WorkerUnconfirmed',worker_error.get('code') if isinstance(worker_error,dict) else None)
                return dict(base,**response)
            proof = response.get('result')
            proof_pid = proof.get('worker_pid') if isinstance(proof,dict) else None
            stage = 'authority_postcheck'
            with admission.guard.mutex, command_admission(self.root):
                admission.guard.prepare(arm,context,request['expires_at'],request['predecessor'],generation,owner_park=owner_park)
                persisted = read_json(proof_path(self.root,arm))
                stage = 'proof_identity'
                # The retained shell is the process-group leader; proof comes
                # from its Python child, as in qualified observation binding.
                if (persisted!=proof or self.workers[arm] is not worker or worker.poll() is not None
                        or type(proof_pid) is not int or proof_pid<=0
                        or os.getpgid(proof_pid)!=worker.pid
                        or proof.get('worker_starttime')!=_process_starttime(proof_pid)
                        or stop_generation(self.root,arm)!=generation or self.stop_paths[arm].exists()
                        or source_hashes()!=self.sources or self.worker_paused[arm]!=(worker,False)
                        or not 0<=time.monotonic()-proof['prepared_monotonic_s']<=MAX_AGE_S
                        or not 0<=time.monotonic()-proof['sample_monotonic_time_second']<=SAMPLE_MAX_AGE_S
                        or not 0<=time.time()-proof['sample_unix_time_second']<=SAMPLE_MAX_AGE_S):
                    raise ValueError('Prepared proof or controller changed')
            return dict(base,ok=True,result=proof)
        except (OSError,ValueError,KeyError,TypeError) as exc:
            diagnostic(type(exc).__name__)
            return dict(base,**error('preparation_unavailable','Private rental preparation is unconfirmed',False))
        finally:
            if reserved:self._release_motion(arm)
            self.locks[arm].release()

    def _observe_snapshot(self, arm, *, required=False):
        """Bind new qualified telemetry to this live registered native worker."""
        worker = self.workers[arm]
        unavailable = dict(arm=arm, state='unknown', source='native_motor_feedback', fresh=False,
                           age_seconds=None, motors=[], gripper=None,
                           warnings=['Current qualified native worker feedback is unavailable'])
        if worker is None:
            return unavailable if required else latest_snapshot(arm)
        try:
            if worker.poll() is not None or self.boot_id is None:
                return unavailable
            marker = json.loads(self.active_paths[arm].read_text())
            if (marker.get('arm') != arm or type(marker.get('worker_pid')) is not int
                    or marker['worker_pid'] != worker.pid or marker.get('boot_id') != self.boot_id
                    or source_hashes() != self.sources):
                return unavailable
            # Pure source-file hashing only; importing the recorder never opens
            # a CAN receiver or starts an SDK/recorder instance.
            from metal_session_recording import feedback_source_hashes, installed_source_revision
            revision = installed_source_revision()
            if revision is None:
                return unavailable if required else latest_snapshot(arm)
            expected = dict(worker_pid=worker.pid, os_boot_id=self.boot_id,
                            adapter_source_sha256=self.sources,
                            feedback_source_sha256=feedback_source_hashes(), source_revision=revision)
            result = latest_snapshot(arm, expected=expected)
            if (self.workers[arm] is not worker or worker.poll() is not None
                    or json.loads(self.active_paths[arm].read_text()) != marker
                    or source_hashes() != self.sources or feedback_source_hashes() != expected['feedback_source_sha256']):
                return unavailable
            # Account for filesystem/SQLite validation time without changing
            # the timestamp originating from the kernel's oldest motor reply.
            if result.get('fresh') is True:
                age = time.time() - result['sample_unix_time_second']
                if not _finite(age) or not 0 <= age <= .5: return unavailable
                result['age_seconds'] = age
                for motor in result['motors']:
                    age = time.time() - motor['received_unix_time_second']
                    if not _finite(age) or not 0 <= age <= .5: return unavailable
                    motor['age_seconds'] = age
            # Ordinary owner/development sessions retain their historical SDK
            # observation path. A configured delegated side can never select it.
            return latest_snapshot(arm) if not required and result.get('fresh') is not True else result
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return unavailable if required else latest_snapshot(arm)

    def _recorded_read(self, request, admission):
        """Lease-bound cached reads bypass motion queues and never start workers."""
        arm = request['arm']
        from metal_session_recording import feedback_source_hashes, installed_source_revision
        revision = installed_source_revision()
        if revision is None: raise ValueError('Installed native provenance is unavailable')
        feedback_sources = feedback_source_hashes()
        worker = self.workers[arm]
        expected = dict(worker_pid=worker.pid if worker is not None else None, os_boot_id=self.boot_id,
                        source_revision=revision, adapter_source_sha256=self.sources,
                        feedback_source_sha256=feedback_sources)

        def load():
            try:
                if (worker is None or self.workers[arm] is not worker or worker.poll() is not None
                        or source_hashes() != self.sources or feedback_source_hashes() != feedback_sources
                        or installed_source_revision() != revision):
                    return None
                marker = json.loads(self.active_paths[arm].read_text())
                if marker != dict(arm=arm, worker_pid=worker.pid, boot_id=self.boot_id): return None
                return current_recording(arm, expected)
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                return None

        def qualify(recording):
            return _qualified_snapshot(arm, recording['row'], recording['stack'], recording['path'],
                                       expected, time.time(), time.monotonic())

        from metal_projection import projector
        return self.reads.handle(request, admission.context, expected=expected,
            projector=projector(request['arm']) if request['operation']=='project_pixel' else None,
                                 load=load, guard=admission.check, qualify=qualify)

    def handle(self, request, *, rental_admission=None):
        """Expose pose status separately from action names and motor enablement."""
        if isinstance(request, dict) and '_rental' in request:
            if (not isinstance(rental_admission, RentalAdmission) or request['_rental'] != rental_admission.context
                    or request.get('arm') != rental_admission.arm or request.get('operation') != rental_admission.operation):
                return dict(arm=request.get('arm'), operation=request.get('operation'),
                            **error('ownership_unavailable', 'Rental context was not authenticated', False))
            if not isinstance(request.get('request_id'), str) or not 1 <= len(request['request_id']) <= 128:
                return dict(arm=request.get('arm'), operation=request.get('operation'),
                            **error('invalid_request', 'Delegated requests require a bounded request_id', False))
            try: rental_admission.check()
            except RentalDenied as exc:
                return correlated(request, error('rental_unavailable', str(exc), False))
        try:
            response = (self._handle(request, rental_admission=rental_admission) if rental_admission is not None
                        else self._handle(request))
        except (ValueError, OSError):
            if rental_admission is None:
                raise
            try: rental_admission.uncertain()
            except (ValueError, OSError): pass
            response = error('outcome_unknown', 'Authenticated controller response is unconfirmed', False)
        if rental_admission is not None:
            response = correlated(request, response)
        if 'state' in response:
            response['state'] = 'parked' if response['state'] == 'fold' else response['state']
            response['parked'] = response['state'] == 'parked'
        result = response.get('result')
        if isinstance(result, dict) and result.get('state') == 'fold':
            result['state'] = 'parked'
        if isinstance(result, dict) and 'session_state' in result:
            result['session_state'] = ('parked' if result['session_state'] == 'fold'
                                       else result['session_state'])
            result['parked'] = result['session_state'] == 'parked'
        if (response.get('operation') in ('stop', 'stop_pair') and isinstance(result, dict)
                and 'inspected_monotonic_s' in result):
            if request.get('operation') == 'stop' and '_rental' not in request and self.rental_guard is not None:
                # New receipts bind the exact owner worker/profile/source. Old
                # receipts remain evidence, but cannot authorize a later repair.
                try:
                    with self.rental_guard.mutex, command_admission(self.root):
                        worker = self.workers[request['arm']]
                        if (worker is not None and worker.poll() is None and result.get('hold_confirmed') is True
                                and self.worker_paused[request['arm']] == (worker, True)
                                and stop_generation(self.root,request['arm']) == result['stop_generation']
                                and source_hashes() == self.sources):
                            result['owner_hold_provenance'] = self._hold_provenance(request['arm'],worker)
                except (OSError,ValueError,KeyError,TypeError):
                    pass  # Missing extra proof never invalidates the original Stop.
            evidence_id = 'stop-' + uuid4().hex
            result['evidence_id'] = evidence_id
            try:
                self.save_receipt(self.receipts / (evidence_id + '.json'), response)
            except OSError as exc:
                # The stop already took place. Preserve its measured result for the caller.
                result.pop('evidence_id')
                response.setdefault('warnings', []).append(f'Stop receipt could not be archived: {exc}')
        return response

    def _handle(self, request, *, rental_admission=None):
        try:
            validate_request(request)
        except ValueError as exc:
            return error('invalid_request', str(exc))
        arm, operation = request['arm'], request['operation']
        base = dict(arm=arm, operation=operation)
        if operation == RENTAL_PREPARE:
            return self._prepare_rental(request,rental_admission)
        if operation in PAIR_STAGE_OPERATIONS:
            return dict(**base, **error('ownership_unavailable', 'Pair profile required'))
        if operation == 'capabilities':
            available,reason = self._preparation_available(arm)
            startup=self.startup_status(arm)
            return dict(ok=True, **base, result=dict(operations=list(OPERATIONS),rental_prepare_protocol=1,rental_renewal_protocol=1,
                        rental_prepare_available=available,rental_prepare_blocked=reason,
                        modes=['independent'], cooperative='placeholder',
                        scheduling='independent enabled sessions; one motion operation at a time',
                        orientations=['downward', 'tilted', 'maintain'], maintain_orientation_protocol=1,
                        tilted_orientation_protocol=1,**public_workspace_geometry(arm),
                        short_translation_protocol=1,motion_envelopes=['short_translation'],
                        position_frame='wood', position_units='mm',
                        gripper_units='normalized_opening', explicit_operator_enable=True,
                        protocol_version=1, adapter_source_sha256=self.sources,
                        strict_feedback_protocol=1,
                        read_api_protocol=1,pixel_projection_protocol=1,telemetry_views=['simple', 'full'], cameras=camera_capabilities(arm),
                        state_definitions={
                            'session_state': 'Session lifecycle; parked replaces the legacy fold state.',
                            'parked': 'Boolean: session confirms the folded parking pose. False means no current parked confirmation. This is not a motor-enable flag or a fresh geometric measurement.',
                            'actions': 'park folds into the parking pose; unpack follows the commissioned departure corridor from a confirmed parked start; a guarded move also unfolds as needed. Enabling at the supported pose also confirms parked. Parking retains motor torque.'},
                        recovery_required=self.recovery_required[arm] or startup['reset_required'],
                        clean_startup_policy=startup,
                        warnings=[self.recovery_warnings[arm]] if self.recovery_warnings[arm] else [],
                        session_state=self.states[arm] if self.workers[arm] or self.recovery_required[arm] else 'inactive'))
        if operation in READ_OPERATIONS:
            if rental_admission is None:
                return dict(**base, **error('ownership_unavailable', 'Recorded reads require an active canonical rental lease', False))
            try:
                return dict(ok=True, **base, result=self._recorded_read(request, rental_admission))
            except (ValueError, OSError, TypeError, KeyError, sqlite3.Error):
                return dict(**base, **error('read_unavailable', 'Recorded read is unavailable for this current lease', False))
        if operation == 'observe':
            try: required = rental_admission is not None or self.qualified_feedback_required(arm)
            except (OSError, ValueError, TypeError): required = True
            result = self._observe_snapshot(arm, required=required)
            worker = self.workers[arm]
            exited = worker is not None and worker.poll() is not None
            startup=self.startup_status(arm)
            result['session_state'] = ('fault' if exited or startup['reset_required'] else self.states[arm]
                                       if worker or self.recovery_required[arm] else 'inactive')
            result['broker_reset'] = {'version': 1, 'needed': exited or self.recovery_required[arm] or startup['reset_required']}
            result['super_reset'] = {'version': 1}
            result['clean_startup_policy']=startup
            result['stop_generation'] = stop_generation(self.root, arm)
            paused = self.worker_paused[arm]
            result['resume_required'] = bool(worker is not None and not exited and
                (self.stop_paths[arm].exists() or paused is not None and paused[0] is worker and paused[1]))
            with self.motion:
                result['motion_owner'] = self.motion_owner
                result['queue_position'] = next((i + 1 for i, (queued_arm, _) in
                                                 enumerate(self.motion_queue) if queued_arm == arm), None)
            if self.recovery_warnings[arm]:
                result['warnings'].append(self.recovery_warnings[arm])
            if self.current_care[arm]:
                result['warnings'].append(self.current_care[arm])
            return dict(ok=True, **base, result=result)
        if operation in ('stop', 'stop_pair'):
            with self.motion:
                sides = ARMS if operation == 'stop_pair' or self.motion_owner == 'grippers' else (arm,)
            received = time.monotonic()
            expected = request.get('expected_stop_generations')
            if rental_admission is not None:
                try:
                    member = rental_admission.stop(lambda: stop_generation(self.root, arm),
                        lambda generation: self._stop_members((arm,), {arm: generation})[arm])
                except RentalDenied as exc:
                    return dict(**base, **error('rental_unavailable', str(exc), False))
                members = {arm: member}
            else:
                members = (self._stop_members(sides, expected) if expected is not None
                           else self._stop_members(sides))
            timing = dict(os_boot_id=self.boot_id, requested_monotonic_s=received,
                          inspected_monotonic_s=time.monotonic())
            if operation == 'stop_pair':
                confirmed = all(member['confirmed'] for member in members.values())
                return dict(ok=True, **base, result=dict(confirmed=confirmed, members=members, **timing))
            member = {**members[arm], **timing}
            if member.get('no_active_session') and not member['queued_cancelled']:
                return dict(**base, **error('inactive', 'This arm has no active session'),
                            stop_generation=member['stop_generation'])
            return dict(ok=True, **base, state=member['state'], result=member)
        if operation in ('reset_broker', 'super_reset'):
            if not self.locks[arm].acquire(blocking=False):
                return dict(**base, **error('busy', 'Wait for the active controller command to finish'))
            try:
                return dict(base, **(self._execute(request, rental_admission=rental_admission)
                            if rental_admission is not None else self._execute(request)))
            finally:
                self.locks[arm].release()
        with self.locks[arm]:
            return dict(base, **(self._execute(request, rental_admission=rental_admission)
                        if rental_admission is not None else self._execute(request)))

    def _pair_parked_samples(self):
        samples = {}
        for side in ARMS:
            response = self._send(dict(arm=side, operation='_pair_start_sample'))
            if response.get('ok') is not True:
                raise ValueError(f"{side}: {response.get('error')}")
            samples[side] = response['result']
        return samples

    def _pair_preview(self, targets, payloads=None):
        adapter = Path(__file__).resolve().parent
        launch = ('source /opt/ros/humble/setup.bash && '
                  'source "$HOME/metal-python-ros/metal_ros2/install/setup.bash" && '
                  'export PYTHONPATH="$2:$HOME:$PYTHONPATH" && exec python3 "$1" "$2"')
        payload = dict(targets=targets)
        if payloads is not None:
            payload["payloads"] = payloads
        if all(self.workers.values()):
            payload['parked_samples'] = self._pair_parked_samples()
        process = subprocess.run(['bash', '-c', launch, 'plan-pair',
                                  str(adapter / 'metal_pair_query.py'), str(adapter.parent)],
                                 input=json.dumps(payload, allow_nan=False),
                                 stdout=subprocess.PIPE, text=True)
        lines = process.stdout.strip().splitlines()
        if not lines:
            raise ValueError('Planner returned no result')
        result = json.loads(lines[-1])
        if process.returncode or result.get('executed') is not False:
            raise ValueError(result.get('error', 'Pair preview failed'))
        if result.get('planned') and 'parked_samples' in payload:
            for side, current in self._pair_parked_samples().items():
                prior = payload['parked_samples'][side]
                if (current.get('start_state') != prior.get('start_state')
                        or current.get('gripper_stroke_bounds_mm') != prior.get('gripper_stroke_bounds_mm')
                        or current['fixed_stroke_mm'] != prior['fixed_stroke_mm']) or any(
                        abs(a-b) > math.radians(.5) for a,b in zip(current['start_rad'], prior['start_rad'])):
                    raise ValueError(f'{side} measured start changed during pair planning')
        return result

    def handle_pair_stage(self, request, profile_generation):
        """Dispatch an admitted pair-profile request to the configured backend."""
        operation = request['operation']
        if operation == 'gripper_pair':
            return self.gripper_pair(request, profile_generation)
        if operation == 'plan_pair':
            return self.plan_pair(request, profile_generation)
        if operation == 'stage_pair':
            return self.stage_pair(request, profile_generation)
        if operation != 'execute_pair':
            raise ValueError('Unknown pair stage operation')
        base = dict(arm=request['arm'], operation=operation)
        if (set(request) != {'arm', 'operation', 'stage_id', 'request_id'} or
                any(not isinstance(v, str) or not v.strip() or len(v) > 128
                    for v in (request.get('stage_id'), request.get('request_id')))):
            return dict(**base, **error('invalid_request', 'Supply only the staged ID and stable request ID'))
        if self.pair_executor is None:
            return dict(**base, **error('pair_execution_unavailable',
                        'Paired execution has not been commissioned on this station', False))
        return self.execute_pair(request, profile_generation, self.pair_executor)

    def gripper_pair(self, request, profile_generation):
        from metal_gripper_pair import GripperPath
        base=dict(arm=request['arm'],operation='gripper_pair')
        openings=request.get('openings')
        generations=request.get('expected_stop_generations')
        token=request.get('request_id')
        if (set(request) != {'arm','operation','openings','expected_stop_generations','request_id'}
                or not isinstance(token,str) or not 1<=len(token)<=128
                or not isinstance(openings,dict) or set(openings)!=set(ARMS)
                or any(type(v) not in (float,int) or not math.isfinite(v) or not 0<=v<=1 for v in openings.values())
                or not isinstance(generations,dict) or set(generations)!=set(ARMS)
                or any(type(v) is not int or v<0 for v in generations.values())):
            return dict(**base,**error('invalid_request','Supply both openings, stop generations and stable request ID'))
        if not self.concurrent_grippers() or self.pair_executor is None:
            return dict(**base,**error('pair_execution_unavailable','Prepared gripper start is unavailable'))
        record=self.receipts/('gripper-pair-'+hashlib.sha256(token.encode()).hexdigest()+'.json')
        identity=dict(request=request,profile_generation=profile_generation)
        with command_admission(self.root):
            if record.exists():
                saved=json.loads(record.read_text())
                if saved.get('identity')!=identity or saved.get('boot_id')!=self.boot_id:
                    return dict(**base,**error('request_conflict','Request belongs to different inputs or boot'))
                return saved.get('response') or dict(**base,**error('outcome_unknown','Interrupted pair request; do not replay',False))
            with self.motion:
                if self.motion_owner is not None or self.motion_queue:
                    return dict(**base,**error('busy','Another station operation is active or queued'))
                if any(stop_generation(self.root,s)!=generations[s] for s in ARMS):
                    return dict(**base,**error('stale_stop_generation','Stop superseded gripper pair'))
                if any(self.workers[s] is None or self.states[s] not in ('fold','parked','holding')
                       or self.recovery_required[s] or self.current_care[s] for s in ARMS):
                    return dict(**base,**error('session_inactive','Both healthy stationary sessions are required'))
                self.save_receipt(record,dict(identity=identity,boot_id=self.boot_id))
                self.motion_owner='pair'
                self.pair_plan=None
        plan={'stop_generations':dict(generations),'gripper_pair':dict(openings),
              'worker_receipts':{},'stage':{'stage_id':uuid4().hex}}
        telemetry={}
        def cancelled():
            return any(stop_generation(self.root,s)!=generations[s] for s in ARMS)
        try:
            samples={}
            for side in ARMS:
                answer=self._send(dict(operation='_gripper_pair_start_sample',arm=side))
                if answer.get('ok') is not True:raise ValueError(str(answer.get('error')))
                samples[side]=answer['result']
            digest=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).hexdigest()
            plan['stage'].update(preview_sha256=digest,members=samples)
            paths={s:GripperPath(v['start_rad']) for s,v in samples.items()}
            def note(side,packet):
                telemetry.setdefault(side,{}).update({k:packet[k] for k in ('ready_monotonic_s','first_write_monotonic_s','no_op') if packet.get(k) is not None})
            with self.paired_worker_channels(plan,None) as channels:
                timing=coordinate(channels,plan['stage']['stage_id'],digest,paths,
                    lambda:self._stop_members(ARMS,generations),ready_timeout=35,watchdog=.5,
                    run_timeout=200,endpoint_tolerance_rad=math.radians(.5),on_sample=lambda *_:None,
                    cancelled=cancelled,on_status=note)
            if cancelled() or not all(completed_gripper(plan['worker_receipts'].get(s,{})) for s in ARMS):
                raise RuntimeError('Gripper closeout incomplete or superseded')
            result=dict(operation='gripper-pair',request_id=token,ok=True,members=plan['worker_receipts'],
                        timing=timing,worker_timing=telemetry,stop=None)
        except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as exc:
            stopped=self._stop_members(ARMS,generations)
            result=dict(operation='gripper-pair',request_id=token,ok=False,members=plan['worker_receipts'],
                        worker_timing=telemetry,error=str(exc),stop=dict(members=stopped,
                        confirmed=all(v['confirmed'] for v in stopped.values())))
        finally:
            self._release_motion('pair')
        result['members']={side:dict(ok=completed_gripper(reply),receipt=reply)
                           for side,reply in result['members'].items()}
        for side in ARMS:
            result['members'].setdefault(side,dict(ok=False,execution_outcome='No completed worker receipt; inspect both arms'))
        result.update(os_boot_id=self.boot_id,stop_generations=generations,
                      scope='Prepared first SDK submissions; independent progress. Verify physical overlap and acquisition from fresh evidence.')
        response=dict(**base,ok=True,result=result)
        self.save_receipt(record,dict(identity=identity,boot_id=self.boot_id,response=response))
        return response

    def plan_pair(self, request, profile_generation):
        base = dict(arm=request['arm'], operation='plan_pair')
        targets = request.get('targets')
        payloads = request.get('payloads')
        if payloads is not None:
            from metal_pair_payload import validate_payload
            try:
                if not isinstance(payloads, dict) or set(payloads) != set(ARMS):
                    raise ValueError('Supply registered payload bounds for both arms')
                payloads = {s: validate_payload(v) for s,v in payloads.items()}
            except ValueError as exc:
                return dict(**base, **error('invalid_payload', str(exc)))
        if not isinstance(targets, dict) or set(targets) != set(ARMS):
            return dict(**base, **error('invalid_request', 'Provide both Cartesian targets'))
        with command_admission(self.root):
            with self.motion:
                if self.motion_owner is not None or self.motion_queue:
                    return dict(**base, **error('busy', 'Another motion operation is active or queued'))
                stationary = all(self.workers[s] is not None and self.states[s] in ('fold', 'parked', 'holding') for s in ARMS)
                if any(self.recovery_required.values()) or (any(self.workers.values()) and not stationary):
                    return dict(**base, **error('session_active', 'Both sessions must be closed or both enabled and stationary'))
                generations = {side: stop_generation(self.root, side) for side in ARMS}
                self.motion_owner = 'pair'
                self.pair_plan = None
        try:
            result = self._pair_preview(targets, payloads) if payloads is not None else self._pair_preview(targets)
            with command_admission(self.root):
                if any(stop_generation(self.root, side) != generations[side] for side in ARMS):
                    return dict(**base, **error('stale_stop_generation', 'Stop superseded pair planning'))
                if result.get('planned') is True:
                    self.pair_plan = dict(preview=result, profile_generation=profile_generation,
                                          stop_generations=generations, created_monotonic_s=time.monotonic())
                summary = {k: v for k, v in result.items() if k != 'candidates'}
                return dict(**base, ok=True, result=dict(summary, profile_generation=profile_generation,
                                                         stop_generations=generations))
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            return dict(**base, **error('preview_failed', str(exc)))
        finally:
            self._release_motion('pair')

    def stage_pair(self, request, profile_generation):
        base = dict(arm=request['arm'], operation='stage_pair')
        with command_admission(self.root):
            with self.motion:
                plan = self.pair_plan
                if (not plan or request.get('preview_sha256') != plan['preview']['preview_sha256']
                        or plan['profile_generation'] != profile_generation or any(
                            stop_generation(self.root, s) != plan['stop_generations'][s] for s in ARMS)):
                    return dict(**base, **error('stale_plan', 'Obtain a current pair preview'))
                if self.motion_owner is not None or self.motion_queue:
                    return dict(**base, **error('busy', 'Another motion operation is active or queued'))
                if any(self.workers[s] is None or self.states[s] not in ('fold', 'parked', 'holding')
                       or self.recovery_required[s] for s in ARMS):
                    return dict(**base, **error('session_inactive', 'Both commissioned stationary sessions are required'))
                self.motion_owner = 'pair'
                plan.pop('stage', None)
        try:
            stage_id = uuid4().hex
            members = prepare_both(plan, stage_id, self._send)
            with command_admission(self.root):
                if any(stop_generation(self.root, s) != plan['stop_generations'][s] for s in ARMS):
                    raise ValueError('Stop superseded worker preparation')
                stage = dict(stage_id=stage_id, members=members, preview_sha256=request['preview_sha256'],
                             executed=False, ready=True)
                plan['stage'] = stage
                return dict(**base, ok=True, result=stage)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            return dict(**base, **error('preparation_failed', str(exc)))
        finally:
            self._release_motion('pair')

    @contextlib.contextmanager
    def paired_worker_channels(self, plan, speed):
        """Attach the coordinator to the two workers that acknowledged this stage."""
        stage = plan['stage']
        if self.motion_owner != 'pair':
            raise ValueError('Pair execution requires the station motion turn')
        with contextlib.ExitStack() as locks:
            for side in ARMS:
                if not self.locks[side].acquire(blocking=False):
                    raise ValueError(f'{side} worker is busy')
                locks.callback(self.locks[side].release)
            attached = {}
            try:
                with contextlib.ExitStack() as sockets:
                    channels = {}
                    for side in ARMS:
                        worker = self.workers[side]
                        pid = stage['members'][side]['worker_pid']
                        if (not worker or worker.poll() is not None or self.recovery_required[side]
                                or side in self.pending_preparations or os.getpgid(pid) != worker.pid):
                            raise ValueError(f'{side} prepared worker is unavailable')
                        listener, name = sockets.enter_context(listen_for_worker())
                        request = dict(operation='_run_pair_member', arm=side, stage_id=stage['stage_id'],
                                       preview_sha256=stage['preview_sha256'], speed_deg_s=speed,
                                       pair_channel=name, broker_pid=os.getpid())
                        if 'gripper_pair' in plan:
                            request.pop('speed_deg_s')
                            request.update(operation='_run_gripper_pair_member',
                                           opening=plan['gripper_pair'][side],
                                           stop_generations=plan['stop_generations'])
                        attached[side] = worker
                        worker.stdin.write(json.dumps(request) + '\n')
                        worker.stdin.flush()
                        channels[side] = sockets.enter_context(accept_worker(listener, pid, timeout=2))
                    yield channels
            finally:
                # Closing the sockets revokes an interrupted attachment. Drain every
                # pipe before permitting reuse, including a half-attached pair.
                failures = []
                for side, worker in attached.items():
                    if not select.select([worker.stdout], [], [], 2)[0]:
                        self.pending_preparations[side] = worker
                        failures.append(side)
                        continue
                    try:
                        reply = json.loads(worker.stdout.readline())
                        self.states[side] = reply['state']
                        if 'worker_receipts' in plan:
                            plan['worker_receipts'][side] = reply
                        if reply.get('ok') is not True:
                            failures.append(side)
                    except (OSError, ValueError, KeyError, TypeError):
                        self.states[side] = 'fault'
                        failures.append(side)
                if failures and sys.exc_info()[0] is None:
                    raise RuntimeError('Pair command did not finish on ' + ', '.join(failures))

    def drive_prepared_pair(self, plan, speed, cancelled, on_sample):
        """Run both staged command pipes and return their measured closeouts."""
        preview, stage = plan['preview'], plan['stage']
        paths = {side: CheckedPath([member['start_rad'], *preview['candidates'][side]['route']],
                                   member['joint_margin_rad'], member['fixed_stroke_mm'],
                                   member.get('gripper_stroke_bounds_mm'))
                 for side, member in preview['inputs'].items()}
        if type(speed) not in (int, float) or not .5 <= speed <= 1.5 or cancelled():
            raise ValueError('Invalid speed or superseded pair stage')
        endpoints = {}
        def record(side, packet):
            on_sample(side, packet)
            if packet['event'] == 'finished':
                endpoints[side] = dict(joint_rad=packet['q'], velocity_rad_s=packet['velocity'],
                                       stroke_mm=packet['stroke_mm'], monotonic_s=packet['monotonic_s'])

        with self.paired_worker_channels(plan, speed) as channels:
            receipt = coordinate(channels, stage['stage_id'], preview['preview_sha256'], paths,
                                 lambda: self._stop_members(ARMS, plan["stop_generations"]), ready_timeout=15, watchdog=.5,
                                 run_timeout=180 * 3.5 / speed, endpoint_tolerance_rad=math.radians(2),
                                 on_sample=record, cancelled=cancelled)
        return dict(receipt, endpoints=endpoints, speed_deg_s=speed)

    def run_physical_pair(self, plan, cancelled, speed):
        """Execute the admitted stage and retain both measured endpoint receipts."""
        counts = {side: 0 for side in ARMS}
        def record(side, packet):
            counts[side] += 1
        try:
            result = self.drive_prepared_pair(plan, speed, cancelled, record)
            if set(result['endpoints']) != set(ARMS) or cancelled():
                raise ValueError('Pair closeout is incomplete or superseded')
            return dict(result, completed=True, physical_execution=True,
                        simulated=False, feedback_samples=counts)
        except BaseException:
            self._stop_members(ARMS, plan['stop_generations'])
            raise

    def execute_pair(self, request, profile_generation, run_stage):
        """Consume a stage exactly once; the station supplies its execution backend."""
        base = dict(arm=request['arm'], operation='execute_pair')
        token, stage_id = request.get('request_id'), request.get('stage_id')
        if not all(isinstance(v, str) and 1 <= len(v) <= 128 for v in (token, stage_id)):
            return dict(**base, **error('invalid_request', 'Pair execution requires a stage and request ID'))
        record = self.receipts / ('pair-' + hashlib.sha256(token.encode()).hexdigest() + '.json')
        identity = dict(request_id=token, stage_id=stage_id, profile_generation=profile_generation)
        with command_admission(self.root):
            if record.exists():
                try:
                    saved = json.loads(record.read_text())
                except (OSError, ValueError):
                    return dict(**base, **error('outcome_unknown', 'Unreadable pair execution journal', False))
                if not isinstance(saved, dict) or saved.get('identity') != identity:
                    return dict(**base, **error('request_conflict', 'Request already identifies another pair action'))
                return saved.get('response') or dict(**base, **error(
                    'outcome_unknown', 'Pair execution has no final receipt; do not replay', False))
            with self.motion:
                plan = self.pair_plan
                if (not plan or plan.get('stage', {}).get('stage_id') != stage_id
                        or plan['profile_generation'] != profile_generation or any(
                            stop_generation(self.root, s) != plan['stop_generations'][s] for s in ARMS)):
                    return dict(**base, **error('stale_stage', 'Obtain a fresh prepared pair stage'))
                if self.motion_owner is not None or self.motion_queue:
                    return dict(**base, **error('busy', 'Another station motion is active or queued'))
                self.save_receipt(record, dict(identity=identity, boot_id=self.boot_id))
                self.motion_owner = 'pair'
                self.pair_plan = None

        def superseded():
            return any(stop_generation(self.root, s) != plan['stop_generations'][s] for s in ARMS)
        try:
            try:
                result = run_stage(plan, superseded)
                with command_admission(self.root):
                    complete = result.get('completed') is True and not superseded()
                    response = (dict(**base, ok=True, result=result) if complete else
                                dict(**base, result=result, **error('pair_incomplete',
                                     result.get('fault') or 'Stop superseded execution', False)))
                    self.save_receipt(record, dict(identity=identity, boot_id=self.boot_id, response=response))
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
                response = dict(**base, **error('outcome_unknown', str(exc), False))
                self.save_receipt(record, dict(identity=identity, boot_id=self.boot_id, response=response))
            return response
        finally:
            self._release_motion('pair')

    def _stop_members(self, sides, expected_generations=None):
        """Publish every stop before waiting for any measured hold."""
        pending = {}
        skipped = {}
        with command_admission(self.root):
            with self.motion:
                queued = {arm for arm, _ in self.motion_queue}
            for arm in sides:
                previous = stop_generation(self.root, arm)
                if expected_generations is not None and previous != expected_generations[arm]:
                    # Another stop already invalidated this command. Preserve its acknowledgement.
                    skipped[arm] = dict(requested=False, confirmed=False, hold_confirmed=False,
                                        superseded=True, stop_generation=previous, state=self.states[arm])
                    continue
                generation = previous + 1
                invalidate_prepared(self.root,arm)
                self.owner_prepared_workers[arm] = None
                self.save_receipt(self.root / f'stop-generation-{arm}.json', generation)
                worker = self.workers[arm]
                stop = self.stop_paths[arm]
                if worker is not None:
                    stop.with_suffix('.ack').unlink(missing_ok=True)
                    stop.touch(mode=0o600)
                pending[arm] = worker, generation
            with self.motion:
                self.motion.notify_all()

        deadline = time.monotonic() + STOP_ACK_TIMEOUT_S
        while time.monotonic() < deadline and any(
                worker is not None and not self.stop_paths[arm].with_suffix('.ack').exists()
                for arm, (worker, _) in pending.items()):
            time.sleep(.02)
        members = dict(skipped)
        with command_admission(self.root):
            for arm, (worker, generation) in pending.items():
                current = self.workers[arm] is worker and stop_generation(self.root, arm) == generation
                inactive = current and worker is None and not self.recovery_required[arm]
                held = (current and worker is not None and self.states[arm] != 'fault'
                        and self.stop_paths[arm].with_suffix('.ack').exists())
                if current and worker is not None and self.states[arm] != 'fault':
                    self.states[arm] = 'holding' if held else 'stopping'
                    if held: self.worker_paused[arm] = (worker, True)
                members[arm] = dict(requested=True, confirmed=inactive or held,
                                    hold_confirmed=held or (inactive and arm in queued),
                                    no_active_session=inactive, queued_cancelled=arm in queued,
                                    state='inactive' if inactive else self.states[arm],
                                    stop_generation=generation)
        return members

    def _motion_turn(self, arm, expected_generation, concurrent_gripper=False):
        """FIFO queue; only gripper-only commands may share a pair-profile turn."""
        ticket = object()
        deadline = time.monotonic() + MAX_MOTION_QUEUE_WAIT_S
        with self.motion:
            self.motion_queue.append((arm, ticket))
            self.motion.notify_all()
            def available():
                return (self.motion_owner is None or
                        concurrent_gripper and self.motion_owner == 'grippers' and arm not in self.gripper_owners)
            while not available() or self.motion_queue[0][1] is not ticket:
                if stop_generation(self.root, arm) != expected_generation:
                    self.motion_queue.remove((arm, ticket))
                    self.motion.notify_all()
                    return 'stale'
                if time.monotonic() >= deadline:
                    self.motion_queue.remove((arm, ticket))
                    self.motion.notify_all()
                    return 'timeout'
                self.motion.wait(.1)
            if stop_generation(self.root, arm) != expected_generation:
                self.motion_queue.popleft()
                self.motion.notify_all()
                return 'stale'
            self.motion_queue.popleft()
            if concurrent_gripper:
                self.motion_owner = 'grippers'
                self.gripper_owners.add(arm)
            else:
                self.motion_owner = arm
            self.motion.notify_all()
            return 'acquired'

    def _release_motion(self, arm):
        with self.motion:
            if self.motion_owner == 'grippers' and arm in self.gripper_owners:
                self.gripper_owners.remove(arm)
                if not self.gripper_owners:
                    self.motion_owner = None
            elif self.motion_owner == arm:
                self.motion_owner = None
            else:
                raise RuntimeError('Motion queue owner changed unexpectedly')
            self.motion.notify_all()

    def _execute(self, request, *, rental_admission=None):
        arm, operation = request['arm'], request['operation']
        if rental_admission is not None:
            try: rental_admission.check()
            except RentalDenied as exc: return error('rental_unavailable', str(exc), False)
            if operation in RENTAL_MOTIONS and (type(request.get('expected_stop_generation')) is not int
                                               or request['expected_stop_generation'] < 0):
                return error('invalid_request', 'Rental motion requires an explicit stop generation', False)
        token = request.get('request_id')
        if not isinstance(token, str) or not 1 <= len(token) <= 128:
            return error('invalid_request', 'Side-effect requests require a stable request_id of 1..128 characters')
        key = hashlib.sha256(token.encode()).hexdigest()
        path = self.receipts / (key + '.json')
        fingerprint = hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest()
        if path.exists():
            try:
                saved = json.loads(path.read_text())
            except (OSError, ValueError):
                if rental_admission is not None: rental_admission.uncertain()
                return error('outcome_unknown', 'Request journal is unreadable', False)
            if not isinstance(saved, dict) or saved.get('fingerprint') != fingerprint:
                return error('request_conflict', 'request_id was already used for another command')
            if self.boot_id and saved.get('boot_id') and saved['boot_id'] != self.boot_id:
                return error('previous_boot', 'Request belongs to a previous boot')
            if not saved.get('response') and rental_admission is not None: rental_admission.uncertain()
            return saved.get('response') or error('outcome_unknown', 'Previous request was interrupted', False)
        if self.current_care[arm] and operation not in ('park', 'disable', 'turn_end', 'reset_broker', 'super_reset'):
            return error('current_care', self.current_care[arm], False)
        if operation in ('turn_start', 'turn_end'):
            turn = request['turn_id']
            if operation == 'turn_start':
                if not self.turns[arm]:
                    self.turn_failed[arm] = False
                    self.audio[arm].begin()
                self.turns[arm].add(turn)
            else:
                if turn in self.turns[arm]:
                    self.turn_failed[arm] |= request.get('success') is not True
                    self.turns[arm].discard(turn)
                    if not self.turns[arm]:
                        self.audio[arm].finish(not self.turn_failed[arm])
            response = dict(ok=True, result={'active_turns': len(self.turns[arm])})
            self.save_receipt(path, {'fingerprint': fingerprint, 'response': response})
            return response
        self.save_receipt(path, {'fingerprint': fingerprint, 'boot_id': self.boot_id})
        admitted_generations = None
        try:
            if operation == 'gripper' and self.concurrent_grippers():
                with command_admission(self.root):
                    admitted_generations = {side: stop_generation(self.root, side) for side in ARMS}
            expected = request.get('expected_stop_generation')
            if expected is None:
                expected = stop_generation(self.root, arm)
            if type(expected) is not int or expected != stop_generation(self.root, arm):
                response = error('stale_stop_generation',
                                 'expected_stop_generation does not match current stop_generation')
            elif operation == 'super_reset':
                response = self._super_reset(arm, expected)
            elif operation == 'reset_broker':
                response = self._reset_session(arm, expected,operator_confirmed=request.get('operator_confirmed'))
            else:
                if rental_admission is not None and operation in RENTAL_MOTIONS:
                    rental_admission.arm_watchdog(expected)
                concurrent_gripper = operation == 'gripper' and self.concurrent_grippers()
                turn = self._motion_turn(arm, expected, concurrent_gripper)
                if turn == 'stale':
                    response = error('stale_stop_generation',
                                     'A stop cancelled the queued command before motion')
                elif turn == 'timeout':
                    response = error('queue_timeout', 'Station motion queue exceeded 15 minutes')
                else:
                    try:
                        peer = other_arm(arm)
                        if operation != 'disable' and (self.recovery_required[peer] or
                                self.workers[peer] is not None and self.states[peer] in ('fault', 'stopping')):
                            response = error('peer_recovery_required',
                                             f'{peer} has an unresolved motor session', False)
                        else:
                            if rental_admission is not None: rental_admission.check()
                            issued = dict(request, _concurrent_gripper=True) if concurrent_gripper else request
                            if rental_admission is not None:
                                # The receipt fingerprint above includes the private
                                # binding. Worker/business payloads never receive it.
                                issued = {key: value for key, value in issued.items() if key != '_rental'}
                            response = self._send(issued)
                        if concurrent_gripper and not completed_gripper(response):
                            self._stop_members(ARMS, admitted_generations)
                    finally:
                        self._release_motion(arm)
        except RentalDenied as exc:
            response = error('rental_unavailable', str(exc), False)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            if rental_admission is not None: rental_admission.uncertain()
            if self.workers[arm] is not None:
                try:
                    with command_admission(self.root): invalidate_prepared(self.root,arm)
                except OSError:
                    pass  # Proof metadata must never suppress existing protective handling.
                self.states[arm] = 'fault'
                self.latch_startup_fault(arm,'interrupted')
            response = error('controller_unavailable', str(exc), False)
            if admitted_generations is not None:
                self._stop_members(ARMS, admitted_generations)
        if rental_admission is not None:
            response = correlated(request, response)
        self.save_receipt(path, {'fingerprint': fingerprint, 'boot_id': self.boot_id, 'response': response})
        if operation == 'disable' and response.get('ok'):
            self.current_care[arm] = None
        return response

    def _hold_provenance(self, arm, worker):
        selection = self.rental_guard.selection()
        return dict(worker_pid=worker.pid,worker_starttime=_process_starttime(worker.pid),
                    boot_id=self.boot_id,profile_station=selection['station'],
                    profile_generation=selection['generation'],adapter_source_sha256=self.sources)

    def _current_owner_hold(self, arm, worker, generation, provenance):
        if (self.workers[arm] is not worker or worker.poll() is not None
                or self.recovery_required[arm] or self.current_care[arm]
                or self.states[arm] != 'holding' or self.worker_paused[arm] != (worker,True)
                or not self.stop_paths[arm].exists() or not self.stop_paths[arm].with_suffix('.ack').exists()
                or stop_generation(self.root,arm) != generation or source_hashes() != self.sources
                or self._hold_provenance(arm,worker) != provenance):
            return False
        sample = self._observe_snapshot(arm,required=True)
        motors = sample.get('motors',[])
        return (sample.get('fresh') is True and len(motors)==7
            and all(m.get('connected') is True and m.get('faults') == [] and m.get('status')==1
                    and _finite(m.get('velocity_rad_s')) and abs(m['velocity_rad_s'])<.02 for m in motors)
            and self.workers[arm] is worker and worker.poll() is None
            and stop_generation(self.root,arm)==generation
            and self.worker_paused[arm]==(worker,True)
            and self._hold_provenance(arm,worker)==provenance and source_hashes()==self.sources)

    def _owner_stop_proof(self, arm, worker, generation):
        """Find one bounded, private, exact current owner Stop receipt."""
        provenance = self._hold_provenance(arm,worker)
        names = list(self.receipts.glob('stop-*.json'))
        if len(names)>4096:raise ValueError('Stop history needs bounded owner review')
        matches=[]
        for path in names:
            if re.fullmatch(r'stop-[0-9a-f]{32}\.json',path.name) is None:continue
            fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK)
            with os.fdopen(fd,'rb') as stream:
                info=os.fstat(stream.fileno())
                if (not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or info.st_nlink!=1
                        or info.st_mode & 0o022 or info.st_size>65536):
                    raise ValueError('Owner-controlled Stop receipt required')
                receipt=json.loads(stream.read(65537))
            result=receipt.get('result',{})
            if (receipt.get('ok') is True and receipt.get('operation')=='stop' and receipt.get('arm')==arm
                    and result.get('evidence_id')==path.stem and result.get('stop_generation')==generation
                    and result.get('os_boot_id')==self.boot_id and result.get('hold_confirmed') is True
                    and result.get('owner_hold_provenance')==provenance):
                matches.append(path.stem)
        if len(matches)!=1:raise ValueError('Exact current owner Stop provenance is unconfirmed')
        return matches[0],provenance

    def _super_reset(self, arm, expected):
        """Classify and repair only proven metadata; no motor command or restart."""
        stages=[]; reset=None; blocked=None
        worker=self.workers[arm]
        if worker is None or worker.poll() is not None:
            stages.append(dict(stage='classify',status='disabled_recovery_candidate'))
            try:
                if self.rental_guard is not None:self.rental_guard.transition()
                reset=self._reset_session(arm,expected,operator_confirmed=True)
            except (OSError,ValueError):
                reset=error('rental_ownership_unresolved','Canonical rental ownership must be reconciled first',False)
            if reset.get('ok') is True:stages.append(dict(stage='disabled_reset',status='completed'))
            elif reset.get('error',{}).get('code')=='not_required':stages.append(dict(stage='disabled_reset',status='not_required'))
            else:blocked=reset.get('error',{}).get('code','reset_unconfirmed')
        else:
            stages.append(dict(stage='classify',status='live_controller'))
            if self.rental_guard is None:blocked='no_delegation'
            else:
                reserved=False
                try:
                    with self.motion:
                        if self.motion_owner is not None or self.motion_queue:raise ValueError('Station is busy')
                        self.motion_owner=arm;reserved=True
                    with self.rental_guard.mutex,command_admission(self.root):
                        evidence,provenance=self._owner_stop_proof(arm,worker,expected)
                        repaired=self.rental_guard.reconcile_ended_hold(arm,expected,
                            held_proof=lambda:self._current_owner_hold(arm,worker,expected,provenance))
                        stages.append(dict(stage='ended_handoff',status='completed',evidence_id=evidence,**repaired))
                except (OSError,ValueError,KeyError,TypeError) as exc:
                    blocked='ended_handoff_unconfirmed'
                    stages.append(dict(stage='ended_handoff',status='blocked',reason=str(exc)))
                finally:
                    if reserved:self._release_motion(arm)
        if blocked:stages.append(dict(stage='recovery',status='blocked',blocker=blocked))
        available,reason=self._preparation_available(arm)
        result=dict(stages=stages,motor_commands=0,service_actions=0,
                    recovery_completed=blocked is None,rental_prepare_available=available,
                    rental_prepare_blocked=reason,public_rental_ready=None,
                    supported_shutdown_required=False,observed_state=self.states[arm],
                    stop_generation=stop_generation(self.root,arm))
        if blocked and worker is not None and worker.poll() is None:
            result['supported_shutdown_required']=self._supported_shutdown_candidate(arm,worker,expected)
        if reset is not None and reset.get('ok') is True:result.update(reset['result'])
        if blocked:result['blocker']=blocked
        # Successful inspection can report a blocker without losing its staged
        # evidence in clients that raise on protocol-level errors.
        return dict(ok=True,state=self.states[arm],result=result)

    def _supported_shutdown_candidate(self, arm, worker, expected):
        """Classify only; normal supported Disable remains a separate command.

        Insufficient historical Stop proof can block metadata repair while the
        live owner is independently known. Unknown current identity, feedback,
        motion or rental authority never becomes shutdown permission here.
        """
        if self.rental_guard is None:return False
        try:
            with self.rental_guard.mutex,command_admission(self.root):
                self.rental_guard.transition()
                selected=self.rental_guard.selection();config=self.rental_guard.config()
                if (selected['mode'] not in ('dual','single-'+arm) or self.boot_id is None
                        or config is not None and (config['boot_id']!=self.boot_id
                            or config['profile_generation']!=selected['generation'] or config['station']!=selected['station'])):
                    return False
                marker_path=self.active_paths[arm]
                info=marker_path.lstat()
                if (not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or info.st_nlink!=1 or info.st_mode&0o022):
                    return False
                marker=json.loads(marker_path.read_bytes())
                if marker != dict(arm=arm,worker_pid=worker.pid,boot_id=self.boot_id):return False
                identity=self._hold_provenance(arm,worker)
                def known():
                    with self.motion:
                        return (self.motion_owner is None and not self.motion_queue
                            and self.workers[arm] is worker and worker.poll() is None
                            and self.states[arm] in ('holding','fold','fault')
                            and self.worker_paused[arm] is not None and self.worker_paused[arm][0] is worker
                            and stop_generation(self.root,arm)==expected and source_hashes()==self.sources
                            and self._hold_provenance(arm,worker)==identity)
                if not known():return False
                sample=self._observe_snapshot(arm,required=True);motors=sample.get('motors',[])
                if (sample.get('fresh') is not True or len(motors)!=7
                        or any(m.get('connected') is not True or m.get('faults')!=[] or m.get('status')!=1
                            or not _finite(m.get('velocity_rad_s')) or abs(m['velocity_rad_s'])>=.02 for m in motors)):
                    return False
                self.rental_guard.transition()
                return (known() and json.loads(marker_path.read_bytes())==marker
                        and self.rental_guard.selection()==selected and self.rental_guard.config()==config)
        except (OSError,ValueError,KeyError,TypeError):return False

    def _reset_session(self, arm, expected,*,operator_confirmed=False):
        """Archive an abandoned session without restarting or signalling a worker."""
        import fcntl

        if operator_confirmed is not True:return error('operator_confirmation_required','Explicit normal operator recovery is required')

        with self.motion:
            if self.motion_owner is not None or self.motion_queue:
                return error('busy', 'Wait for the station motion queue to clear')
            self.motion_owner = arm
        try:
            with command_admission(self.root):
                if stop_generation(self.root, arm) != expected:
                    return error('stale_stop_generation', 'A newer stop superseded this reset')
                worker = self.workers[arm]
                if worker is not None and worker.poll() is None:
                    return error('worker_active', 'The controller is still running. Use supported Disable motors')
                if worker is None and not self.recovery_required[arm]:
                    metadata=self.startup_directory/('clean-startup-'+arm+'.json')
                    if not metadata.exists() and not metadata.is_symlink():
                        return error('not_required', 'There is no interrupted broker session to reset')
                    try:
                        policy=self.startup_policy(arm);known=policy.load()
                    except (OSError,ValueError):
                        return error('startup_history_unknown','Startup history needs owner review',False)
                    if known is None or known['phase']=='clean':
                        return error('not_required', 'There is no interrupted broker session to reset')
                    # Exact explicit reset has already passed normal ownership,
                    # operator confirmation and stop-generation admission.
                    from metal_ownership import StationOwnership
                    ownership=StationOwnership(Path.home()/'armfarm/profiles/ownership.json')
                    with (Path.home()/f'.metal-station-{arm}.lock').open('a') as lease:
                        try:fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
                        except BlockingIOError:return error('busy','Another controller owns this arm')
                        evidence=self.startup_evidence(arm,ownership,reserved=True,recovering=True)
                        verify_disabled_motors(arm)
                        self.retire_startup_warning(arm)
                        policy.operator_recovered(evidence,operator_confirmed=operator_confirmed)
                    return dict(ok=True,state='inactive',result={'reset':True,'disabled':True,'startup_recovered':True})
                path = self.active_paths[arm]
                if not path.exists():
                    path = self.root / 'active-session.json'
                try:
                    marker = json.loads(path.read_text())
                    pid = marker['worker_pid']
                    if (marker['arm'] != arm or self.boot_id is None or
                            str(UUID(marker['boot_id'])) != self.boot_id or
                            type(pid) is not int or pid <= 1 or (worker is not None and worker.pid != pid)):
                        raise ValueError('Invalid session identity')
                except (OSError, TypeError, KeyError, ValueError, AttributeError):
                    return error('unverified_session', 'Cannot verify the interrupted worker identity; inspect on station', False)
                try:
                    os.killpg(pid, 0)
                except ProcessLookupError:
                    pass
                else:
                    return error('worker_active', 'The previous controller process group is still present; inspect on station')
                # Share the exact per-arm lock used by the worker and local controllers.
                with (Path.home() / f'.metal-station-{arm}.lock').open('a') as lease:
                    try:
                        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        return error('busy', 'Another controller owns this arm')
                    try:
                        verify_disabled_motors(arm)
                    except (OSError, ValueError) as exc:
                        return error('disabled_feedback_required', str(exc))
                    if worker is not None:
                        worker.stdin.close()
                        worker.stdout.close()
                    self.save_receipt(self.interrupted_paths[arm], {
                        'session': marker, 'reset_on_boot': self.boot_id, 'reset_unix_s': time.time(),
                    })
                    path.unlink()
                    self.workers[arm] = None
                    self.current_care[arm] = None
                    self.recovery_required[arm] = False
                    self.recovery_warnings[arm] = None
                    self.states[arm] = 'disabled'
                    # The old worker group is gone and seven motors have just
                    # been verified disabled. Clearing the startup latch still
                    # requires the complete provenance/no-owner evidence.
                    try:policy=self.startup_policy(arm);known=policy.load()
                    except (OSError,ValueError):known=None
                    if known is not None:
                        from metal_ownership import StationOwnership
                        ownership=StationOwnership(Path.home()/'armfarm/profiles/ownership.json')
                        evidence=self.startup_evidence(arm,ownership,reserved=True,recovering=True)
                        policy.operator_recovered(evidence,operator_confirmed=operator_confirmed)
                    return dict(ok=True, state='inactive', result={'reset': True, 'disabled': True})
        finally:
            self._release_motion(arm)

    def check_current_care(self):
        """Give a sustained joint-current warning a queued, guarded park."""
        for arm in ARMS:
            if self.workers[arm] is None or self.current_care[arm]:
                continue
            if self.states[arm] not in ('holding', 'moving'):
                continue
            snapshot = latest_snapshot(arm)
            if not snapshot.get('fresh') or not recent_rated_current_warning(snapshot):
                continue
            motors = snapshot.get('motors', [])
            if len(motors) != 7 or any(motor.get('status') != 1 for motor in motors):
                continue
            profiles = read_profiles()
            settings = profiles['profiles'][profiles['active']]
            limits = actuator_limits({'left': 'can0', 'right': 'can1'}[arm], settings)
            high = [motor['name'] for motor, limit in zip(motors[:6], limits[:6])
                    if abs(motor['current_a']) > limit.timed_a]
            if not high:
                continue
            try:
                with command_admission(self.root): invalidate_prepared(self.root,arm)
            except OSError:
                pass  # Continue existing current protection even if metadata is unavailable.
            self.current_care[arm] = (f'{", ".join(high)} held above rated current; '
                                      'protective park requested. Disable after checking support.')
            threading.Thread(target=self._current_care_action, args=(arm, snapshot),
                             daemon=True).start()

    def _current_care_action(self, arm, snapshot):
        try:
            if self.workers[arm] is None:
                self.current_care[arm] = None
                return
            if snapshot.get('gripper', {}).get('stroke_mm', 0) < 70:
                self.handle({'arm': arm, 'operation': 'stop'})
                self.current_care[arm] = ('Joint current remained above rated with a possible load in '
                                          'the gripper. Motion stopped; operator must inspect and park.')
                return
            result = self.handle({'arm': arm, 'operation': 'park', 'at_nominal_zero': False,
                                  'request_id': f'current-care-{arm}-{time.time_ns()}'})
            if self.workers[arm] is None:
                self.current_care[arm] = None
                return
            if not result.get('ok') or not result.get('result', {}).get('reached'):
                self.current_care[arm] = ('Protective park did not complete. Hold and inspect the arm: '
                                          + str(result.get('error') or result.get('result')))
            else:
                self.current_care[arm] = ('Joint current warning parked the arm. '
                                          'Inspect and disable the supported motor session.')
        except (OSError, RuntimeError, ValueError) as exc:
            self.current_care[arm] = f'Protective park failed: {exc}. Inspect the supported arm.'

    def save_receipt(self, path, value):
        temporary = path.with_suffix('.tmp')
        with temporary.open('w') as output:
            json.dump(value, output)
            output.flush()
            os.fsync(output.fileno())
        temporary.replace(path)
        if os.name == 'posix':
            descriptor = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)

    def _send(self, request):
        if request['operation'] != '_prepare_pair_member':
            return self._send_worker(request)
        with listen_for_worker() as (listener, name):
            reply = self._send_worker(dict(request, pair_channel=name, broker_pid=os.getpid()))
            if not reply.get('ok'):
                return reply
            record = reply['result']
            worker_pid = record.get('worker_pid')
            worker = self.workers[request['arm']]
            if (type(worker_pid) is not int or worker_pid <= 0 or worker is None
                    or os.getpgid(worker_pid) != worker.pid):
                raise ValueError('Pair readiness came from outside the commissioned worker session')
            with accept_worker(listener, worker_pid, timeout=2) as channel:
                channel.settimeout(2)
                if receive(channel) != record:
                    raise ValueError('Pair readiness differs between the worker channels')
            return reply

    def _send_worker(self, request, *, startup_token=None):
        arm = request['arm']
        worker = self.workers[arm]
        stop_path = self.stop_paths[arm]
        active_path = self.active_paths[arm]
        if self.recovery_required[arm]:
            return error('recovery_required', 'A previous controller session may still hold torque', False)
        if request['operation']=='enable' and startup_token is None and self.startup_status(arm)['reset_required']:
            return error('recovery_required','Startup fault reset is required before enabling',False)
        if self.pair_plan and request['operation'] in ('enable', 'disable', 'move', 'nudge_move', 'park', 'unpack', 'gripper'):
            self.pair_plan.pop('stage', None)
        expected = request.get('expected_stop_generation')
        if expected is not None and (type(expected) is not int or expected != stop_generation(self.root, request['arm'])):
            return error('stale_stop_generation', 'expected_stop_generation does not match current stop_generation')
        if request.get('resume_after_pause') is True and expected is None:
            return error('invalid_request', 'resume_after_pause requires expected_stop_generation')
        if request['operation'] in ('enable', 'move', 'nudge_move', 'gripper', 'park', 'unpack') and expected is None:
            request = {**request, 'expected_stop_generation': stop_generation(self.root, request['arm'])}
        if worker is None:
            if request['operation'] != 'enable':
                return error('disabled', 'Session is disabled')
            if source_hashes() != self.sources:
                return error('source_changed', 'Adapter source changed since broker startup', False)
            with command_admission(self.root): invalidate_prepared(self.root,arm)
            stop_path.unlink(missing_ok=True)
            stop_path.with_suffix('.ack').unlink(missing_ok=True)
            log = (self.root / (request['arm'] + '.log')).open('a')
            active = {'arm': request['arm'], 'worker_pid': None, 'boot_id': self.boot_id}
            self.save_receipt(active_path, active)
            try:
                environment=dict(os.environ)
                environment.pop('ARMFARM_INTERNAL_STARTUP_TOKEN',None)
                if startup_token is not None:environment['ARMFARM_INTERNAL_STARTUP_TOKEN']=startup_token
                worker = subprocess.Popen(
                    ['bash', str(Path(__file__).with_name('run-metal-armfarm-worker.sh')),
                     arm, str(stop_path)], stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE, stderr=log, text=True, bufsize=1, start_new_session=True,env=environment)
                self.workers[arm] = worker
                self.worker_paused[arm] = None
                self.owner_prepared_workers[arm] = None
                self.save_receipt(active_path, {**active, 'worker_pid': worker.pid})
            except OSError:
                if worker is None:
                    active_path.unlink(missing_ok=True)
                raise
            finally:
                log.close()
        if worker.poll() is not None:
            self.states[arm] = 'fault'
            self.latch_startup_fault(arm,'interrupted')
            return error('controller_exited', 'Controller exited', False)
        if self.pending_preparations.get(arm) is worker:
            if not select.select([worker.stdout], [], [], 0)[0]:
                return error('busy', 'Worker is finishing an expired preparation')
            worker.stdout.readline()
            del self.pending_preparations[arm]
        transition = {'enable': 'enabling', 'move': 'moving', 'nudge_move': 'moving', 'park': 'moving', 'unpack': 'moving',
                      'gripper': 'moving', 'disable': 'disabling'}
        self.states[arm] = transition.get(request['operation'], self.states[arm])
        worker.stdin.write(json.dumps(dict(request,_startup_token=startup_token) if startup_token is not None else request) + '\n')
        worker.stdin.flush()
        if request['operation'] in ('_prepare_pair_member', '_pair_parked_sample', '_gripper_pair_start_sample', RENTAL_PREPARE) and not select.select([worker.stdout], [], [], 30)[0]:
            self.pending_preparations[arm] = worker
            return error('timeout', 'Worker preparation timed out', False)
        line = worker.stdout.readline()
        if not line:
            raise RuntimeError('Controller closed its response channel')
        response = json.loads(line)
        owner_anchor = response.pop('owner_park_joints_rad',None)
        self.states[arm] = response.get('state', self.states[arm])
        failure=response.get('error')
        if self.states[arm]=='fault' or type(failure) is dict and failure.get('code') in ('hardware_fault','controller_exited'):
            self.latch_startup_fault(arm)
        if type(response.get('paused')) is bool:
            self.worker_paused[arm] = (worker, response['paused'])
        # A successful preparation makes no SDK write and retains the exact
        # park anchor for a lost-ACK retry. Stop and every other worker response
        # still invalidate it through their existing paths.
        if response.get('owner_prepared') is False and not (request['operation']==RENTAL_PREPARE and response.get('ok') is True):
            self.owner_prepared_workers[arm] = None
        if (request['operation']=='enable' and response.get('ok') is True and response.get('owner_prepared') is True
                and response.get('paused') is False and self.states[arm]=='fold'):
            if isinstance(owner_anchor,list) and len(owner_anchor)==6 and all(_finite(value) for value in owner_anchor):
                self.owner_prepared_workers[arm] = (worker,list(owner_anchor))
        if request['operation'] == 'enable' and response.get('ok') is True and self.states[arm] in ('fold', 'parked'):
            self.recovery_warnings[arm] = None
            try:
                archived = json.loads(self.interrupted_paths[arm].read_text())
                self.save_receipt(self.interrupted_paths[arm],
                                  {**archived, 'enable_verified_on_boot': self.boot_id})
            except FileNotFoundError:
                pass
            except (OSError, ValueError, TypeError) as exc:
                print(f'Could not annotate recovered {arm} session: {exc}', file=sys.stderr, flush=True)
        if self.states[arm] == 'disabled':
            worker.stdin.close()
            worker.wait(timeout=10)
            worker.stdout.close()
            active_path.unlink(missing_ok=True)
            self.workers[arm] = None
            self.worker_paused[arm] = None
            self.owner_prepared_workers[arm] = None
            if request['operation']=='disable' and response.get('ok') is True:
                try:self.startup_policy(arm).clean_disabled()
                except (OSError,ValueError):pass
        return response


def serve(path, ownership=None, pair_speed=None):
    import fcntl
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with path.with_suffix('.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path.unlink(missing_ok=True)
        broker = Broker(path.parent)
        if ownership is not None:
            if ownership.path.parent!=Path.home()/'armfarm/profiles':
                raise ValueError('Startup policy requires canonical station ownership directory')
            broker.startup_directory=ownership.path.parent/'motor-startup'
            broker.rental_guard = ownership.rental
            def qualified_feedback_required(arm):
                # Reads intentionally precede canonical rental claims. The
                # configured delegated side must already require strict native
                # feedback for those unbound readiness observations as well.
                grant = ownership.rental.config()
                return grant is not None and arm in grant['leases']
            broker.qualified_feedback_required = qualified_feedback_required
        if pair_speed is not None:
            if ownership is None or not math.isfinite(pair_speed) or not .5 <= pair_speed <= 1.5:
                raise ValueError('Pair execution requires ownership and a speed from 0.5 to 1.5 deg/s')
            broker.pair_executor = lambda plan, cancelled: broker.run_physical_pair(plan, cancelled, pair_speed)
            broker.concurrent_grippers = lambda: ownership.selection()['mode'] == 'pair'
        def current_care_loop():
            while True:
                try:
                    broker.check_current_care()
                except (OSError, ValueError, KeyError, TypeError, sqlite3.Error) as exc:
                    print(f'Current care check failed: {exc}', file=sys.stderr, flush=True)
                time.sleep(.5)

        threading.Thread(target=current_care_loop, daemon=True).start()

        # Independent of the station bridge and its expiry thread. No authority
        # file/no previously admitted lease means no hardware-facing callback.
        def rental_watchdog_loop():
            while True:
                try:
                    with ownership.lock(False):
                        ownership.rental.step(lambda arm, generation:
                            broker._stop_members((arm,), {arm: generation})[arm])
                except (OSError, ValueError, KeyError, TypeError):
                    pass  # Existing watch ownership stays quarantined/retained.
                time.sleep(.2)
        if ownership is not None:
            threading.Thread(target=rental_watchdog_loop, daemon=True).start()

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                line = self.rfile.readline(65537)
                authenticated = None
                try:
                    if len(line) > 65536:
                        raise ValueError('Request exceeds 64 KiB')
                    request = json.loads(line)
                    if isinstance(request, dict) and request.get('operation') in ('stop_pair', *PAIR_STAGE_OPERATIONS) and ownership is None:
                        response = dict(arm=request.get('arm'), operation=request['operation'],
                                        **error('ownership_unavailable', 'Pair profile required'))
                    elif ownership is None:
                        response = broker.handle(request)
                    else:
                        validate_request(request)
                        with contextlib.ExitStack() as stack:
                            try:
                                admission = stack.enter_context(ownership.admit(self.connection, request))
                            except (OSError, ValueError) as exc:
                                response = dict(arm=request['arm'], operation=request['operation'],
                                                **error('ownership_unavailable', str(exc), False))
                            else:
                                if admission is not None:
                                    authenticated = request
                                if request['operation'] in PAIR_STAGE_OPERATIONS:
                                    response = broker.handle_pair_stage(request, ownership.selection()['generation'])
                                else:
                                    response = (broker.handle(request, rental_admission=admission) if admission is not None
                                                else broker.handle(request))
                                try: ownership.completed(request, response)
                                except (OSError, ValueError):
                                    response.setdefault('warnings', []).append('Rental receipt needs operator reconciliation')
                                if request['operation'] == 'capabilities' and response.get('ok'):
                                    response['result']['ownership'] = ownership.selection()
                                    rental_profile = ownership.rental.profile()
                                    if rental_profile is not None: response['result']['rental_profile'] = rental_profile
                                    if response['result']['ownership']['mode'] == 'pair':
                                        pair_capabilities(response['result'], execution_available=broker.pair_executor is not None)
                except (ValueError, OSError) as exc:
                    if authenticated is not None:
                        try: admission.uncertain()
                        except (ValueError, OSError): pass
                        response = error('outcome_unknown', 'Authenticated controller response is unconfirmed', False)
                    else:
                        response = error('invalid_request', str(exc))
                if authenticated is not None:
                    response = correlated(authenticated, response)
                self.wfile.write((json.dumps(response, allow_nan=False) + '\n').encode())

        class Server(socketserver.ThreadingUnixStreamServer):
            daemon_threads = True

        with Server(str(path), Handler) as server:
            os.chmod(path, 0o600)
            threading.Thread(target=broker.clean_startup_loop,args=(ownership,),daemon=True).start()
            server.serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--operator', action='store_true', help='Request explicit root-opted-in native-owner shell access; OS sudo and native safety guards still apply')
    parser.add_argument('--socket', type=Path, default=DEFAULT_SOCKET)
    parser.add_argument('--ownership', type=Path, help='Enforce active profile ownership from this station record')
    parser.add_argument('--pair-speed-deg-s', type=float,
                        help='Enable commissioned paired execution at this station-controlled speed')
    args = parser.parse_args()
    if args.serve and args.operator:
        parser.error('--operator is a client-only flag')
    if args.serve:
        ownership = None
        if args.ownership is not None:
            from metal_ownership import StationOwnership
            ownership = StationOwnership(args.ownership)
        serve(args.socket, ownership, args.pair_speed_deg_s)
    else:
        request = sys.stdin.readline(65537)
        if args.operator:
            if len(request) > 65536: raise ValueError('Bounded operator request required')
            value = json.loads(request); value['operator_access'] = True
            request = json.dumps(validate_request(value), allow_nan=False)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.connect(str(args.socket))
            client.sendall(request.rstrip().encode() + b'\n')
            with client.makefile('r') as response:
                print(response.readline(), end='')


if __name__ == '__main__':
    main()
