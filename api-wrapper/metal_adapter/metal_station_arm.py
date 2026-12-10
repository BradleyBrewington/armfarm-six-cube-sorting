"""General-purpose Metal SDK access and fresh CAN feedback; no task trajectories."""

import math
import importlib.util
from pathlib import Path
import select
import socket
import struct
import threading
import time

from metal_peer_state import BUSES, FRAME, read_peer, sdk_gripper_angles

FEEDBACK_S = .5
ENABLE_FEEDBACK_TIMEOUT_S = .6

class MotorFeedback:
    """Passively track the receipt time of each of the seven motor replies."""

    def __init__(self, bus):
        self.channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # CAN_ERR_FLAG in can_mask selects error frames instead of motor data.
        mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_SFF_MASK
        filters = b''.join(struct.pack('=II', motor, mask) for motor in range(0x11, 0x18))
        self.channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        self.channel.setsockopt(socket.SOL_SOCKET, 35, 1)  # Linux SO_TIMESTAMPNS
        self.channel.bind((bus,))
        self.channel.setblocking(False)
        self.last = {}
        self.raw = {}
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        # Keep draining replies while the command thread runs collision checks.
        while not self.stopped.is_set():
            if not select.select([self.channel], [], [], .05)[0]:
                continue
            try:
                frame, controls, flags, _ = self.channel.recvmsg(FRAME.size, socket.CMSG_SPACE(16))
            except BlockingIOError:
                continue
            self._record_frame(frame,controls,flags)

    def _record_frame(self,frame,controls,flags=0):
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(frame)!=FRAME.size:
            return
        ident,size,data=FRAME.unpack(frame)
        if ident not in range(0x11,0x18) or size!=8 or data[0]&15!=ident-0x10:
            return
        stamps=[value for level,kind,value in controls if level==socket.SOL_SOCKET and kind==35]
        if len(stamps)!=1 or len(stamps[0])!=struct.calcsize('@ll'):
            return
        seconds,nanoseconds=struct.unpack('@ll',stamps[0])
        if seconds<0 or not 0<=nanoseconds<1000000000:
            return
        received=seconds+nanoseconds/1e9
        with self.lock:
            # Keep the existing controller snapshot contract unchanged.
            self.last[ident]=(received,data[0]>>4)
            self.raw[ident-0x10]=(received,bytes(data))

    def raw_snapshot(self):
        """Copy existing receive data only; never open a socket or transmit."""
        with self.lock:
            return dict(self.raw)

    def snapshot(self):
        with self.lock:
            replies = tuple(self.last.values())
        now = time.time()
        fresh = [status for timestamp, status in replies if 0 <= now - timestamp <= FEEDBACK_S]
        newest = max((timestamp for timestamp, _ in replies), default=None)
        return fresh, newest

    def fresh(self):
        return self.snapshot()[0]

    def close(self):
        self.stopped.set()
        self.reader.join()
        self.channel.close()



class IncompleteEnabledFeedback(RuntimeError):
    """Motor feedback is still transitioning from disabled to enabled."""



class StationArm:
    def __init__(self, arm, *, preflight=None, urdf_path=None):
        from metal_sdk import ControlMode, MetalSDKInterface
        from metal_session_recording import (recording_cameras, MetalSessionRecorder, feedback_source_hashes,
                                             installed_source_revision)

        self.arm = arm
        self.bus = BUSES[arm]
        sdk = Path.home() / 'metal-python-ros/metal_sdk'
        self.angles = sdk_gripper_angles(sdk / 'native/can_manager.h')
        # Missing installed provenance disables only qualified feedback. Owner
        # standalone/development control keeps its historical SDK recording.
        qualified={}
        try:
            source_revision=installed_source_revision()
            # This lazy import runs no broker/server entry point and its import
            # graph does not import StationArm or the worker.
            from metal_armfarm_bridge import source_hashes
            decoder_path=Path(__file__).resolve().parents[2]/'monitor/metal_can.py'
            decoder_spec=importlib.util.spec_from_file_location('_armfarm_feedback_decoder',decoder_path)
            decoder_module=importlib.util.module_from_spec(decoder_spec)
            decoder_spec.loader.exec_module(decoder_module)
            qualified=dict(feedback_decoder=decoder_module.decode_reply,gripper_angles=self.angles,
                           adapter_source_sha256=source_hashes(),feedback_source_sha256=feedback_source_hashes(),
                           source_revision=source_revision)
        except Exception:
            pass
        disabled = self.disabled_pose()
        if preflight is not None:
            preflight(disabled)
        self.sdk = MetalSDKInterface(
            can_id=self.bus, urdf_path=str(urdf_path or sdk / 'example/urdf/metal_with_gripper.urdf'),
            arm_end_type=1, enable_arm=False)
        if not self.sdk.Init():
            raise RuntimeError('SDK initialization failed with motors disabled')
        self.sdk.SetArmControlMode(ControlMode.NRT_JOINT_POSITION)
        # Reuse the worker's one passive receiver, never a second query loop.
        self.feedback = MotorFeedback(self.bus)
        try:
            self.recording = MetalSessionRecorder(
                self.sdk, self.bus, profile='ArmFarm general-purpose control',
                cameras=recording_cameras(arm), sample_period_s=.02,
                feedback_provider=self.feedback.raw_snapshot if qualified else None,**qualified)
        except Exception:
            self.feedback.close()
            raise
        print(f'Recording {self.recording.path}', flush=True)

    def disabled_pose(self):
        pose = read_peer(self.arm, self.angles)
        if pose is None:
            raise RuntimeError('No disabled motor feedback')
        if pose.enabled is not False:
            raise RuntimeError('Fresh disabled feedback from all seven motors is required')
        return (*pose.joints_rad, pose.stroke_mm)

    def verify_power_loss(self):
        for _ in range(3):
            if read_peer(self.arm, self.angles) is not None:
                raise RuntimeError('The arm still replies to disabled-state queries')
        observed, _ = self.feedback.snapshot()
        if observed:
            raise RuntimeError('The arm still produces motor feedback')

    def sample(self):
        observed, newest = self.feedback.snapshot()
        sdk_status = list(self.sdk.GetJointErrorCode())
        if observed != [1] * 7 or sdk_status != [1] * 7:
            age = f'{(time.time() - newest) * 1000:.0f} ms' if newest is not None else 'unavailable'
            incomplete = (len(sdk_status) == 7
                          and all(status in (0, 1) for status in sdk_status)
                          and all(status in (0, 1) for status in observed))
            error = IncompleteEnabledFeedback if incomplete else RuntimeError
            raise error(f'Missing or unhealthy enabled feedback: CAN {observed}, '
                        f'SDK {sdk_status}, newest reply age {age}')
        joints = tuple(self.sdk.GetJointPosition())
        velocity = tuple(self.sdk.GetJointVelocity())
        currents = tuple(self.sdk.GetMotorCurrent())
        if any(len(values) != 7 or not all(map(math.isfinite, values))
               for values in (joints, velocity, currents)):
            raise RuntimeError('Invalid SDK feedback')
        return joints, velocity, currents

    def measured_enabled_sample(self):
        """One fresh owner-decoded snapshot from the existing passive receiver.

        Used for measured-orientation planning; never borrow SDK positions or
        create another receiver/query when qualified normalization is absent.
        """
        from metal_session_recording import normalize_motor_feedback
        recording = self.recording
        if not callable(recording.feedback_decoder) or recording.gripper_angles is None:
            raise ValueError('Qualified measured feedback is unavailable')
        sample = normalize_motor_feedback(self.bus,self.feedback.raw_snapshot(),
            recording.gripper_angles,recording.feedback_decoder,recording.provenance['os_boot_id'],
            now=time.time(),monotonic=time.monotonic())
        trace = getattr(self, 'motion_trace', None)
        if trace is not None:
            trace.add('guard_raw_sample', sample=sample)
        if any(motor['status'] != 1 for motor in sample['motors']):
            raise ValueError('Measured orientation requires seven healthy enabled motors')
        return (tuple(sample['joints_rad']) + (sample['gripper']['stroke_mm'],),
                tuple(motor['velocity_rad_s'] for motor in sample['motors']),
                tuple(motor['current_a'] for motor in sample['motors']))

    def target(self, joints):
        target = list(joints)
        trace = getattr(self, 'motion_trace', None)
        if trace is not None:
            try:
                from metal_session_recording import normalize_motor_feedback
                raw = self.feedback.raw_snapshot()
                trace.add('prewrite_raw', frames=[dict(id=motor,
                    received_unix_time_second=received, raw_reply_hex=payload.hex())
                    for motor, (received, payload) in sorted(raw.items())])
                sample = normalize_motor_feedback(self.bus, raw,
                    self.recording.gripper_angles, self.recording.feedback_decoder,
                    self.recording.provenance['os_boot_id'],
                    now=time.time(), monotonic=time.monotonic())
                trace.add('prewrite_normalized', sample=sample)
            except Exception as exc:
                trace.add('prewrite_capture_failed', error=type(exc).__name__)
            trace.add('sdk_call_enter', joints_rad=target)
        token = self.recording.begin_arm_target()
        started = time.monotonic()
        failure = None
        try:
            self.sdk.SetArmJointPosition(target, 1)
        except BaseException as exc:
            failure = exc
            if trace is not None:
                trace.add('sdk_call_raised', error=type(exc).__name__)
            raise
        else:
            if trace is not None:
                trace.add('sdk_call_returned')
        finally:
            finished = time.monotonic()
            try:
                self.recording.finish_arm_target(token, target, started, finished, failure)
            except Exception as exc:
                # Logging must not change an already-issued command's outcome.
                try:
                    self.recording.target_trace_failed(exc)
                except Exception:
                    pass

    def enable(self):
        self.sdk.SetEnableArm(True)

    def disable(self):
        # OFF is idempotent. A lost reply/write must never be reported as a
        # complete disable; retry only OFF and require fresh seven-motor proof.
        for attempt in range(3):
            self.sdk.SetEnableArm(False)
            time.sleep(.2)
            try:
                self.disabled_pose()
                return
            except (RuntimeError, ValueError):
                if attempt == 2:
                    raise

    def event(self, stage, detail):
        try:
            self.recording.set_stage(stage)
            self.recording.event(detail)
        except Exception as exc:
            print(f'Telemetry event failed: {exc}', flush=True)

    def close(self):
        try:
            self.recording.stop()
        finally:
            self.feedback.close()
