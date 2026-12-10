"""Per-arm controller lease and read-only pose of the other Metal arm."""

import errno
import json
import math
import re
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path


BUSES = {'left': 'can0', 'right': 'can1'}
# Emma-X0 uses the actuator zero pose as its nominal fold.
FOLD_MEDIANS = {
    'left': (0.0,) * 6 + (1.0,),
    'right': (0.0,) * 6 + (79.0,),
}
FRAME = struct.Struct('=IB3x8s')
MOTOR_IDS = frozenset(range(1, 8))
CAN_MISSING = {errno.ENODEV, errno.ENETDOWN, errno.ENXIO}
PEER_DROPOUT_S = 5.0


class PartialPeerFeedback(RuntimeError):
    pass


def other_arm(arm):
    return {'left': 'right', 'right': 'left'}[arm]


@dataclass(frozen=True)
class PeerPose:
    arm: str
    joints_rad: tuple
    stroke_mm: float
    source: str
    overopen_rad: float = 0.
    enabled: bool | None = None

    def __post_init__(self):
        if (self.arm not in BUSES or len(self.joints_rad) != 6
                or any(not math.isfinite(q) or abs(q) > math.tau for q in self.joints_rad)
                or not math.isfinite(self.stroke_mm) or not 0 <= self.stroke_mm <= 80
                or self.source not in ('measured', 'fold_median', 'offline')
                or not math.isfinite(self.overopen_rad) or not 0 <= self.overopen_rad <= .55):
            raise ValueError('Invalid peer pose')

    @classmethod
    def folded(cls, arm):
        *degrees, stroke = FOLD_MEDIANS[arm]
        return cls(arm, tuple(map(math.radians, degrees)), stroke, 'fold_median')

    @classmethod
    def offline(cls, path, expected_arm):
        data = json.loads(Path(path).read_text())
        if data['arm'] != expected_arm:
            raise ValueError('Offline peer pose is for the wrong arm')
        return cls(expected_arm, tuple(map(math.radians, data['joint_deg'])),
                   data['stroke_mm'], 'offline')


def sdk_gripper_angles(header):
    match = re.search(r'angles_\s*=\s*\{([^}]+)\}', Path(header).read_text())
    if match is None:
        raise RuntimeError('SDK gripper feedback conversion is unavailable')
    angles = tuple(float(v) for v in match[1].split(',') if v.strip())[:81]
    if len(angles) != 81 or any(a >= b for a, b in zip(angles, angles[1:])):
        raise RuntimeError('Unexpected SDK gripper feedback table')
    return angles


def closed_gripper_lookup_angle(angle, gripper_angles):
    """Map quantized physical zero through the first SDK entry to closed stroke.

    The SDK's first table entry denotes 0 mm at 0.002 rad. Physical zero
    decodes to +/-6.28/65535 rad because the unsigned 16-bit range has no
    central zero code. Positions between physical zero and the first table
    entry remain closed stroke, matching the SDK endpoint conversion without
    its unbounded negative clamp. Preserve the measured angle elsewhere;
    this value is for lookup/range qualification only. The epsilon covers
    float roundoff, not another negative encoder bin or recovery envelope.
    """
    if -6.28 / 65535 - 1e-12 <= angle < gripper_angles[0]:
        return gripper_angles[0]
    return angle


def bounded_gripper_stroke(angle, gripper_angles):
    """Clamp a bounded physical over-open pose for collision checks."""
    # The manually opened physical stop measured 1.964 rad; the SDK table
    # ends near 1.58 rad. Larger excursions still require operator inspection.
    if not -.055 <= angle <= gripper_angles[-1] + .5:
        raise RuntimeError('Gripper feedback is outside its calibrated recovery range')
    stroke = min(range(len(gripper_angles)),
                 key=lambda index: abs(gripper_angles[index] - angle))
    return float(stroke), max(0., angle - gripper_angles[-1])


def read_motor_replies(arm):
    """Request fresh feedback without writing targets or motor power."""
    replies = {}
    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
            can.bind((BUSES[arm],))
            for motor in sorted(MOTOR_IDS):
                # Damiao 0xCC requests feedback. No position, enable, or register writes.
                can.send(FRAME.pack(0x7ff, 8, bytes((motor, 0, 0xcc, 0, 0, 0, 0, 0))))
            deadline = time.monotonic() + .2
            while replies.keys() != MOTOR_IDS:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                can.settimeout(remaining)
                try:
                    ident, size, data = FRAME.unpack(can.recv(FRAME.size))
                except socket.timeout:
                    break
                motor = ident - 0x10
                if motor in MOTOR_IDS and size == 8 and data[0] & 0xf == motor:
                    replies[motor] = data
    except OSError as exc:
        if exc.errno not in CAN_MISSING or replies:
            raise
    return replies


def verify_disabled_motors(arm):
    replies = read_motor_replies(arm)
    if replies.keys() != MOTOR_IDS or any(data[0] >> 4 != 0 for data in replies.values()):
        raise ValueError(f'{arm.capitalize()} needs fresh disabled feedback from all seven motors')


def read_peer(arm, gripper_angles, *, require_gripper_range=False):
    """Read seven motor states. Return None only on total loss."""
    replies = read_motor_replies(arm)
    if not replies:
        return None
    if replies.keys() != MOTOR_IDS:
        raise PartialPeerFeedback(f'Partial {arm} peer feedback ({len(replies)}/7 motors)')
    statuses = [data[0] >> 4 for data in replies.values()]
    if len(set(statuses)) != 1:
        if set(statuses) <= {0, 1}:
            # Enabling or disabling seven motors is sequential. The watcher
            # applies its existing five-second feedback grace to this state.
            raise PartialPeerFeedback(f'{arm.capitalize()} peer is transitioning motor power')
        raise RuntimeError(f'{arm.capitalize()} peer has mixed or unhealthy motor status')
    if statuses[0] not in (0, 1):
        raise RuntimeError(f'{arm.capitalize()} peer has unhealthy motor status {statuses[0]}')
    # Both station arms use 6.28 rad PMAX on all seven motors.
    q = [(int.from_bytes(replies[i][1:3], 'big') / 65535 * 2 - 1) * 6.28
         for i in sorted(MOTOR_IDS)]
    if require_gripper_range and not -0.055 <= closed_gripper_lookup_angle(q[-1], gripper_angles) <= gripper_angles[-1] + 0.5:
        raise ValueError('Clean startup raw gripper feedback is outside the SDK table')
    # Keep the collision model at 80 mm while the enabled broker brings the
    # physical gripper back inside the commanded stroke.
    stroke, excess = bounded_gripper_stroke(q[-1], gripper_angles)
    return PeerPose(arm, tuple(q[:6]), stroke, 'measured', excess, statuses[0] == 1)


class PeerMotionGuard:
    """Check peer feedback at observation and immediately before a controller write."""

    def __init__(self, peer, read_feedback):
        self.read_feedback = read_feedback
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.thread = None
        self.error = None
        self.on_fault = None
        self.motion_active = False
        self.gripper_envelope = False
        self.motion_started_at = 0.
        self.own_path = None
        self.pair_path = None
        self.coordinator = None
        sampled_at = time.monotonic()
        measured = read_feedback() if read_feedback is not None else None
        self.pose = measured or PeerPose.folded(peer)
        if self.pose.arm != peer:
            raise ValueError('Initial feedback belongs to the other peer')
        self.fresh_at = sampled_at
        if measured is not None:
            self._start_watcher()

    def _start_watcher(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._watch, daemon=True)
            try:
                self.thread.start()
            except BaseException:
                self.thread = None
                raise

    def close(self):
        self.stopped.set()
        if self.thread is not None:
            self.thread.join(timeout=1)

    @property
    def fault(self):
        with self.lock:
            return self._fault()

    def _fault(self):
        if self.error is not None:
            return self.error
        now = time.monotonic()
        if self.coordinator is not None:
            try:
                self.coordinator.check(now)
            except RuntimeError as exc:
                return str(exc)
            if now - self.fresh_at >= self.coordinator.watchdog:
                return 'Moving peer feedback exceeded the pair watchdog'
        if self.thread is not None and now - self.fresh_at >= PEER_DROPOUT_S:
            return 'Peer feedback lost for five seconds.'
        return None

    def check(self):
        fault = self.fault
        if fault:
            raise RuntimeError(fault)

    def command(self, write, *args):
        with self.lock:
            fault = self._fault()
            if fault:
                raise RuntimeError(fault)
            if self.coordinator is not None:
                raise RuntimeError('Only checked joint targets may be sent during paired motion')
            return write(*args)

    def command_pair(self, path, measured, measured_at, target, send_target):
        """Bind the exact target written to the same plan that guards peer feedback."""
        with self.lock:
            fault = self._fault()
            if fault or self.coordinator is None or path is not self.own_path:
                raise RuntimeError(fault or 'Pair stage does not own this motion')
            if (not math.isfinite(measured_at) or not 0 <= time.monotonic()-measured_at < self.coordinator.watchdog):
                self.error = 'Local joint observation expired before pair setpoint'
                raise RuntimeError(self.error)
            try:
                path.check(measured[:6], measured[6])
                path.check(target, measured[6])
            except ValueError as exc:
                self.error = str(exc)
                raise
            return self.coordinator.send(send_target,target)

    def begin_motion(self):
        """Take a fresh peer snapshot after the broker grants this motion turn."""
        return self._begin_motion(None, None, None)

    def begin_gripper_motion(self):
        """Allow only peer jaw travel inside a full-stroke collision envelope."""
        return self._begin_motion(None, None, None, gripper_envelope=True)

    def begin_pair_motion(self, own_path, peer_path, coordinator):
        """Bind the moving peer to its screened path and the coordinator's short lease."""
        from metal_pair_coordinator import CheckedPath, WorkerLease
        if not all(isinstance(p,CheckedPath) for p in (own_path,peer_path)) or not isinstance(coordinator,WorkerLease):
            raise ValueError('Pair motion requires a checked peer path and a worker lease')
        return self._begin_motion(own_path, peer_path, coordinator)

    def _begin_motion(self, own_path, peer_path, coordinator, *, gripper_envelope=False):
        if self.read_feedback is None:
            raise RuntimeError('Motion requires measured peer feedback')
        sampled_at = time.monotonic()
        sample = self.read_feedback()
        if sample is None:
            raise RuntimeError('Peer CAN feedback is unavailable')
        with self.lock:
            fault = self._fault()
            if fault or self.motion_active:
                raise RuntimeError(fault or 'A motion guard is already active')
            if peer_path is not None:
                now = time.monotonic()
                coordinator.check(now)
                if now - sampled_at >= coordinator.watchdog:
                    raise ValueError('Pair starting observation expired')
                self._check_pair_sample(sample, peer_path)
                if max(abs(a-b) for a,b in zip(sample.joints_rad,peer_path.points[0])) > math.radians(.5):
                    raise ValueError('Moving peer differs from its checked start')
            if gripper_envelope and (sample.source != 'measured' or sample.enabled is not True
                                     or sample.overopen_rad != 0 or not 0 <= sample.stroke_mm <= 80):
                raise ValueError('Concurrent gripper motion requires healthy enabled peer feedback')
            self._start_watcher()
            self.gripper_envelope = gripper_envelope
            self.pose = sample
            self.fresh_at = sampled_at
            self.motion_started_at = time.monotonic()
            self.motion_active = True
            self.own_path, self.pair_path, self.coordinator = own_path, peer_path, coordinator
        return sample

    def _check_pair_sample(self, sample, path):
        if (sample.arm != self.pose.arm or sample.source != 'measured'
                or sample.enabled is not True or sample.overopen_rad != 0):
            raise ValueError('Moving peer requires healthy enabled feedback and calibrated gripper geometry')
        path.check(sample.joints_rad,sample.stroke_mm)

    def end_motion(self):
        with self.lock:
            if self.coordinator is not None:
                self.error = self._fault()
            self.motion_active = False
            self.gripper_envelope = False
            self.own_path = self.pair_path = self.coordinator = None

    def _accept_feedback(self, sample, sampled_at):
        with self.lock:
            if sampled_at < self.fresh_at or (self.motion_active and sampled_at < self.motion_started_at):
                return None
            fault = self._fault()
            if not fault and sample is not None:
                if self.pair_path is not None:
                    if time.monotonic() - sampled_at >= self.coordinator.watchdog:
                        fault = 'Moving peer observation expired before validation'
                    else:
                        try:
                            self._check_pair_sample(sample,self.pair_path)
                        except ValueError as exc:
                            fault = str(exc)
                elif self.motion_active and self.gripper_envelope and (
                        sample.source != 'measured' or sample.enabled is not True or sample.overopen_rad != 0
                        or not 0 <= sample.stroke_mm <= 80):
                    fault = 'Concurrent peer gripper feedback is unhealthy or outside its envelope'
                elif self.motion_active and (
                        max(abs(a-b) for a,b in zip(sample.joints_rad,self.pose.joints_rad)) > math.radians(.5)
                        or (not self.gripper_envelope and abs(sample.stroke_mm-self.pose.stroke_mm) > 2)):
                    fault = 'Peer moved during this arm motion'
                if not fault:
                    if not self.motion_active or self.pair_path is not None:
                        self.pose = sample
                    self.fresh_at = sampled_at
            if fault:
                # Fence subsequent writes under the same lock that checked this observation.
                self.error = fault
            return fault

    def _watch(self):
        while not self.stopped.wait(.1):
            sampled_at = time.monotonic()
            try:
                sample = self.read_feedback()
            except (OSError, PartialPeerFeedback):
                sample = None
            except (RuntimeError, ValueError) as exc:
                self._latch(str(exc))
                return
            fault = self._accept_feedback(sample,sampled_at)
            if fault:
                self._latch(fault)
                return

    def _latch(self, fault):
        with self.lock:
            self.error = fault
        print(f'{fault} Motion locked out. Support the arm before DISABLE.', file=sys.stderr, flush=True)
        if self.on_fault is not None:
            self.on_fault(fault)


class StationMotionLease(PeerMotionGuard):
    """Own one controller device and monitor the other arm via read-only CAN feedback."""

    def __init__(self, arm, assume_folded=False):
        import fcntl

        self.file = (Path.home() / f'.metal-station-{arm}.lock').open('a')
        try:
            try:
                fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError(f'Another {arm} controller holds its lease') from exc
            peer = other_arm(arm)
            self.angles = None if assume_folded else sdk_gripper_angles(
                Path.home() / 'metal-python-ros/metal_sdk/native/can_manager.h')
            super().__init__(peer, None if assume_folded else lambda: read_peer(peer,self.angles))
            print(f'Peer collision model: {peer} ({self.pose.source})', flush=True)
        except BaseException:
            self.file.close()
            raise

    def close(self):
        super().close()
        self.file.close()


def report_peer_fault(arm, current_monitor, audio, recording, message):
    # The motion lease is already faulted. Replace the last streamed target
    # with the current pose if the remaining arm still has valid enabled state.
    if current_monitor is not None and current_monitor.fault is None:
        try:
            pose = list(arm.GetJointPosition())
            if (list(arm.GetJointErrorCode()) == [1] * 7 and len(pose) == 7
                    and all(math.isfinite(q) for q in pose[:6])):
                current_monitor.command(arm.SetArmJointPosition, pose[:6], 1)
        except (RuntimeError, ValueError, OSError) as exc:
            print(f'Could not refresh the remaining arm hold: {exc}', flush=True)
    audio.fault(voice='peer_fault')
    recording.event('peer_fault: ' + message)
