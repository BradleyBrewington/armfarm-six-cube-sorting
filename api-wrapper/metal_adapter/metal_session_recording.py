"""Controller-owned MMMA telemetry plus timestamped camera evidence."""

from collections import deque
import json
import math
import hashlib
import os
import re
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from metal_evidence import Evidence
from metal_peer_state import closed_gripper_lookup_angle


CAMERAS = [
    dict(id='overhead', name='Overhead', url='http://127.0.0.1:8081', frame_path='/frame'),
    dict(id='wrist_left', name='Left wrist', url='http://127.0.0.1:8082', frame_path='/frame'),
    dict(id='wrist_right', name='Right wrist', url='http://127.0.0.1:8083', frame_path='/frame'),
]


def recording_cameras(arm):
    """Fixed owner capture policy; independent from customer camera entitlement."""
    if arm not in ('left', 'right'): raise ValueError('Unknown fixed recording side')
    allowed = {'overhead', 'wrist_right'}
    return [dict(camera) for camera in CAMERAS if arm == 'left' or camera['id'] in allowed]


def feedback_source_hashes():
    """Hash owner-installed decoder/calibration only; never import or query CAN."""
    decoder=Path(__file__).resolve().parents[2]/'monitor/metal_can.py'
    header=Path.home()/'metal-python-ros/metal_sdk/native/can_manager.h'
    return dict(decoder=hashlib.sha256(decoder.read_bytes().replace(b'\r\n',b'\n')).hexdigest(),
                sdk_header=hashlib.sha256(header.read_bytes()).hexdigest())


def installed_source_revision():
    """Read matching installed receipt/release identity without hardware access."""
    root=Path(__file__).resolve().parents[2]
    meta_path=root/'.emma-release/release.json'
    receipt_path=Path.home()/'armfarm/updates/installed.json'
    for path in (meta_path,receipt_path):
        if path.is_symlink() or path.stat().st_size>1024*1024:
            raise ValueError('Unsafe installed revision metadata')
    metadata=json.loads(meta_path.read_text())
    receipt=json.loads(receipt_path.read_text())
    source=metadata.get('source')
    if (not isinstance(source,str) or not re.fullmatch(r'[0-9a-f]{40}',source)
            or receipt.get('source')!=source or receipt.get('path')!=str(root)
            or receipt.get('number')!=metadata.get('number')):
        raise ValueError('Installed release revision differs from its owner receipt')
    return source


def worker_starttime():
    """Linux process-start ticks fence PID reuse independently of wall time."""
    value=Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()[19]
    if not value.isdigit():
        raise ValueError('Invalid native worker process identity')
    return value


def normalize_motor_feedback(bus,replies,angles,decoder,boot_id,*,now,monotonic):
    """Normalize one atomic copy of seven already received native CAN frames."""
    if (bus not in ('can0','can1') or type(replies) is not dict or set(replies)!=set(range(1,8))
            or any(type(key) is not int for key in replies)
            or len(angles)!=81 or any(not math.isfinite(v) for v in angles)
            or any(a>=b for a,b in zip(angles,angles[1:]))
            or not math.isfinite(now) or not math.isfinite(monotonic)):
        raise ValueError('Incomplete native feedback snapshot')
    if not isinstance(boot_id,str) or str(uuid.UUID(boot_id))!=boot_id:
        raise ValueError('Native feedback requires its exact OS boot')
    motors=[]
    for motor in range(1,8):
        received,raw=replies[motor]
        if (type(received) not in (int,float) or not math.isfinite(received)
                or not 0<=now-received<=.5 or type(raw) is not bytes or len(raw)!=8
                or raw[0]&15!=motor):
            raise ValueError('Missing, stale or future individual motor feedback')
        decoded=decoder(bus,0x10+motor,raw)
        if (type(decoded) is not dict or decoded.get('id')!=motor or decoded.get('status') not in (0,1)
                or decoded.get('faults')!=[] or decoded.get('connected') is not True):
            raise ValueError('Invalid native motor feedback')
        position=(int.from_bytes(raw[1:3],'big')/65535*2-1)*6.28
        velocity=(((raw[3]<<4)|(raw[4]>>4))/4095*2-1)*(10 if motor<=4 else 30)
        decoded=dict(decoded,position_rad=position,velocity_rad_s=velocity,age_seconds=now-received,
                     received_unix_time_second=received,raw_reply_hex=raw.hex())
        if any(type(decoded.get(key)) not in (int,float) or not math.isfinite(decoded[key])
               for key in ('position_rad','velocity_rad_s','current_a','temperature_c')):
            raise ValueError('Nonfinite normalized feedback')
        motors.append(decoded)
    if len({m['status'] for m in motors})!=1:
        raise ValueError('Mixed motor enable state')
    # Keep position_rad/raw_reply_hex untouched. Allow bounded endpoint
    # overshoots matching bounded_gripper_stroke and clamp only the table lookup.
    angle=closed_gripper_lookup_angle(motors[6]['position_rad'], angles)
    if not -.055<=angle<=angles[-1]+.5:
        raise ValueError('Measured gripper angle is outside calibrated feedback range')
    clamped_angle=min(angles[-1],max(angles[0],angle))
    stroke=float(min(range(81),key=lambda index:abs(angles[index]-clamped_angle)))
    return dict(schema_version=1,source='native_motor_feedback',boot_id=boot_id,
                sample_unix_time_second=min(m['received_unix_time_second'] for m in motors),
                sample_monotonic_time_second=monotonic,motors=motors,
                joints_rad=[m['position_rad'] for m in motors[:6]],
                joints_deg=[math.degrees(m['position_rad']) for m in motors[:6]],
                gripper=dict(opening=stroke/80,stroke_mm=stroke,position_rad=motors[6]['position_rad'],
                             velocity_rad_s=motors[6]['velocity_rad_s']))


class MetalSessionRecorder:
    """Read cached SDK feedback; never opens CAN or sends motor commands."""

    def __init__(self, arm, bus, root=None, profile='stock', cameras=CAMERAS,
                 sample_period_s=.1,feedback_provider=None,feedback_decoder=None,gripper_angles=None,
                 adapter_source_sha256=None,feedback_source_sha256=None,source_revision=None):
        self.arm = arm
        self.bus = bus
        self.profile = profile
        self.sample_period_s = sample_period_s
        self.root = Path(root or Path.home() / 'metal-recordings').resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + uuid.uuid4().hex[:8]
        self.cameras = [dict(camera) for camera in cameras]
        self.stop_event = threading.Event()
        self.lock = threading.RLock()
        self.stage = 'disabled'
        self.last_command = None
        self.error = None
        self.target_condition = threading.Condition(self.lock)
        self.target_flush_lock = threading.RLock()
        self.shutdown_lock = threading.Lock()
        self.target_accepting = True
        self.target_shutdown_complete = False
        self.target_started = 0
        self.target_finished = 0
        self.target_in_flight = set()
        self.trace_opened_monotonic_s = time.monotonic()
        self.trace_closed_monotonic_s = None
        self.os_boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.target_queue = deque()
        self.target_sequence = 0
        self.target_closed = False
        self.target_dropped = 0
        self.target_write_errors = 0
        self.target_last_error = None
        self.target_persisted_status = None
        self.feedback_provider=feedback_provider
        self.feedback_decoder=feedback_decoder
        self.gripper_angles=gripper_angles
        self.provenance=dict(worker_pid=os.getpid(),worker_starttime=worker_starttime(),
            os_boot_id=self.os_boot_id,
            recording_session_id=self.id,adapter_source_sha256=dict(adapter_source_sha256 or {}),
            feedback_source_sha256=dict(feedback_source_sha256 or {}),source_revision=source_revision)
        self.evidence = Evidence(self.root, self.id, dict(
            arm=dict(id='maker_mods_metal', bus=bus, profile=profile),
            cameras=self.cameras,
            joints=[f'J{i}' for i in range(1, 7)] + ['gripper'],
            **self.provenance,
        ))
        self.evidence.start(self.cameras)
        self.thread = threading.Thread(target=self._sample_loop, name='metal-session-telemetry', daemon=True)
        self.thread.start()
        self.event('session_started')

    @property
    def path(self):
        return self.evidence.path

    def set_stage(self, stage):
        with self.lock:
            self.stage = stage

    def event(self, description):
        now = time.monotonic()
        wall = time.time()
        with self.evidence.lock:
            if self.evidence.stop_event.is_set() is True:return
            self.evidence.db.execute('INSERT INTO events VALUES (?,?,?,?)',
                                     (now, wall, None, description))
            self.evidence.db.commit()
        with self.lock:
            self.last_command = description

    def diagnostic_event(self, description):
        """One bounded owner diagnostic; never amplify it into periodic telemetry."""
        if type(description) is not str or len(description.encode('utf-8')) > 4 * 1024 * 1024:
            raise ValueError('Owner diagnostic event exceeds its 4 MiB bound')
        now, wall = time.monotonic(), time.time()
        with self.evidence.lock:
            if self.evidence.stop_event.is_set() is True:
                return False
            self.evidence.db.execute('INSERT INTO events VALUES (?,?,?,?)',
                                     (now, wall, None, description))
            self.evidence.db.commit()
        return True

    def begin_arm_target(self):
        """Reserve an SDK producer before its call; no disk or SDK operations."""
        with self.target_condition:
            if not self.target_accepting:
                raise RuntimeError('Arm target producer is closed')
            self.target_started += 1
            token = self.target_started
            self.target_in_flight.add(token)
            return token

    def finish_arm_target(self, token, target, started, finished, error=None):
        """Retire even a failed trace before shutdown may declare completeness."""
        with self.target_condition:
            if token not in self.target_in_flight:
                raise ValueError('Unknown or already finished arm target')
            try:
                if self.target_shutdown_complete:
                    # A timed-out close already persisted in_flight>0/closed:false.
                    self.target_dropped += 1
                else:
                    self._record_arm_target(target, started, finished, error)
            except Exception as exc:
                self.target_trace_failed(exc)
            finally:
                self.target_finished += 1
                self.target_in_flight.remove(token)
                self.target_condition.notify_all()

    def _record_arm_target(self, target, started, finished, error=None):
        """Memory only on the command path; the recorder thread owns disk writes."""
        values = [float(v) for v in target]
        if (len(values) != 6 or not all(map(math.isfinite, values))
                or not all(map(math.isfinite, (started, finished))) or finished < started):
            raise ValueError('Invalid arm target trace')
        with self.lock:
            self.target_sequence += 1
            record = dict(kind='arm_target_submission', schema_version=1,
                sequence=self.target_sequence, bus=self.bus, control_stage=self.stage,
                recording_session_id=self.id, os_boot_id=self.os_boot_id,
                sdk_call_started_monotonic_s=started,
                sdk_call_finished_monotonic_s=finished,
                joint_target_radian=values, outcome='raised' if error is not None else 'returned',
                error=None if error is None else str(error)[:256],
                semantics='SDK call outcome only; hardware acceptance and feedback lag are not proven.')
            if len(self.target_queue) >= 2048:
                self.target_queue.popleft()
                self.target_dropped += 1
            self.target_queue.append((finished, time.time(), None, json.dumps(record, allow_nan=False)))

    def arm_target_trace_status(self):
        with self.lock:
            return dict(schema_version=1, closed=self.target_closed, last_sequence=self.target_sequence,
                        recording_session_id=self.id, os_boot_id=self.os_boot_id, bus=self.bus,
                        producer_closed=not self.target_accepting,
                        started=self.target_started, finished=self.target_finished,
                        in_flight=len(self.target_in_flight),
                        trace_opened_monotonic_s=self.trace_opened_monotonic_s,
                        trace_closed_monotonic_s=self.trace_closed_monotonic_s,
                        dropped=self.target_dropped, write_errors=self.target_write_errors,
                        pending=len(self.target_queue), last_error=self.target_last_error)

    def target_trace_failed(self, error):
        with self.lock:
            self.target_write_errors += 1
            self.target_last_error = str(error)[:256]

    def _flush_arm_targets(self):
        with self.target_flush_lock:
            if self.target_shutdown_complete:
                return False
            with self.lock:
                batch = list(self.target_queue)
                self.target_queue.clear()
                status = self.arm_target_trace_status()
            if not batch and status == self.target_persisted_status:
                return True
            try:
                with self.evidence.lock:
                    try:
                        self.evidence.db.executemany('INSERT INTO events VALUES (?,?,?,?)', batch)
                        self.evidence.db.execute('INSERT OR REPLACE INTO metadata VALUES (?,?)',
                            ('arm_target_trace', json.dumps(status)))
                        self.evidence.db.commit()
                        self.target_persisted_status = status
                    except Exception:
                        self.evidence.db.rollback()
                        raise
                return True
            except Exception as exc:
                with self.lock:
                    self.target_dropped += len(batch)
                    self.target_closed = False
                    self.trace_closed_monotonic_s = None
                self.target_trace_failed(exc)
                # A failed final transaction must not leave a complete marker.
                try:
                    with self.evidence.lock:
                        failed_status = self.arm_target_trace_status()
                        self.evidence.db.execute('INSERT OR REPLACE INTO metadata VALUES (?,?)',
                            ('arm_target_trace', json.dumps(failed_status)))
                        self.evidence.db.commit()
                        self.target_persisted_status = failed_status
                except Exception:
                    pass
                return False

    def _sample_row(self, rx, recent_rx):
        """Retain raw diagnostics independently of SDK cache availability."""
        replies, raw, raw_invalid, normalization, feedback_error = {}, [], [], None, None
        if self.feedback_provider is not None:
            try:
                replies = self.feedback_provider()
                if type(replies) is not dict: raise ValueError('Invalid receiver cache')
                for motor, (received, payload) in sorted(replies.items()):
                    if (type(motor) is int and motor in range(1, 8) and type(payload) is bytes and len(payload) == 8
                            and type(received) in (int, float) and math.isfinite(received)):
                        raw.append(dict(id=motor, received_unix_time_second=received, raw_reply_hex=payload.hex()))
                    elif type(motor) is int and motor in range(1, 8) and type(payload) is bytes and len(payload) == 8:
                        raw_invalid.append(dict(id=motor, raw_reply_hex=payload.hex(),
                                                received_timestamp_repr=repr(received)[:128]))
                normalization = normalize_motor_feedback(self.bus, replies, self.gripper_angles,
                    self.feedback_decoder, self.provenance['os_boot_id'], now=time.time(), monotonic=time.monotonic())
            except Exception as exc:
                # Raw partial, faulty, stale or over-open packets remain useful
                # owner evidence even when none qualifies for motion readiness.
                normalization = None
                feedback_error = (type(exc).__name__ + ': ' + str(exc))[:512]
        sdk_started = time.monotonic()
        vectors, errors = {}, {}
        for field, method in (('positions', 'GetJointPosition'), ('velocities', 'GetJointVelocity'),
                ('effort', 'GetJointEffort'), ('current', 'GetMotorCurrent'),
                ('temperature', 'GetRotorTemperature'), ('status', 'GetJointErrorCode')):
            try:
                values = list(getattr(self.arm, method)())
                if (len(values) != 7 or any(type(value) not in (int, float) or not math.isfinite(value) for value in values)
                        or field == 'status' and any(type(value) is not int for value in values)):
                    raise ValueError('Invalid seven-motor SDK cache vector')
                vectors[field] = values
            except Exception as exc:
                vectors[field] = None
                errors[method] = (type(exc).__name__ + ': ' + str(exc))[:512]
        with self.lock:
            stage, command = self.stage, self.last_command
        def vector(name): return vectors[name]
        def first_six(name): return None if vector(name) is None else vector(name)[:6]
        def gripper(name): return None if vector(name) is None else vector(name)[6]
        row = dict(schema_version=1, sample_monotonic_time_second=sdk_started,
            sample_unix_time_second=time.time(), recording_session_id=self.id, bus=self.bus, profile=self.profile,
            can_rx_packets=rx, can_fresh_boolean=recent_rx, control_stage=stage, last_command=command,
            joint_position_radian=first_six('positions'), gripper_stroke_mm=gripper('positions'),
            joint_velocity_radian_per_second=first_six('velocities'), gripper_velocity_sdk=gripper('velocities'),
            joint_effort_sdk=vector('effort'), motor_current_sdk=vector('current'),
            rotor_temperature_celsius=vector('temperature'), motor_status=vector('status'),
            sdk_cache_available=not errors, sdk_cache_error_detail=errors,
            motor_feedback_raw=raw, motor_feedback_raw_invalid=raw_invalid,
            motor_feedback_error_detail=feedback_error, motor_feedback=normalization)
        row.update(self.provenance)
        return row

    def _sample_loop(self):
        last_rx = None
        last_rx_change = None
        rx_path = Path('/sys/class/net') / self.bus / 'statistics/rx_packets'
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                try: rx = int(rx_path.read_text())
                except (OSError, ValueError): rx = None
                if last_rx is not None and rx is not None and rx > last_rx:
                    last_rx_change = started
                last_rx = rx
                row = self._sample_row(rx, last_rx_change is not None and started - last_rx_change <= .5)
                self.evidence.telemetry(row)
                self.error = None
            except Exception as exc:
                message = str(exc)
                if message != self.error:
                    self.error = message
                    try:self.event('telemetry_error: ' + message)
                    except Exception:pass
            self._flush_arm_targets()
            self.stop_event.wait(max(0, self.sample_period_s-(time.monotonic()-started)))

    def stop(self, target_timeout_s=2):
        if not math.isfinite(target_timeout_s) or target_timeout_s < 0:
            raise ValueError('Invalid target shutdown timeout')
        with self.shutdown_lock:
            if self.target_shutdown_complete:
                return
            # Fence new SDK calls before waiting for admitted calls and flushing.
            with self.target_condition:
                self.target_accepting = False
                deadline = time.monotonic() + target_timeout_s
                while self.target_in_flight:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    self.target_condition.wait(remaining)
            try:self.event('session_stopped')
            except Exception:pass
            self.stop_event.set()
            self.thread.join(timeout=2)
            with self.target_flush_lock:
                with self.lock:
                    self.target_closed = not self.thread.is_alive() and not self.target_in_flight
                    self.trace_closed_monotonic_s = time.monotonic() if self.target_closed else None
                self._flush_arm_targets()
                # No late producer or sampler may write after Evidence closes.
                self.target_shutdown_complete = True
                self.evidence.stop()
