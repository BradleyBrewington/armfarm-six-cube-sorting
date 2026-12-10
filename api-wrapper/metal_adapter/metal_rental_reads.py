"""Lease-bound reads of existing native recordings; no capture or hardware calls."""
import base64
from contextlib import closing
import hashlib
import hmac
import json
import math
from pathlib import Path
import re
import secrets
import sqlite3
import threading
import time


READ_OPERATIONS = frozenset(('telemetry', 'camera_frame', 'project_pixel'))
CAMERAS = {'left': ('overhead', 'wrist_left'), 'right': ('overhead', 'wrist_right')}
CAMERA_IDS = frozenset(('overhead', 'wrist_left', 'wrist_right'))
MAX_FRAME = 8 * 1024 * 1024
MAX_CHUNK = 32768
SAMPLE_FIELDS = frozenset(('source', 'sample_unix_time_second', 'age_seconds', 'fresh',
                           'motors', 'joints_rad', 'joints_deg', 'gripper', 'warnings'))
MOTOR_FIELDS = frozenset(('id', 'name', 'connected', 'position_rad', 'velocity_rad_s', 'current_a',
    'current_source', 'temperature_c', 'status', 'faults', 'age_seconds', 'received_unix_time_second', 'raw_reply_hex'))
SDK_UNITS = dict(joint_position_radian='rad', joint_velocity_radian_per_second='rad/s',
    gripper_stroke_mm='mm', gripper_velocity_sdk='sdk_native_units', joint_effort_sdk='sdk_native_units',
    motor_current_sdk='sdk_native_units', rotor_temperature_celsius='degC', motor_status='status_code',
    can_rx_packets='packets', can_rx_activity_recent='boolean')


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def validate_read_request(request):
    operation = request.get('operation')
    fields = {'operation', 'arm', 'request_id', '_rental'}
    if operation == 'telemetry':
        fields.add('view')
        if not isinstance(request.get('view', 'full'), str) or request.get('view', 'full') not in ('simple', 'full'):
            raise ValueError('Unknown telemetry view')
    elif operation == 'camera_frame':
        fields.update(('camera_id', 'frame_id', 'offset', 'length'))
        if not isinstance(request.get('camera_id'), str) or request['camera_id'] not in CAMERA_IDS:
            raise ValueError('Unknown camera ID')
        offset, length, token = request.get('offset', 0), request.get('length', MAX_CHUNK), request.get('frame_id')
        if type(offset) is not int or not 0 <= offset <= MAX_FRAME or type(length) is not int or not 1 <= length <= MAX_CHUNK:
            raise ValueError('Invalid bounded frame chunk')
        if 'frame_id' in request:
            if not isinstance(token, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,2048}', token):
                raise ValueError('Invalid opaque frame ID')
        elif offset != 0: raise ValueError('A frame ID is required for nonzero offset')
    elif operation=='project_pixel':
        fields.update(('camera_id','frame_id','pixel','height_mm'))
        if (request.get('camera_id')!='overhead' or type(request.get('frame_id')) is not str
                or re.fullmatch(r'[A-Za-z0-9_-]{1,2048}',request['frame_id']) is None
                or type(request.get('pixel')) is not list or len(request['pixel'])!=2
                or not all(finite(v) and 0<=v<8192 for v in request['pixel'])
                or not finite(request.get('height_mm')) or not 0<=request['height_mm']<=500):
            raise ValueError('A bound overhead frame, bounded pixel and explicit height plane are required')
    else: raise ValueError('Unknown recorded read operation')
    if set(request) - fields: raise ValueError('Unknown or protected read fields')


def camera_capabilities(arm):
    return [dict(id=camera, format='image/jpeg', timestamp_basis='HTTP request/receipt; exposure unavailable')
            for camera in CAMERAS[arm]]


def _sdk_fields(row):
    fields, valid = {}, True
    vector_sizes = dict(joint_position_radian=6, joint_velocity_radian_per_second=6,
                        joint_effort_sdk=7, motor_current_sdk=7, rotor_temperature_celsius=7, motor_status=7)
    for key in SDK_UNITS:
        value = row.get('can_fresh_boolean') if key == 'can_rx_activity_recent' else row.get(key)
        if key in vector_sizes:
            good = (type(value) is list and len(value) == vector_sizes[key]
                    and all(finite(item) for item in value)
                    and (key != 'motor_status' or all(type(item) is int for item in value)))
        elif key == 'can_rx_packets': good = type(value) is int and value >= 0
        elif key == 'can_rx_activity_recent': good = type(value) is bool
        else: good = finite(value)
        fields[key] = value if good else None
        valid = valid and good
    return fields, valid


class NativeReads:
    """Callbacks are trusted broker code; paths/decoders never come from clients."""
    def __init__(self, *, clock=time.time, monotonic=time.monotonic, secret=None):
        self.clock, self.monotonic = clock, monotonic
        self.secret = secrets.token_bytes(32) if secret is None else secret
        self.cutoffs, self.lock = {}, threading.Lock()

    def _common(self, expected, recording=None):
        return dict(schema_version=1, source='native_recording', os_boot_id=expected['os_boot_id'],
            source_revision=expected['source_revision'], sdk_header_sha256=expected['feedback_source_sha256']['sdk_header'],
            recording_session_id=None if recording is None else recording['row']['recording_session_id'], available=recording is not None)

    @staticmethod
    def _identity(recording):
        row = recording['row']
        return dict(recording=row['recording_session_id'], worker_pid=row['worker_pid'], worker_starttime=row['worker_starttime'],
                    boot_id=row['os_boot_id'], source_revision=row['source_revision'],
                    sdk_header=row['feedback_source_sha256']['sdk_header'])

    def _recheck(self, recording, load, guard):
        guard()
        current = load()
        if current is None or self._identity(current) != self._identity(recording):
            raise ValueError('Current native recording changed during read')
        guard()

    def handle(self, request, context, *, expected, load, guard, qualify, projector=None):
        validate_read_request(request)
        guard()
        if request['operation'] == 'telemetry':
            return self._telemetry(request, expected, load, guard, qualify)
        return self._camera(request, context, expected, load, guard, projector)

    def _telemetry(self, request, expected, load, guard, qualify):
        recording = load()
        result = dict(self._common(expected, recording), view=request.get('view', 'full'),
                      qualified_feedback=dict(valid=False, sample=None))
        if recording is not None:
            try:
                sample = qualify(recording)
                sample = {key: value for key, value in sample.items() if key in SAMPLE_FIELDS}
                sample['motors'] = [{key: value for key, value in motor.items() if key in MOTOR_FIELDS} for motor in sample['motors']]
                result['qualified_feedback'] = dict(valid=True, sample=sample)
            except (ValueError, KeyError, TypeError, OSError, IndexError):
                pass
        if result['view'] == 'full':
            row = {} if recording is None else recording['row']
            raw = []
            records = row.get('motor_feedback_raw', [])
            records = records[:7] if type(records) is list else []
            seen, invalid = set(), False
            for motor in records:
                if (type(motor) is dict and type(motor.get('id')) is int and motor['id'] in range(1, 8)
                        and motor['id'] not in seen
                        and finite(motor.get('received_unix_time_second'))
                        and isinstance(motor.get('raw_reply_hex'), str) and re.fullmatch('[0-9a-f]{16}', motor['raw_reply_hex'])):
                    raw.append(dict(id=motor['id'], raw_reply_hex=motor['raw_reply_hex'],
                        received_unix_time_second=motor['received_unix_time_second'],
                        age_seconds=self.clock() - motor['received_unix_time_second']))
                    seen.add(motor['id'])
                else: invalid = True
            normalization = row.get('motor_feedback')
            normalized = (type(normalization) is dict and normalization.get('schema_version') == 1
                          and normalization.get('source') == 'native_motor_feedback' and not invalid)
            result['raw_feedback'] = dict(motors=raw, normalization_valid=normalized,
                normalization_error=None if normalized else 'native_normalization_unavailable')
            fields, valid = _sdk_fields(row)
            sdk_available = row.get('sdk_cache_available') is True and valid
            result['sdk_cache'] = dict(available=sdk_available,
                error=None if sdk_available else 'sdk_unavailable',
                retrieved_unix_time_second=row.get('sample_unix_time_second') if finite(row.get('sample_unix_time_second')) else None,
                retrieved_monotonic_time_second=row.get('sample_monotonic_time_second') if finite(row.get('sample_monotonic_time_second')) else None, measurement_time_known=False,
                timestamp_basis='SDK poll start monotonic; poll completion wallclock; measurement time unavailable',
                fields=fields, units=dict(SDK_UNITS))
        if recording is not None: self._recheck(recording, load, guard)
        else: guard()
        sample = result['qualified_feedback']['sample']
        if sample is not None:
            age = self.clock() - sample['sample_unix_time_second']
            if not finite(age) or not 0 <= age <= .5:
                result['qualified_feedback'] = dict(valid=False, sample=None)
            else:
                sample['age_seconds'] = age
                for motor in sample['motors']:
                    age = self.clock() - motor['received_unix_time_second']
                    if not finite(age) or not 0 <= age <= .5:
                        result['qualified_feedback'] = dict(valid=False, sample=None)
                        break
                    motor['age_seconds'] = age
        if len(_json(result)) > 60000: raise ValueError('Recorded telemetry exceeds its response budget')
        return result

    def _token(self, value):
        data = _json(value)
        return base64.urlsafe_b64encode(data + hmac.digest(self.secret, data, 'sha256')).decode().rstrip('=')

    def _untoken(self, token):
        raw = base64.b64decode(token + '=' * (-len(token) % 4), altchars=b'-_', validate=True)
        if len(raw) <= 32: raise ValueError('Invalid frame ID')
        data, signature = raw[:-32], raw[-32:]
        if not hmac.compare_digest(signature, hmac.digest(self.secret, data, 'sha256')):
            raise ValueError('Frame ID does not belong to this broker')
        return json.loads(data)

    def _camera(self, request, context, expected, load, guard, projector=None):
        arm, camera = request['arm'], request['camera_id']
        owner = _json(context)
        with self.lock:
            guard()  # An old delayed read must not replace a successor's cutoff.
            if self.cutoffs.get(arm, (None,))[0] != owner:
                self.cutoffs[arm] = owner, self.monotonic()
            cutoff = self.cutoffs[arm][1]
        result = dict(self._common(expected), camera_id=camera, exposure_time_known=False)
        if camera not in CAMERAS[arm]: guard(); return result
        recording = load()
        if recording is None: guard(); return result
        result.update(self._common(expected, recording), available=False)
        binding = dict(version=1, arm=arm, lease=context, identity=self._identity(recording), camera=camera, cutoff=cutoff)
        token = request.get('frame_id')
        claimed = self._untoken(token) if token is not None else None
        if claimed is not None:
            if type(claimed) is not dict or {key: claimed.get(key) for key in binding} != binding:
                raise ValueError('Frame ID does not belong to this current lease/recording')
        with closing(sqlite3.connect(Path(recording['path']).resolve().as_uri() + '?mode=ro', uri=True, timeout=.2)) as db:
            if claimed is None:
                row = db.execute('SELECT id,request_monotonic_s,receive_monotonic_s,receive_unix_s,length(jpeg) '
                    'FROM frames WHERE camera=? AND request_monotonic_s>=? ORDER BY receive_monotonic_s DESC,id DESC LIMIT 1', (camera, cutoff)).fetchone()
            else:
                if type(claimed.get('row')) is not int: raise ValueError('Invalid frame row')
                row = db.execute('SELECT id,request_monotonic_s,receive_monotonic_s,receive_unix_s,length(jpeg) '
                    'FROM frames WHERE camera=? AND id=? AND request_monotonic_s>=?', (camera, claimed['row'], cutoff)).fetchone()
            if row is None:
                self._recheck(recording, load, guard)
                return result
            ident, started, received, wall, size = row
            if (type(size) is not int or not 4 <= size <= MAX_FRAME or not all(map(finite, (started, received, wall)))
                    or not cutoff <= started <= received <= self.monotonic() or wall > self.clock()):
                raise ValueError('Invalid cached frame timing or size')
            # Hash the exact cached blob once per metadata request. Chunk reads
            # use SQLite substr to avoid copying an 8MiB image for every chunk.
            if claimed is None or request['operation']=='project_pixel':
                image = db.execute('SELECT jpeg FROM frames WHERE id=? AND camera=?', (ident, camera)).fetchone()[0]
                if type(image) is not bytes or not image.startswith(b'\xff\xd8') or not image.endswith(b'\xff\xd9'):
                    raise ValueError('Cached frame is not an unmodified complete JPEG')
                digest = hashlib.sha256(image).hexdigest()
                if claimed is not None and (claimed.get('sha256')!=digest or claimed.get('size')!=size):
                    raise ValueError('Projection frame content changed')
                token = self._token(dict(binding, row=ident, sha256=digest, size=size))
            else:
                digest = claimed.get('sha256')
                if claimed.get('size') != size or not isinstance(digest, str) or not re.fullmatch('[0-9a-f]{64}', digest):
                    raise ValueError('Cached frame identity changed')
            offset, length = request.get('offset', 0), request.get('length', MAX_CHUNK)
            if offset > size: raise ValueError('Chunk offset exceeds cached frame')
            chunk = db.execute('SELECT substr(jpeg,?,?) FROM frames WHERE id=? AND camera=?', (offset + 1, length, ident, camera)).fetchone()[0]
        self._recheck(recording, load, guard)
        result.update(available=True, frame_id=token, offset=offset, length=len(chunk), total_bytes=size,
            sha256=digest, data_base64=base64.b64encode(chunk).decode(), request_monotonic_s=started,
            receive_monotonic_s=received, receive_unix_s=wall)
        if request['operation']=='project_pixel':
            if not callable(projector) or not 0<=self.clock()-wall<=10:
                raise ValueError('Fresh bound frame and saved camera calibration required')
            projected=projector(image,request['pixel'],request['height_mm'])
            self._recheck(recording,load,guard)
            result={key:value for key,value in result.items() if key not in ('data_base64','offset','length','total_bytes')}
            result.update(projected)
        if len(_json(result)) > 60000: raise ValueError('Frame chunk exceeds its response budget')
        return result
