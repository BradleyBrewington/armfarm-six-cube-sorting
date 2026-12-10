"""Offline lease-bound cached data reads; no HTTP, capture, CAN or SDK setup."""
import base64
import copy
from contextlib import closing
import hashlib
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_rental_reads import NativeReads, validate_read_request, camera_capabilities, SDK_UNITS


class RecordedReadTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'current.sqlite3'
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute('CREATE TABLE frames(id INTEGER PRIMARY KEY,camera TEXT,request_monotonic_s REAL,receive_monotonic_s REAL,receive_unix_s REAL,jpeg BLOB)')
        self.wall, self.mono = 1000., 2000.
        self.reader = NativeReads(clock=lambda: self.wall, monotonic=lambda: self.mono, secret=b'k' * 32)
        self.expected = dict(os_boot_id='11111111-1111-4111-8111-111111111111', source_revision='a' * 40,
                             feedback_source_sha256=dict(decoder='b' * 64, sdk_header='c' * 64))
        self.context = dict(session_id='alice', generation='g1', profile_generation=9, boot_id=self.expected['os_boot_id'])
        self.row = dict(recording_session_id='current', worker_pid=123, worker_starttime='12345',
                       os_boot_id=self.expected['os_boot_id'], source_revision='a' * 40,
                       feedback_source_sha256=self.expected['feedback_source_sha256'],
                       sample_unix_time_second=999.9, sample_monotonic_time_second=1999.9,
                       motor_feedback_raw=[dict(id=1, raw_reply_hex='110000000000001e', received_unix_time_second=999.99)],
                       motor_feedback=None, sdk_cache_available=True,
                       joint_position_radian=[0.] * 6, joint_velocity_radian_per_second=[0.] * 6,
                       gripper_stroke_mm=75., gripper_velocity_sdk=0., joint_effort_sdk=[0.] * 7,
                       motor_current_sdk=[0.] * 7, rotor_temperature_celsius=[30.] * 7, motor_status=[1] * 7,
                       can_rx_packets=42, can_fresh_boolean=True, last_command='/private/owner/path must not escape')
        self.recording = dict(path=self.path, row=self.row)
        self.load = Mock(side_effect=lambda: self.recording)
        self.guard = Mock()
        self.qualify = Mock(side_effect=ValueError('partial/fault native data'))
        self.image = b'\xff\xd8' + bytes(range(256)) * 300 + b'\xff\xd9'

    def request(self, operation='telemetry', **fields):
        request = dict(operation=operation, arm='left', request_id='r', **fields)
        return self.reader.handle(request, self.context, expected=self.expected,
                                  load=self.load, guard=self.guard, qualify=self.qualify)

    def frame(self, request=2000.1, received=2000.2, wall=1000.2, camera='overhead', image=None):
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute('INSERT INTO frames(camera,request_monotonic_s,receive_monotonic_s,receive_unix_s,jpeg) VALUES (?,?,?,?,?)',
                       (camera, request, received, wall, self.image if image is None else image))

    def available_frame(self):
        self.assertFalse(self.request('camera_frame', camera_id='overhead')['available'])
        self.frame(); self.mono, self.wall = 2000.3, 1000.3
        return self.request('camera_frame', camera_id='overhead')

    def test_full_returns_all_retained_partial_raw_and_honest_cache_without_private_metadata(self):
        result = self.request()
        self.assertTrue(result['available'])
        self.assertFalse(result['qualified_feedback']['valid'])
        self.assertEqual(len(result['raw_feedback']['motors']), 1)
        self.assertEqual(result['sdk_cache']['units'], SDK_UNITS)
        self.assertFalse(result['sdk_cache']['measurement_time_known'])
        self.assertEqual(result['sdk_cache']['fields']['motor_status'], [1] * 7)
        self.assertNotIn('last_command', json.dumps(result))
        self.assertNotIn('/private', json.dumps(result))
        self.assertEqual(self.load.call_count, 2)

    def test_simple_and_no_current_worker_are_explicitly_unavailable(self):
        self.load.side_effect = lambda: None
        result = self.request(view='simple')
        self.assertFalse(result['available'])
        self.assertIsNone(result['recording_session_id'])
        self.assertNotIn('raw_feedback', result)
        self.assertNotIn('sdk_cache', result)
        self.assertEqual(result['source_revision'], self.expected['source_revision'])

    def test_bad_sdk_shapes_nonfinite_and_raw_timestamps_are_sanitized_not_borrowed(self):
        self.row['joint_position_radian'] = [float('nan')] * 6
        self.row['motor_current_sdk'] = ['/secret/path'] * 7
        self.row['motor_feedback_raw'][0]['received_unix_time_second'] = float('inf')
        self.row['sample_unix_time_second'] = float('nan')
        result = self.request()
        self.assertIsNone(result['sdk_cache']['fields']['joint_position_radian'])
        self.assertIsNone(result['sdk_cache']['fields']['motor_current_sdk'])
        self.assertFalse(result['sdk_cache']['available'])
        self.assertEqual(result['raw_feedback']['motors'], [])
        self.assertIsNone(result['sdk_cache']['retrieved_unix_time_second'])
        self.assertFalse(result['qualified_feedback']['valid'])
        json.dumps(result, allow_nan=False)

    def test_backward_clock_jump_invalidates_any_newer_motor_without_sdk_fallback(self):
        self.wall = 1000.2
        self.qualify.side_effect = None
        self.qualify.return_value = dict(source='native_motor_feedback', fresh=True,
            sample_unix_time_second=999.8, age_seconds=.4,
            motors=[dict(id=1, received_unix_time_second=999.8), dict(id=2, received_unix_time_second=1000.1)])
        calls = []
        def load():
            calls.append(True)
            if len(calls) == 2: self.wall = 1000.
            return self.recording
        self.load.side_effect = load
        result = self.request()
        self.assertTrue(result['available'])
        self.assertEqual(result['qualified_feedback'], dict(valid=False, sample=None))
        self.assertTrue(result['sdk_cache']['available'])

    def test_frame_chunks_are_exact_original_jpeg_with_bounded_envelopes_and_hash(self):
        first = self.available_frame()
        self.assertTrue(first['available'])
        self.assertRegex(first['frame_id'], r'^[A-Za-z0-9_-]{1,2048}$')
        self.assertEqual(first['total_bytes'], len(self.image))
        self.assertEqual(first['sha256'], hashlib.sha256(self.image).hexdigest())
        chunks = [base64.b64decode(first['data_base64'])]
        offset = first['length']
        while offset < first['total_bytes']:
            packet = self.request('camera_frame', camera_id='overhead', frame_id=first['frame_id'], offset=offset)
            self.assertLess(len(json.dumps(packet).encode()), 65536)
            chunks.append(base64.b64decode(packet['data_base64'])); offset += packet['length']
        self.assertEqual(b''.join(chunks), self.image)
        self.assertFalse(first['exposure_time_known'])
        token = base64.urlsafe_b64decode(first['frame_id'] + '=' * (-len(first['frame_id']) % 4))[:-32]
        self.assertNotIn(str(self.path).encode(), token)
        self.assertNotIn(b'http', token)

    def test_first_request_cutoff_excludes_old_and_pre_cutoff_inflight_http_images(self):
        self.frame(request=1999.8, received=1999.9, wall=999.9)
        self.assertFalse(self.request('camera_frame', camera_id='overhead')['available'])
        self.frame(request=1999.99, received=2000.1, wall=1000.1)
        self.mono, self.wall = 2000.2, 1000.2
        self.assertFalse(self.request('camera_frame', camera_id='overhead')['available'])
        self.frame(request=2000.01, received=2000.1, wall=1000.1)
        self.assertTrue(self.request('camera_frame', camera_id='overhead')['available'])

    def test_frame_ids_fail_after_tenant_generation_worker_camera_or_broker_turnover(self):
        packet = self.available_frame()
        token = packet['frame_id']
        for mutate in (lambda: self.context.update(generation='g2'),
                       lambda: self.row.update(worker_starttime='reused-pid'),
                       lambda: self.row.update(recording_session_id='other-recording')):
            saved_context, saved_row = copy.deepcopy(self.context), copy.deepcopy(self.row)
            mutate()
            with self.assertRaises(ValueError): self.request('camera_frame', camera_id='overhead', frame_id=token)
            self.context.clear(); self.context.update(saved_context); self.row.clear(); self.row.update(saved_row)
        with self.assertRaises(ValueError): self.request('camera_frame', camera_id='wrist_left', frame_id=token)
        self.reader.secret = b'other-broker-secret'
        with self.assertRaises(ValueError): self.request('camera_frame', camera_id='overhead', frame_id=token)

    def test_expiry_and_source_turnover_are_checked_before_read_result_is_returned(self):
        self.guard.side_effect = [None, ValueError('lease expired')]
        with self.assertRaises(ValueError): self.request()
        self.guard.side_effect = None
        changed = copy.deepcopy(self.recording); changed['row']['source_revision'] = 'f' * 40
        self.load.side_effect = [self.recording, changed]
        with self.assertRaises(ValueError): self.request()

    def test_right_and_other_wrist_cameras_are_not_implicitly_exposed(self):
        self.frame(camera='wrist_right')
        self.assertFalse(self.request('camera_frame', camera_id='wrist_right')['available'])
        self.assertEqual([camera['id'] for camera in camera_capabilities('right')], ['overhead', 'wrist_right'])
        result = self.reader.handle(dict(operation='camera_frame', arm='right', request_id='r', camera_id='wrist_left'),
            self.context, expected=self.expected, load=Mock(side_effect=AssertionError('No borrowed left capture')),
            guard=self.guard, qualify=self.qualify)
        self.assertFalse(result['available'])

    def test_request_allowlist_rejects_path_url_options_and_bad_chunk_shapes(self):
        bad = [dict(operation='telemetry', view='raw_driver'), dict(operation='telemetry', filename='/etc/passwd'),
               dict(operation='camera_frame', camera_id='overhead', url='http://evil'),
               dict(operation='camera_frame', camera_id='overhead', length=True),
               dict(operation='camera_frame', camera_id='overhead', length=32769),
               dict(operation='camera_frame', camera_id='overhead', offset=1),
               dict(operation='camera_frame', camera_id='overhead', frame_id='with.dot'),
               dict(operation='camera_frame', camera_id='overhead', offset=float('nan'))]
        for fields in bad:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                validate_read_request(dict(arm='left', request_id='r', **fields))

    def test_no_camera_callback_or_refresh_when_cached_frame_is_missing(self):
        for _ in range(3): self.assertFalse(self.request('camera_frame', camera_id='overhead')['available'])
        self.assertEqual(self.qualify.call_count, 0)


if __name__ == '__main__': unittest.main()
