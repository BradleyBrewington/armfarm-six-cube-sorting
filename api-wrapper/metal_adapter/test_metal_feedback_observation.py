"""Strict bridge telemetry fixtures. No workers, SDK construction, or CAN reads."""
import copy
import json
import math
import os
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_bridge import Broker, _qualified_snapshot, latest_snapshot, current_recording
from metal_session_recording import normalize_motor_feedback
from monitor.metal_can import decode_reply


BOOT = 'ed561b49-2dd8-43a6-b0b7-63efa59b07eb'


class FeedbackObservationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.path = self.root / 'recording-one.sqlite3'
        self.sources = {'test-runtime': 'fixed'}
        self.feedback_sources = dict(decoder='a' * 64, sdk_header='b' * 64)
        self.expected = dict(worker_pid=123, os_boot_id=BOOT, adapter_source_sha256=self.sources,
                             feedback_source_sha256=self.feedback_sources, source_revision='c' * 40)
        replies = {}
        for motor in range(1, 8):
            angle = .3 if motor == 7 else .1
            quantized = round((angle / 6.28 + 1) / 2 * 65535)
            raw = bytes([0x10 | motor, quantized >> 8, quantized & 255, 128, 8, 0, 25, 30])
            replies[motor] = (999.9 + motor * .001, raw)
        sample = normalize_motor_feedback('can0', replies, tuple(index / 50 for index in range(81)),
                                          decode_reply, BOOT, now=1000, monotonic=1999.99)
        self.row = dict(bus='can0', recording_session_id='recording-one', worker_pid=456,
                        worker_starttime='123456',
                        os_boot_id=BOOT, adapter_source_sha256=self.sources,
                        feedback_source_sha256=self.feedback_sources, source_revision='c' * 40,
                        motor_feedback=sample, control_stage='armfarm_holding')
        self.stack = {key: copy.deepcopy(self.row[key]) for key in
                      ('recording_session_id', 'worker_pid', 'worker_starttime', 'os_boot_id', 'adapter_source_sha256',
                       'feedback_source_sha256', 'source_revision')}
        self.stack['arm'] = dict(bus='can0')
        process = patch('metal_armfarm_bridge.os.getpgid', return_value=123)
        process.start(); self.addCleanup(process.stop)
        starttime = patch('metal_armfarm_bridge._process_starttime', return_value='123456')
        starttime.start(); self.addCleanup(starttime.stop)

    def qualified(self, row=None, stack=None, path=None):
        return _qualified_snapshot('left', self.row if row is None else row,
              self.stack if stack is None else stack, self.path if path is None else path,
              self.expected, 1000, 2000)

    def test_complete_raw_derived_snapshot_preserves_gripper_and_oldest_timestamp(self):
        snapshot = self.qualified()
        self.assertTrue(snapshot['fresh'])
        self.assertEqual(snapshot['source'], 'native_motor_feedback')
        self.assertAlmostEqual(snapshot['sample_unix_time_second'], 999.901)
        self.assertEqual(len(snapshot['motors']), 7)
        self.assertEqual(snapshot['gripper']['position_rad'], snapshot['motors'][6]['position_rad'])
        self.assertEqual(snapshot['gripper']['velocity_rad_s'], snapshot['motors'][6]['velocity_rad_s'])
        self.assertEqual(snapshot['sdk_header_sha256'], 'b' * 64)

    def test_every_motor_age_and_capture_clock_fail_closed(self):
        for mutate in (
            lambda row: row['motor_feedback']['motors'][3].update(received_unix_time_second=999.4),
            lambda row: row['motor_feedback']['motors'][3].update(received_unix_time_second=1000.01),
            lambda row: row['motor_feedback'].update(sample_unix_time_second=1000),
            lambda row: row['motor_feedback'].update(sample_monotonic_time_second=2000.01),
            lambda row: row['motor_feedback'].update(sample_monotonic_time_second=1999.4),
            lambda row: row['motor_feedback']['motors'][0].update(received_unix_time_second=float('nan'))):
            row = copy.deepcopy(self.row); mutate(row)
            with self.subTest(row=row), self.assertRaises(ValueError): self.qualified(row)

    def test_missing_mixed_faulty_or_renormalized_motor_data_is_rejected(self):
        for mutate in (
            lambda sample: sample['motors'].pop(),
            lambda sample: sample['motors'][0].update(id=2),
            lambda sample: sample['motors'][0].update(status=0),
            lambda sample: sample['motors'][0].update(faults=['fault']),
            lambda sample: sample['motors'][0].update(position_rad=0),
            lambda sample: sample['motors'][6].update(velocity_rad_s=None),
            lambda sample: sample.update(gripper=None),
            lambda sample: sample['gripper'].update(position_rad=1),
            lambda sample: sample['joints_rad'].__setitem__(0, float('inf')),
            lambda sample: sample['motors'][0].update(temperature_c=50)):
            row = copy.deepcopy(self.row); mutate(row['motor_feedback'])
            with self.subTest(row=row), self.assertRaises((ValueError, TypeError)): self.qualified(row)

    def test_boot_source_recording_and_side_provenance_are_required(self):
        for field, value in (('os_boot_id', 'other'), ('source_revision', 'd' * 40),
                             ('adapter_source_sha256', {}), ('feedback_source_sha256', {}),
                             ('recording_session_id', 'other'), ('bus', 'can1')):
            row = dict(self.row, **{field: value})
            with self.subTest(field=field), self.assertRaises(ValueError): self.qualified(row)
        stack = copy.deepcopy(self.stack); stack['worker_pid'] = 999
        with self.assertRaises(ValueError): self.qualified(stack=stack)
        with self.assertRaises(ValueError): self.qualified(path=self.root / 'different.sqlite3')
        with patch('metal_armfarm_bridge.os.getpgid', return_value=999):
            with self.assertRaises(ValueError): self.qualified()
        with patch('metal_armfarm_bridge._process_starttime', return_value='reused-pid'):
            with self.assertRaises(ValueError): self.qualified()

    def write_database(self, row=None, stack=None):
        self.path.unlink(missing_ok=True)
        with sqlite3.connect(self.path) as db:
            db.execute('CREATE TABLE telemetry (monotonic_s REAL,data_json TEXT)')
            db.execute('CREATE TABLE metadata (key TEXT,value TEXT)')
            db.execute('INSERT INTO telemetry VALUES (?,?)', (1, json.dumps(self.row if row is None else row)))
            db.execute('INSERT INTO metadata VALUES (?,?)', ('stack', json.dumps(self.stack if stack is None else stack)))

    def test_strict_sqlite_reader_never_borrows_legacy_sdk_measurements(self):
        self.write_database()
        with patch('metal_armfarm_bridge.time.time', return_value=1000), patch('metal_armfarm_bridge.time.monotonic', return_value=2000):
            self.assertTrue(latest_snapshot('left', self.root, expected=self.expected)['fresh'])
            for value in (None, {}, dict(self.row['motor_feedback'], motors=[])):
                self.write_database(dict(self.row, motor_feedback=value,
                    sample_unix_time_second=1000, can_fresh_boolean=True,
                    joint_position_radian=[0] * 6, gripper_stroke_mm=80))
                snapshot = latest_snapshot('left', self.root, expected=self.expected)
                self.assertFalse(snapshot['fresh'])
                self.assertEqual(snapshot['motors'], [])
                self.assertNotIn('gripper', snapshot)

    def test_current_diagnostic_recording_keeps_fault_rows_but_never_other_source_or_worker(self):
        row = dict(self.row, motor_feedback=None, motor_feedback_raw=[dict(id=1,
            raw_reply_hex='810000000000001e', received_unix_time_second=999.9)])
        self.write_database(row)
        recording = current_recording('left', self.expected, self.root)
        self.assertIsNone(recording['row']['motor_feedback'])
        self.assertEqual(recording['row']['motor_feedback_raw'][0]['raw_reply_hex'], '810000000000001e')
        self.write_database(dict(row, source_revision='f' * 40))
        self.assertIsNone(current_recording('left', self.expected, self.root))

    def broker(self):
        broker = Broker(self.root / 'broker', adapter_sources=self.sources)
        broker.boot_id = BOOT
        return broker

    def test_unbound_delegated_read_needs_current_worker_no_legacy_fallback(self):
        broker = self.broker()
        broker.qualified_feedback_required = lambda arm: arm == 'left'
        with patch('metal_armfarm_bridge.latest_snapshot', side_effect=AssertionError('No legacy lookup')):
            result = broker.handle(dict(arm='left', operation='observe'))['result']
        self.assertFalse(result['fresh'])
        self.assertIsNone(result['gripper'])
        self.assertEqual(broker.handle(dict(arm='left', operation='capabilities'))['result']['strict_feedback_protocol'], 1)

    def test_worker_marker_replacement_exit_and_source_change_invalidate_snapshot(self):
        broker = self.broker()
        worker = Mock(pid=123); worker.poll.return_value = None
        broker.workers['left'] = worker
        marker = dict(arm='left', worker_pid=123, boot_id=BOOT)
        broker.active_paths['left'].write_text(json.dumps(marker))
        snapshot = self.qualified()
        with patch('metal_armfarm_bridge.source_hashes', return_value=self.sources), \
             patch('metal_session_recording.feedback_source_hashes', return_value=self.feedback_sources), \
             patch('metal_session_recording.installed_source_revision', return_value='c' * 40), \
             patch('metal_armfarm_bridge.time.time', return_value=1000), \
             patch('metal_armfarm_bridge.latest_snapshot', return_value=copy.deepcopy(snapshot)):
            self.assertTrue(broker._observe_snapshot('left', required=True)['fresh'])
            worker.poll.return_value = 1
            self.assertFalse(broker._observe_snapshot('left', required=True)['fresh'])
            worker.poll.return_value = None
            broker.active_paths['left'].write_text(json.dumps(dict(marker, worker_pid=999)))
            self.assertFalse(broker._observe_snapshot('left', required=True)['fresh'])
        broker.active_paths['left'].write_text(json.dumps(marker))
        with patch('metal_armfarm_bridge.source_hashes', return_value={'changed': 'source'}):
            self.assertFalse(broker._observe_snapshot('left', required=True)['fresh'])

    def test_worker_replacement_during_snapshot_and_postread_expiry_fail_closed(self):
        broker = self.broker()
        worker = Mock(pid=123); worker.poll.return_value = None
        broker.workers['left'] = worker
        marker = dict(arm='left', worker_pid=123, boot_id=BOOT)
        broker.active_paths['left'].write_text(json.dumps(marker))
        snapshot = self.qualified()
        with patch('metal_armfarm_bridge.source_hashes', return_value=self.sources), \
             patch('metal_session_recording.feedback_source_hashes', return_value=self.feedback_sources), \
             patch('metal_session_recording.installed_source_revision', return_value='c' * 40):
            def replace(*args, **kwargs):
                broker.workers['left'] = Mock(pid=123)
                return copy.deepcopy(snapshot)
            with patch('metal_armfarm_bridge.latest_snapshot', side_effect=replace):
                self.assertFalse(broker._observe_snapshot('left', required=True)['fresh'])
            broker.workers['left'] = worker
            with patch('metal_armfarm_bridge.latest_snapshot', return_value=copy.deepcopy(snapshot)), \
                 patch('metal_armfarm_bridge.time.time', return_value=1000.5):
                self.assertFalse(broker._observe_snapshot('left', required=True)['fresh'])

    def test_owner_development_observation_keeps_legacy_recording_without_install_metadata(self):
        broker = self.broker()
        worker = Mock(pid=123); worker.poll.return_value = None
        broker.workers['left'] = worker
        broker.active_paths['left'].write_text(json.dumps(dict(arm='left', worker_pid=123, boot_id=BOOT)))
        legacy = dict(arm='left', source='metal_session_recording', fresh=False,
                      motors=[dict(id=1)], gripper=dict(stroke_mm=75), warnings=['Historical SDK sample'])
        with patch('metal_armfarm_bridge.source_hashes', return_value=self.sources), \
             patch('metal_session_recording.installed_source_revision', return_value=None), \
             patch('metal_armfarm_bridge.latest_snapshot', return_value=legacy) as reader:
            self.assertEqual(broker.handle(dict(arm='left', operation='observe'))['result']['gripper'], legacy['gripper'])
            reader.assert_called_once_with('left')
            reader.reset_mock()
            broker.qualified_feedback_required = lambda arm: True
            result = broker.handle(dict(arm='left', operation='observe'))['result']
            self.assertFalse(result['fresh'])
            self.assertIsNone(result['gripper'])
            reader.assert_not_called()


if __name__ == '__main__': unittest.main()
