"""Fake-SDK and in-memory SQLite checks; no CAN, cameras or controller services."""
import json
import sqlite3
import threading
import time
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_session_recording import MetalSessionRecorder
from metal_station_arm import StationArm


class Database:
    def __init__(self):
        self.inner=sqlite3.connect(':memory:',check_same_thread=False)
        self.inner.executescript('CREATE TABLE events(monotonic_s,unix_s,camera,description);'
                                 'CREATE TABLE metadata(key PRIMARY KEY,value);')
        self.calls=0
        self.fail_batch=False
    def execute(self,*args):
        self.calls+=1
        return self.inner.execute(*args)
    def executemany(self,*args):
        self.calls+=1
        if self.fail_batch:
            self.fail_batch=False
            raise sqlite3.OperationalError('test disk write failure')
        return self.inner.executemany(*args)
    def commit(self):self.calls+=1;self.inner.commit()
    def rollback(self):self.calls+=1;self.inner.rollback()


class FakeEvidence:
    def __init__(self,*args):
        self.db=Database();self.lock=threading.Lock();self.path='/unused'
        self.stopped=False;self.final_metadata=None;self.stop_event=threading.Event()
    def start(self,cameras):pass
    def stop(self):
        raw=self.db.inner.execute("SELECT value FROM metadata WHERE key='arm_target_trace'").fetchone()
        self.final_metadata=json.loads(raw[0]) if raw else None
        self.db.inner.close();self.stopped=True


class TargetTraceTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        fake_thread=Mock();fake_thread.is_alive.return_value=False
        with patch('metal_session_recording.Evidence',FakeEvidence), \
             patch('metal_session_recording.threading.Thread',return_value=fake_thread), \
             patch('metal_session_recording.worker_starttime',return_value='1234'), \
             patch('metal_session_recording.Path.read_text',return_value='6265af37-4f64-4412-a486-425e4def4743'):
            self.recorder=MetalSessionRecorder(Mock(), 'can0',root=self.tmp.name,cameras=[])
        self.arm=StationArm.__new__(StationArm)
        self.arm.recording=self.recorder;self.arm.sdk=Mock();self.arm.feedback=Mock()
        self.addCleanup(self.recorder.stop)
    def metadata(self):
        return json.loads(self.recorder.evidence.db.inner.execute(
            "SELECT value FROM metadata WHERE key='arm_target_trace'").fetchone()[0])

    def test_target_hotpath_is_memory_only_and_identity_complete(self):
        db=self.recorder.evidence.db
        before=db.calls
        self.arm.target([.1]*6)
        self.assertEqual(db.calls,before)
        self.arm.sdk.SetArmJointPosition.assert_called_once_with([.1]*6,1)
        self.assertEqual(self.recorder.arm_target_trace_status()['in_flight'],0)
        self.assertTrue(self.recorder._flush_arm_targets())
        raw=db.inner.execute("SELECT description FROM events WHERE description LIKE '{%'").fetchone()[0]
        event=json.loads(raw)
        self.assertEqual(event['recording_session_id'],self.recorder.id)
        self.assertEqual(event['os_boot_id'],self.recorder.os_boot_id)
        self.assertEqual(event['bus'],'can0');self.assertEqual(event['outcome'],'returned')
        self.assertLessEqual(event['sdk_call_started_monotonic_s'],event['sdk_call_finished_monotonic_s'])
        self.assertEqual(self.metadata()['started'],1);self.assertEqual(self.metadata()['finished'],1)

    def test_idle_flush_avoids_redundant_database_commits(self):
        self.assertTrue(self.recorder._flush_arm_targets())
        before=self.recorder.evidence.db.calls
        for _ in range(10):self.assertTrue(self.recorder._flush_arm_targets())
        self.assertEqual(self.recorder.evidence.db.calls,before)
        self.recorder.stop()
        self.assertTrue(self.recorder.evidence.final_metadata['closed'])
        self.assertTrue(self.recorder.evidence.final_metadata['producer_closed'])

    def test_overflow_is_explicit_and_bounded(self):
        for _ in range(2050):self.arm.target([0.]*6)
        status=self.recorder.arm_target_trace_status()
        self.assertEqual((status['pending'],status['dropped'],status['started'],status['finished']),(2048,2,2050,2050))
        self.recorder._flush_arm_targets()
        self.assertEqual(self.metadata()['dropped'],2)
        self.assertEqual(self.metadata()['last_sequence'],2050)

    def test_flush_failure_cannot_publish_closed_complete(self):
        self.arm.target([0.]*6)
        self.recorder.evidence.db.fail_batch=True
        self.recorder.stop()
        status=self.recorder.evidence.final_metadata
        self.assertFalse(status['closed']);self.assertIsNone(status['trace_closed_monotonic_s'])
        self.assertEqual(status['write_errors'],1);self.assertEqual(status['dropped'],1)

    def test_close_waits_for_admitted_sdk_call_and_rejects_late_calls(self):
        entered=threading.Event();release=threading.Event()
        def sdk(*args):entered.set();self.assertTrue(release.wait(2))
        self.arm.sdk.SetArmJointPosition.side_effect=sdk
        target=threading.Thread(target=lambda:self.arm.target([0.]*6));target.start()
        self.assertTrue(entered.wait(1))
        stopping=threading.Thread(target=self.arm.close);stopping.start()
        deadline=time.monotonic()+1
        while not self.recorder.arm_target_trace_status()['producer_closed'] and time.monotonic()<deadline:
            time.sleep(.001)
        with self.assertRaisesRegex(RuntimeError,'producer is closed'):self.arm.target([1.]*6)
        self.assertFalse(self.recorder.evidence.stopped)
        release.set();target.join(2);stopping.join(2)
        self.assertFalse(target.is_alive());self.assertFalse(stopping.is_alive())
        status=self.recorder.evidence.final_metadata
        self.assertTrue(status['closed']);self.assertTrue(status['producer_closed'])
        self.assertEqual((status['started'],status['finished'],status['in_flight'],status['pending']),(1,1,0,0))
        self.assertGreaterEqual(status['trace_closed_monotonic_s'],status['trace_opened_monotonic_s'])
        self.assertEqual(self.arm.sdk.SetArmJointPosition.call_count,1)

    def test_timed_out_close_remains_durably_incomplete_after_late_finish(self):
        token=self.recorder.begin_arm_target();started=time.monotonic()
        self.recorder.stop(target_timeout_s=0)
        status=self.recorder.evidence.final_metadata
        self.assertFalse(status['closed']);self.assertEqual(status['in_flight'],1)
        self.assertIsNone(status['trace_closed_monotonic_s'])
        calls=self.recorder.evidence.db.calls
        self.recorder.finish_arm_target(token,[0.]*6,started,time.monotonic())
        self.assertEqual(self.recorder.evidence.db.calls,calls)
        self.assertEqual(self.recorder.arm_target_trace_status()['dropped'],1)
        self.assertFalse(status['closed'])
        with self.assertRaises(RuntimeError):self.arm.target([0.]*6)
        self.arm.sdk.SetArmJointPosition.assert_not_called()

    def test_sdk_error_is_preserved_when_trace_finalization_also_fails(self):
        original=RuntimeError('SDK primary failure')
        self.arm.sdk.SetArmJointPosition.side_effect=original
        with patch.object(self.recorder,'_record_arm_target',side_effect=ValueError('trace failed')):
            with self.assertRaises(RuntimeError) as raised:self.arm.target([0.]*6)
        self.assertIs(raised.exception,original)
        status=self.recorder.arm_target_trace_status()
        self.assertEqual(status['in_flight'],0);self.assertEqual(status['finished'],1)
        self.assertEqual(status['write_errors'],1)

    def test_sdk_exception_is_logged_as_raised_without_replacement(self):
        original=ValueError('SDK rejected')
        self.arm.sdk.SetArmJointPosition.side_effect=original
        with self.assertRaises(ValueError) as raised:self.arm.target([0.]*6)
        self.assertIs(raised.exception,original)
        self.recorder._flush_arm_targets()
        raw=self.recorder.evidence.db.inner.execute("SELECT description FROM events WHERE description LIKE '{%'").fetchone()[0]
        event=json.loads(raw);self.assertEqual(event['outcome'],'raised');self.assertEqual(event['error'],'SDK rejected')


if __name__=='__main__':unittest.main()
