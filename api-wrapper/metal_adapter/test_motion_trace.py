"""Offline instrumentation invariants; no SDK, services or devices."""
import json
from contextlib import closing
import sqlite3
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from metal_motion_trace import MotionTrace
from metal_station_arm import StationArm
from metal_session_recording import MetalSessionRecorder
from metal_armfarm_worker import Session, ShortTranslationEnvelope


class TraceTests(unittest.TestCase):
    def test_bounded_memory_preserves_first_failure_and_marks_incomplete(self):
        trace = MotionTrace({}, limit=2)
        trace.add('guard_failure', error='first')
        for i in range(10):
            trace.add('tick', index=i)
        result = trace.document({})
        self.assertEqual(len(result['rows']), 2)
        self.assertEqual(result['dropped_rows'], 9)
        self.assertFalse(result['complete'])
        self.assertEqual(result['first_guard_failure']['error'], 'first')

    def test_capture_and_persist_failure_do_not_raise(self):
        trace = MotionTrace({})
        with patch('metal_motion_trace.time.monotonic', side_effect=RuntimeError('clock')):
            trace.add('tick')
        self.assertEqual(trace.errors, 1)
        self.assertFalse(trace.persist(Mock(diagnostic_event=Mock(side_effect=OSError('disk'))), {}))

    def motor(self, trace=None):
        motor = StationArm.__new__(StationArm)
        motor.sdk = Mock()
        motor.motion_trace = trace
        motor.feedback = Mock(raw_snapshot=Mock(return_value={}))
        motor.bus = 'can0'
        motor.recording = SimpleNamespace(gripper_angles=(0, 1), feedback_decoder=Mock(),
                                         provenance={'os_boot_id': 'boot'},
                                         begin_arm_target=Mock(return_value=1), finish_arm_target=Mock(),
                                         target_trace_failed=Mock())
        return motor

    def test_trace_changes_no_sdk_arguments_count_or_return(self):
        for trace in (None, MotionTrace({})):
            motor = self.motor(trace)
            with patch('metal_session_recording.normalize_motor_feedback', return_value={'joints_rad': [0]*6}):
                self.assertIsNone(motor.target((1,2,3,4,5,6)))
            motor.sdk.SetArmJointPosition.assert_called_once_with([1,2,3,4,5,6], 1)
            if trace is None:
                motor.feedback.raw_snapshot.assert_not_called()
            else:
                self.assertEqual([r['phase'] for r in trace.rows],
                    ['prewrite_raw', 'prewrite_normalized', 'sdk_call_enter', 'sdk_call_returned'])
                motor.recording = None  # Target path never persisted evidence.

    def test_capture_failure_still_calls_same_sdk_and_keeps_sdk_exception(self):
        trace = MotionTrace({})
        motor = self.motor(trace)
        motor.feedback.raw_snapshot.side_effect = ValueError('missing')
        failure = RuntimeError('SDK call failed')
        motor.sdk.SetArmJointPosition.side_effect = failure
        with self.assertRaises(RuntimeError) as raised:
            motor.target([0]*6)
        self.assertIs(raised.exception, failure)
        motor.sdk.SetArmJointPosition.assert_called_once_with([0]*6, 1)
        self.assertEqual([r['phase'] for r in trace.rows],
                         ['prewrite_capture_failed', 'sdk_call_enter', 'sdk_call_raised'])

    def test_exact_normalized_guard_sample_is_retained_before_health_rejection(self):
        trace = MotionTrace({})
        motor = self.motor(trace)
        sample = dict(motors=[{'status': 0}]*7, joints_rad=[0]*6)
        with patch('metal_session_recording.normalize_motor_feedback', return_value=sample):
            with self.assertRaises(ValueError):
                motor.measured_enabled_sample()
        self.assertIs(trace.rows[0]['sample'], sample)
        motor.sdk.SetArmJointPosition.assert_not_called()

    def test_guard_failure_preserves_exception_and_phase_without_commands(self):
        envelope = ShortTranslationEnvelope.__new__(ShortTranslationEnvelope)
        envelope.trace = MotionTrace({})
        envelope.check_route = Mock(side_effect=ValueError('corridor'))
        with self.assertRaisesRegex(RuntimeError, 'Short translation runtime guard: corridor'):
            envelope.runtime_check([[0]*6], phase='prewrite_measured_to_target')
        self.assertEqual(envelope.trace.first_failure['guard_phase'], 'prewrite_measured_to_target')

    def test_result_persistence_is_separate_from_target_and_after_hold(self):
        session = Session.__new__(Session)
        session.state = 'fault'
        session.motion_trace = MotionTrace({})
        session.motor = self.motor(session.motion_trace)
        session.motor.recording = Mock()
        session.motion_trace.add('hold_result', confirmed=True)
        session.finish_motion_trace({'ok': False, 'error': {'code': 'hardware_fault'}})
        description = session.motor.recording.diagnostic_event.call_args.args[0]
        data = json.loads(description.removeprefix('armfarm_motion_trace '))
        self.assertEqual([r['phase'] for r in data['rows']], ['hold_result', 'request_result'])
        self.assertIsNone(session.motion_trace)
        self.assertIsNone(session.motor.motion_trace)
        session.motor.sdk.SetArmJointPosition.assert_not_called()

    def test_diagnostic_is_stored_once_without_telemetry_amplification(self):
        recorder = MetalSessionRecorder.__new__(MetalSessionRecorder)
        recorder.lock = threading.RLock()
        recorder.last_command = 'armfarm_fault_hold confirmed'
        recorder.stage = 'armfarm_fault_hold'
        recorder.feedback_provider = None
        recorder.arm = Mock()
        for name in ('GetJointPosition', 'GetJointVelocity', 'GetJointEffort',
                     'GetMotorCurrent', 'GetRotorTemperature', 'GetJointErrorCode'):
            getattr(recorder.arm, name).return_value = [0]*7
        recorder.bus, recorder.profile, recorder.id = 'can0', 'test', 'fixture'
        recorder.provenance = {}
        with closing(sqlite3.connect(':memory:')) as db:
            db.execute('CREATE TABLE events (mono REAL, wall REAL, unused TEXT, description TEXT)')
            recorder.evidence = SimpleNamespace(lock=threading.Lock(), stop_event=threading.Event(), db=db)
            trace = MotionTrace({})
            trace.add('sdk_call_enter', joints_rad=[0]*6)
            self.assertTrue(trace.persist(recorder, {}))
            row = recorder._sample_row(None, False)
            self.assertEqual(row['last_command'], 'armfarm_fault_hold confirmed')
            self.assertNotIn('armfarm_motion_trace', json.dumps(row))
            events = db.execute('SELECT description FROM events').fetchall()
            self.assertEqual(len(events), 1)
            self.assertTrue(events[0][0].startswith('armfarm_motion_trace '))
            with self.assertRaises(ValueError):
                recorder.diagnostic_event('x' * (4 * 1024 * 1024 + 1))
            self.assertEqual(db.execute('SELECT COUNT(*) FROM events').fetchone()[0], 1)
            recorder.evidence.stop_event.set()
            self.assertFalse(trace.persist(recorder, {}))

    def test_real_stream_trace_on_off_has_identical_setpoints_and_result(self):
        import test_short_translation as fixture
        outcomes = []
        for enabled in (False, True):
            session = fixture.ShortTests().session()
            envelope = ShortTranslationEnvelope(session.guard.bounds, fixture.ZERO, fixture.TARGET)
            trace = MotionTrace({}) if enabled else None
            session.motion_trace = trace
            envelope.trace = trace
            q = fixture.ZERO.copy()
            commands = []
            session.sample.side_effect = lambda: (q.copy()+[40], [0.]*7)
            session.motor.measured_enabled_sample.side_effect = lambda: (q.copy()+[40], [0.]*7, [0.]*7)
            def target(point):
                commands.append(list(point))
                q[:] = point
            session.motor.target.side_effect = target
            end = fixture.ZERO.copy()
            end[2] = .005
            with patch('metal_armfarm_worker.time.sleep'), patch('metal_armfarm_worker.time.monotonic', return_value=0.):
                result = session.stream([end], .5, translation_envelope=envelope)
            outcomes.append((commands, result, session.lease.command.call_count,
                             session.check_stop.call_count))
            if trace is not None:
                self.assertEqual(sum(r['phase']=='stream_tick' for r in trace.rows), len(commands))
        self.assertEqual(outcomes[0], outcomes[1])

    def test_trace_keeps_stop_and_first_bad_feedback_from_reaching_target(self):
        import test_short_translation as fixture
        for failure in ('feedback', 'Stop'):
            session = fixture.ShortTests().session()
            envelope = ShortTranslationEnvelope(session.guard.bounds, fixture.ZERO, fixture.TARGET)
            envelope.trace = MotionTrace({})
            if failure == 'feedback':
                session.motor.measured_enabled_sample.return_value = ([.002,0,0,0,0,0,40],[0.]*7,[0.]*7)
            else:
                session.check_stop.side_effect = [None, None, RuntimeError('Stop arrived')]
            with self.assertRaises(RuntimeError):
                session.write([0,0,.003,0,0,0], translation_envelope=envelope)
            session.motor.target.assert_not_called()
            if failure == 'feedback':
                self.assertEqual(envelope.trace.first_failure['guard_phase'], 'prewrite_measured_to_target')


if __name__ == '__main__':
    unittest.main()
