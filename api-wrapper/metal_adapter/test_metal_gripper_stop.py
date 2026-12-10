import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from metal_armfarm_worker import Session, confirmed_gripper_hold
from normalized_gripper import MetalStrokeGripper


class GripperStopTests(unittest.TestCase):
    def session(self, root, *, active=True, ignore_cancel=False):
        clock = [0.]
        class Motor:
            def __init__(self):
                self.stroke = 78.
                self.goal = 20.
                self.commands = []
            def sample(self):
                return [0.] * 6 + [self.stroke], [0.] * 7, [0.] * 7
            def target(self, joints):
                self.commands.append(('arm', list(joints)))
            def SetGripperStroke(self, stroke, speed):
                self.commands.append(('jaw', stroke, speed))
                if not ignore_cancel:
                    self.goal = stroke
        motor = Motor()
        session = Session.__new__(Session)
        session.side, session.stop_path = 'left', root / 'stop-left'
        session.stop_path.touch()
        (root / 'stop-generation-left.json').write_text('1')
        session.enabled = True
        session.command_lock, session.feedback_lock = threading.RLock(), threading.Lock()
        session.motor, session.gripper = motor, MetalStrokeGripper(motor)
        session.current_monitor = SimpleNamespace(fault=None, command=lambda call, *args: call(*args))
        session.lease = SimpleNamespace(command=lambda call, *args: call(*args))
        session.gripper_target_active, session.gripper_stop_stroke = active, None
        def sleep(seconds):
            clock[0] += seconds
            delta = motor.goal - motor.stroke
            motor.stroke += max(-seconds * 50, min(seconds * 50, delta))
        return session, motor, clock, sleep

    def test_stop_retargets_active_sdk_jaw_and_waits_for_measured_hold(self):
        with tempfile.TemporaryDirectory() as tmp:
            session, motor, clock, sleep = self.session(Path(tmp))
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), patch(
                    'metal_armfarm_worker.time.sleep', side_effect=sleep):
                self.assertTrue(session.hold_and_acknowledge())
            self.assertEqual([c for c in motor.commands if c[0] == 'jaw'], [('jaw', 78., 1)])
            self.assertEqual(motor.stroke, 78.)
            self.assertGreaterEqual(clock[0], .2)
            self.assertTrue(session.stop_path.with_suffix('.ack').exists())
            self.assertFalse(session.gripper_target_active)

    def test_ignored_jaw_cancel_cannot_acknowledge_stationary_arm(self):
        with tempfile.TemporaryDirectory() as tmp:
            session, motor, clock, sleep = self.session(Path(tmp), ignore_cancel=True)
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), patch(
                    'metal_armfarm_worker.time.sleep', side_effect=sleep):
                self.assertFalse(session.hold_and_acknowledge())
            self.assertFalse(session.stop_path.with_suffix('.ack').exists())
            self.assertTrue(session.gripper_target_active)
            self.assertLess(motor.stroke, 40.)

    def test_real_command_and_settle_track_outstanding_target(self):
        with tempfile.TemporaryDirectory() as tmp:
            session, motor, clock, sleep = self.session(Path(tmp), active=False)
            session.stop_path.unlink()
            session.command_gripper_stroke(60., 5)
            self.assertTrue(session.gripper_target_active)
            self.assertEqual(motor.goal, 60.)
            motor.stroke = 60.
            session.sample = lambda: motor.sample()[:2]
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), patch(
                    'metal_armfarm_worker.time.sleep', side_effect=sleep):
                session.wait_gripper_still()
            self.assertFalse(session.gripper_target_active)
            self.assertEqual(motor.goal, 60.)

    def test_overopen_recovery_tracks_target_if_interrupted(self):
        with tempfile.TemporaryDirectory() as tmp:
            session, motor, clock, sleep = self.session(Path(tmp), active=False)
            session.stop_path.unlink()
            def issue_then_stop(call, *args):
                call(*args)
                session.stop_path.touch()
            session.current_monitor.command = issue_then_stop
            from metal_armfarm_worker import Paused
            with self.assertRaises(Paused):
                session.recover_overopen_gripper(.01)
            self.assertTrue(session.gripper_target_active)
            self.assertEqual(motor.goal, 78.)

    def test_completed_contact_hold_keeps_existing_gripper_target(self):
        with tempfile.TemporaryDirectory() as tmp:
            session, motor, clock, sleep = self.session(Path(tmp), active=False)
            motor.stroke, motor.goal = 60., 58.
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), patch(
                    'metal_armfarm_worker.time.sleep', side_effect=lambda seconds: clock.__setitem__(0, clock[0]+seconds)):
                self.assertTrue(session.hold_and_acknowledge())
            self.assertEqual(motor.goal, 58.)
            self.assertFalse(any(c[0] == 'jaw' for c in motor.commands))

    def test_jaw_hold_rejects_drift_velocity_bad_feedback_and_old_goal(self):
        baseline = [(i / 50, 78., 0.) for i in range(12)]
        self.assertTrue(confirmed_gripper_hold(baseline, 78.))
        for sample in ((.08, 75., 0.), (.08, 78., .03), (.08, float('nan'), 0.)):
            changed = baseline.copy()
            changed[4] = sample
            self.assertFalse(confirmed_gripper_hold(changed, 78.))
        self.assertFalse(confirmed_gripper_hold(baseline[:3]+baseline[7:], 78.))
        self.assertFalse(confirmed_gripper_hold([(t,20.,v) for t,_,v in baseline], 78.))

if __name__ == '__main__':
    unittest.main()
