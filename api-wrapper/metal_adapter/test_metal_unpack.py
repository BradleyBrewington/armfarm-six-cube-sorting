"""Built-in departure uses only fake measured feedback and existing route code."""
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_bridge import OPERATIONS, validate_request
from metal_armfarm_worker import Session, Paused, StaleStop
from metal_actuator_current_gate import JointCurrentPrelimit
from metal_park_profiles import fold_departure_waypoints


class UnpackTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {'fold_deg_s': 3.5})):
            self.arm = Session('left', self.root / 'stop-left')
        arm = self.arm
        arm.enabled = True
        arm.state = 'fold'
        arm.origin = [0.] * 6 + [79.]
        arm.departure = fold_departure_waypoints(arm.origin[:6])
        arm.history = [arm.origin[:6]]
        arm.confirmed_pose = arm.origin[:6]
        arm.guard = Mock()
        arm.motor = Mock()
        arm.audio = Mock()
        arm.lease = Mock()
        arm.check_stop = Mock()
        arm.recover_operating_gripper = Mock(return_value=False)
        self.measured = list(arm.origin)
        self.velocity = [0.] * 7
        arm.sample = Mock(side_effect=lambda: (self.measured.copy(), self.velocity.copy()))
        arm.write = Mock(side_effect=lambda q: self.measured.__setitem__(slice(0, 6), q))
        self.request = dict(operation='unpack', arm='left', request_id='unpack-one', expected_stop_generation=0)
        self.sleep = patch('metal_armfarm_worker.time.sleep')
        self.sleep.start()
        self.addCleanup(self.sleep.stop)

    def test_complete_trusted_departure_has_forward_reverse_guards_and_measured_confirmation(self):
        arm = self.arm
        with patch.object(arm, 'stream', wraps=arm.stream) as stream:
            result = arm.execute(self.request)
        self.assertTrue(result['unpacked'])
        self.assertTrue(result['reached'])
        stream.assert_called_once_with(arm.departure, 3.5)
        route = [arm.origin[:6]] + arm.departure
        calls = arm.guard.check_route.call_args_list
        self.assertEqual(calls[0].args[0], route)
        self.assertEqual(calls[1].args[0], list(reversed(route)))
        self.assertEqual(calls[0].kwargs, dict(fold_release_origin=arm.origin[:6]))
        self.assertEqual(calls[1].kwargs, calls[0].kwargs)
        self.assertEqual(arm.history, route)
        self.assertEqual(arm.confirmed_pose, self.measured[:6])
        self.assertEqual(arm.state, 'holding')
        arm.lease.begin_motion.assert_called_once()
        arm.lease.end_motion.assert_called_once()
        arm.guard.refresh_peer.assert_called_once()
        arm.motor.enable.assert_not_called()
        arm.motor.disable.assert_not_called()
        self.assertIn('unpack', OPERATIONS)

    def test_start_must_be_enabled_parked_stationary_finite_and_original(self):
        for attribute, value in (('enabled', False), ('state', 'holding'), ('paused', True)):
            with self.subTest(attribute=attribute):
                previous = getattr(self.arm, attribute)
                setattr(self.arm, attribute, value)
                with self.assertRaises(ValueError): self.arm.execute(self.request)
                setattr(self.arm, attribute, previous)
        for joints, velocities in (([float('nan')] + self.measured[1:], [0.] * 7),
                                   (self.measured, [.02] + [0.] * 6),
                                   ([math.radians(.6)] + self.measured[1:], [0.] * 7),
                                   ([math.radians(90)] + self.measured[1:], [0.] * 7)):
            with self.subTest(joints=joints, velocities=velocities):
                with patch.object(self.arm, 'sample', return_value=(joints, velocities)):
                    with self.assertRaises(ValueError): self.arm.execute(self.request)
        self.arm.write.assert_not_called()
        self.arm.motor.enable.assert_not_called()

    def test_missing_or_changed_commissioned_corridor_never_falls_back(self):
        for departure in ([], [[0.] * 6]):
            self.arm.departure = departure
            with self.assertRaisesRegex(ValueError, 'corridor'): self.arm.execute(self.request)
        self.arm.write.assert_not_called()

    def test_direct_native_and_worker_reject_all_unpack_overrides_before_target_writes(self):
        for field, value in (('target', {}), ('speed_deg_s', 99), ('route', []), ('at_nominal_zero', True),
                             ('operator_confirmed', True), ('opening', .5), ('resume_after_pause', 'yes')):
            with self.subTest(field=field):
                request = dict(self.request, **{field: value})
                with self.assertRaises(ValueError): validate_request(request)
                with self.assertRaises(ValueError): self.arm.execute(request)
        self.arm.write.assert_not_called()
        self.arm.motor.enable.assert_not_called()

    def test_stop_generation_and_stop_mid_departure_never_confirm_unpacked(self):
        (self.root / 'stop-generation-left.json').write_text('1')
        with self.assertRaises(StaleStop): self.arm.execute(self.request)
        self.arm.write.assert_not_called()
        (self.root / 'stop-generation-left.json').write_text('0')
        self.arm.lease.reset_mock()
        original = self.arm.confirmed_pose.copy()
        writes = []
        def stopped(q):
            writes.append(q)
            if len(writes) == 5: raise Paused('simulated stop')
            self.measured[:6] = q
        self.arm.write.side_effect = stopped
        with self.assertRaises(Paused): self.arm.execute(self.request)
        self.assertEqual(len(writes), 5)
        self.assertEqual(self.arm.confirmed_pose, original)
        self.assertNotEqual(self.arm.state, 'fold')
        self.arm.lease.end_motion.assert_called_once()
        self.arm.audio.finish.assert_not_called()

    def test_forward_reverse_and_current_failures_keep_existing_guard_failures(self):
        for failure in (0, 1):
            with self.subTest(route_check=failure):
                self.arm.guard.check_route.side_effect = ([ValueError('FK/route denied')] if failure == 0
                                                         else [None, ValueError('reverse route denied')])
                with self.assertRaises(ValueError): self.arm.execute(self.request)
                self.arm.write.assert_not_called()
        self.arm.guard.check_route.side_effect = None
        self.arm.write.side_effect = JointCurrentPrelimit('simulated current gate')
        with self.assertRaises(JointCurrentPrelimit): self.arm.execute(self.request)
        self.assertEqual(self.arm.confirmed_pose, self.arm.origin[:6])
        self.arm.motor.enable.assert_not_called()

    def test_incomplete_or_changed_endpoint_has_no_success_or_new_confirmed_pose(self):
        original = self.arm.confirmed_pose.copy()
        for reached in (False, True):
            with self.subTest(reached=reached):
                self.arm.state = 'fold'
                def incomplete(_route, _speed):
                    self.arm.state = 'holding'
                    return dict(reached=reached)
                with patch.object(self.arm, 'stream', side_effect=incomplete):
                    with self.assertRaises(Paused): self.arm.execute(self.request)
                self.assertEqual(self.arm.confirmed_pose, original)


if __name__ == '__main__': unittest.main()
