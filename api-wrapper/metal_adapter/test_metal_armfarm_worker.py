import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

from metal_armfarm_worker import (Session, StaleStop, target_pose, tool_relative_target,
                                 confirmed_stationary_hold, stable_gripper_contact,
                                 Paused, SchedulingDelayed, TrackingLag, paused_response)
from metal_motion_guard import MotionRouteGuard, RouteCollision
from metal_station_arm import IncompleteEnabledFeedback, StationArm
from metal_actuator_current_gate import ActuatorCurrentMonitor, JointCurrentPrelimit
from metal_peer_state import bounded_gripper_stroke


class StreamingPauseTests(unittest.TestCase):
    def session(self, observed=None):
        session=Session.__new__(Session)
        pose=[0.]*6+[12.]
        session.sample=Mock(side_effect=[(pose,[0.]*7),(pose,[0.]*7),
            (observed or pose,[0.]*7)])
        session.collision_stroke=lambda stroke:stroke
        session.state='holding';session.origin=pose
        session.guard=Mock();session.audio=Mock();session.motor=Mock()
        session.write=Mock()
        return session

    def test_scheduling_limit_still_interrupts_before_another_setpoint(self):
        session=self.session()
        with patch('metal_armfarm_worker.time.sleep'), \
             patch('metal_armfarm_worker.time.monotonic',side_effect=[0.,0.,.151]):
            with self.assertRaises(SchedulingDelayed):session.stream([[.2]*6],1.)
        session.write.assert_not_called()

    def test_tracking_limit_still_interrupts_before_another_setpoint(self):
        session=self.session([math.radians(4.501)]+[0.]*5+[12.])
        with patch('metal_armfarm_worker.time.sleep'), \
             patch('metal_armfarm_worker.time.monotonic',return_value=0.):
            with self.assertRaises(TrackingLag):session.stream([[.2]*6],1.)
        session.write.assert_not_called()

    def test_confirmed_streaming_hold_is_warning_but_never_success_or_reached(self):
        for kind,code in ((SchedulingDelayed,'scheduling_delayed'),(TrackingLag,'tracking_lag')):
            with self.subTest(kind=kind):
                response=paused_response(kind('replan'),hold_confirmed=True,enabled=True,fault=None)
                self.assertFalse(response['ok']);self.assertEqual(response['error']['code'],'paused')
                self.assertNotIn('result',response)
                self.assertEqual(response['warning'],dict(code=code,severity='warning',message='replan',
                    hold_confirmed=True,recovery_required=False,resume_required=True))

    def test_unknown_hold_disabled_or_faulted_session_never_gets_warning(self):
        for values in (dict(hold_confirmed=False,enabled=True,fault=None),
                       dict(hold_confirmed=None,enabled=True,fault=None),
                       dict(hold_confirmed=True,enabled=False,fault=None),
                       dict(hold_confirmed=True,enabled=True,fault='current fault')):
            for kind in (SchedulingDelayed,TrackingLag):
                with self.subTest(values=values,kind=kind):
                    self.assertNotIn('warning',paused_response(kind('paused'),**values))

    def test_unclassified_pause_message_cannot_claim_warning(self):
        for message in ('Command scheduling was delayed; replan from measured hold',
                        'Tracking lag exceeded the checked streaming allowance',
                        'stale feedback','collision','current limit','operator Stop'):
            with self.subTest(message=message):
                response=paused_response(Paused(message),hold_confirmed=True,enabled=True,fault=None)
                self.assertNotIn('warning',response)


class WorkerTests(unittest.TestCase):
    def test_measured_hold_waits_for_settling_across_all_six_axes(self):
        still = [(i / 50, [0.] * 6, [0.] * 6) for i in range(12)]
        self.assertTrue(confirmed_stationary_hold(still))
        self.assertFalse(confirmed_stationary_hold(still[:2]))
        for pos, vel in ((.0005, 0.), (0., -.02198), (float('nan'), 0.)):
            history = still.copy()
            history[4] = (.08, [0.] * 5 + [pos], [0.] * 5 + [vel])
            self.assertFalse(confirmed_stationary_hold(history))
        self.assertFalse(confirmed_stationary_hold(still[:3] + still[7:]))

    def test_superseded_hold_cannot_acknowledge_new_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session = Session.__new__(Session)
            session.side, session.stop_path = 'left', root / 'stop-left'
            session.stop_path.touch()
            generation = root / 'stop-generation-left.json'
            generation.write_text('1')
            def delayed_hold():
                generation.write_text('2')
                return True
            session.hold = delayed_hold
            self.assertTrue(session.hold_and_acknowledge())
            self.assertFalse(session.stop_path.with_suffix('.ack').exists())
            session.hold = lambda: True
            self.assertTrue(session.hold_and_acknowledge())
            self.assertTrue(session.stop_path.with_suffix('.ack').exists())

    def test_stable_contact_rejects_weak_transient_moving_and_invalid_feedback(self):
        stable = [(i * .05, 59., 1.88) for i in range(20)]
        self.assertTrue(stable_gripper_contact(stable, 2., 3.333))
        for samples in (
                stable[:5], [(i * .01, 59., 1.88) for i in range(20)],
                [(t, s, 1.79) for t, s, _ in stable],
                [(t, s, 3.4) for t, s, _ in stable],
                [(t, s, float('nan')) for t, s, _ in stable],
                stable[:-1] + [(1., 57., 1.88)],
                stable[:-1] + [(1., 59., 1.6)],
                [(t, s, .6) for t, s, _ in stable[:-1]] + [(1., 59., 1.88)]):
            with self.subTest(samples=samples):
                self.assertFalse(stable_gripper_contact(samples, 2., 3.333))

    def test_bounded_probe_accepts_stable_near_target_without_relaxing_contact(self):
        from normalized_gripper import MetalStrokeGripper
        for plateau, accepted in ((1.88, True), (1.79, False)):
            with self.subTest(plateau=plateau), tempfile.TemporaryDirectory() as temporary:
                class Motor:
                    def __init__(self):
                        self.stroke = self.target = 79.
                        self.commands = []
                        self.sdk = self

                    def sample(self):
                        if self.target == 0:
                            self.stroke, current = 59., .6
                        elif self.target < 59:
                            self.stroke = 59.
                            current = min(plateau, .35 + .3 * (59 - self.target))
                        else:
                            current = .1
                        return ([0.] * 6 + [self.stroke], [0.] * 7, [0.] * 6 + [current])

                    def SetGripperStroke(self, stroke, _speed):
                        self.target = stroke
                        self.commands.append(stroke)

                with patch('metal_armfarm_worker.load_session_settings', return_value=(
                        'test', {'gripper_step_settle_s': 2.})):
                    session = Session('left', Path(temporary) / 'stop')
                session.motor = Motor()
                session.gripper = MetalStrokeGripper(session.motor)
                session.lease = Mock(fault=None)
                session.lease.command.side_effect = lambda call, *args: call(*args)
                session.guard = Mock()
                session.limits = [(-180, 180)] * 6
                session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                    sdk_per_phase_amp=1, instant_a=5)] * 7)
                session.current_monitor.command.side_effect = lambda call, *args: call(*args)
                clock = [0.]
                def sleep(seconds):
                    clock[0] += seconds
                with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                        patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                    result = session.close_gripper_to_contact(0.)
                self.assertEqual(result['completed'], accepted)
                self.assertEqual(result.get('contact_hold', False), accepted)
                self.assertEqual(session.motor.commands[-1], 53. if accepted else 59.)
                if accepted:
                    self.assertFalse(result['hold_target_met'])
                    self.assertTrue(result['requires_lift_verification'])
                    self.assertEqual(result['contact_acceptance'], 'stable_near_target')
                self.assertIsNone(session.fault)

    def test_folded_gripper_sweep_allows_only_unchanged_contact(self):
        guard = MotionRouteGuard.__new__(MotionRouteGuard)
        guard.bounds = SimpleNamespace(arm='right')
        guard.verify_scene = Mock()
        pose = [0.] * 6
        for side in ('left', 'right'):
            with self.subTest(side=side):
                guard.bounds.arm = side
                guard._check_state = Mock(side_effect=[.0041] * 5)
                guard.check_gripper_sweep(pose, 0., 4., fold_origin=pose)
                self.assertEqual(guard._check_state.call_count, 5)
        guard._check_state = Mock(side_effect=[.0041, .0042])
        with self.assertRaisesRegex(RuntimeError, 'increases modeled fold contact'):
            guard.check_gripper_sweep(pose, 0., 4., fold_origin=pose)
        guard._check_state = Mock()
        guard.check_gripper_sweep(pose, 0., 5., fold_origin=pose)
        self.assertTrue(all('fold_release_origin' not in call.kwargs
                            for call in guard._check_state.call_args_list))

    def test_stop_watcher_acknowledges_only_a_confirmed_hold(self):
        for confirmed in (True, False):
            with self.subTest(confirmed=confirmed), tempfile.TemporaryDirectory() as temporary:
                stop = Path(temporary) / 'stop'
                stop.touch()
                with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                    session = Session('right', stop)
                session.enabled = True
                session.motor = Mock()
                session.motor.sdk.GetJointErrorCode.return_value = [1] * 7
                session.lease = Mock(fault=None)
                session.watch_stop = Mock()
                session.watch_stop.wait.side_effect = [False, True]
                session.hold = Mock(return_value=confirmed)
                session.watch()
                self.assertTrue(session.paused)
                session.hold.assert_called_once_with()
                self.assertEqual(stop.with_suffix('.ack').exists(), confirmed)

    def test_short_translation_fault_retries_priority_stop_only_with_fresh_feedback(self):
        with tempfile.TemporaryDirectory() as temporary:
            stop = Path(temporary) / 'stop'
            stop.touch()
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', stop)
            session.enabled = True
            session.fault = 'Short translation runtime guard: measured corridor exceeded'
            session.state = 'fault'
            session.motor = Mock()
            session.watch_stop = Mock()
            session.watch_stop.wait.side_effect = [False, True]
            session.hold = Mock(return_value=True)
            session.watch()
            session.hold.assert_called_once_with()
            self.assertTrue(stop.with_suffix('.ack').exists())

    def test_short_translation_fault_never_acks_an_unconfirmed_hold(self):
        with tempfile.TemporaryDirectory() as temporary:
            stop = Path(temporary) / 'stop'
            stop.touch()
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', stop)
            session.enabled = True
            session.fault = 'Short translation runtime guard: measured corridor exceeded'
            session.state = 'fault'
            session.motor = Mock()
            session.watch_stop = Mock()
            session.watch_stop.wait.side_effect = [False, False, False, False, True]
            session.hold = Mock(return_value=False)
            session.watch()
            self.assertEqual(session.hold.call_count, 3)
            self.assertFalse(stop.with_suffix('.ack').exists())

    def test_lost_feedback_latches_fault_stop_after_estop(self):
        with tempfile.TemporaryDirectory() as temporary:
            stop = Path(temporary) / 'stop'
            stop.touch()
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', stop)
            session.enabled = True
            session.fault = 'Short translation runtime guard: measured corridor exceeded'
            session.motor = Mock()
            session.motor.measured_enabled_sample.side_effect = [ValueError('stale'),
                ([0.] * 7, [0.] * 7, [0.] * 7)]
            session.watch_stop = Mock()
            session.watch_stop.wait.side_effect = [False, False, True]
            session.hold = Mock()
            session.watch()
            self.assertTrue(session.fault_stop_feedback_lost)
            session.motor.measured_enabled_sample.assert_called_once_with()
            session.hold.assert_not_called()

    def test_unrelated_fault_does_not_retry_a_motor_command(self):
        with tempfile.TemporaryDirectory() as temporary:
            stop = Path(temporary) / 'stop'
            stop.touch()
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', stop)
            session.enabled = True
            session.fault = 'CAN feedback unavailable'
            session.motor = Mock()
            session.watch_stop = Mock()
            session.watch_stop.wait.side_effect = [False, True]
            session.hold = Mock()
            session.watch()
            session.hold.assert_not_called()
            session.motor.measured_enabled_sample.assert_not_called()

    def test_fold_release_exempts_only_short_known_self_contact(self):
        q = [0.] * 6
        expected = [SimpleNamespace(contact_body_1='link1', contact_body_2='link5')]
        other = [SimpleNamespace(contact_body_1='link1', contact_body_2='link6')]
        self.assertTrue(MotionRouteGuard._fold_release_contact(q, q, expected))
        self.assertFalse(MotionRouteGuard._fold_release_contact(q, q, other))
        opened = q.copy()
        opened[2] = math.radians(11)
        self.assertFalse(MotionRouteGuard._fold_release_contact(opened, q, expected))
        shifted = q.copy()
        shifted[3] = math.radians(1)
        self.assertFalse(MotionRouteGuard._fold_release_contact(shifted, q, expected))

    def test_fold_release_route_must_clear_contact_before_motion(self):
        guard = MotionRouteGuard.__new__(MotionRouteGuard)
        guard.max_step_rad = math.radians(20)
        guard.verify_scene = Mock()
        guard._check_state = Mock(return_value=True)
        start = [0.] * 6
        end = start.copy()
        end[2] = math.radians(10)
        with self.assertRaisesRegex(RuntimeError, 'never reaches'):
            guard.check_route([start, end], 8., fold_release_origin=start)
        guard._check_state.side_effect = [True, False]
        self.assertEqual(guard.check_route([start, end], 8., fold_release_origin=start), 2)

    def test_measured_fold_settle_accepts_only_reached_known_rest_contact(self):
        guard = MotionRouteGuard.__new__(MotionRouteGuard)
        guard.max_step_rad = math.radians(.25)
        guard.verify_scene = Mock()
        fold = [0.] * 6
        contacts = [SimpleNamespace(contact_body_1='link1', contact_body_2='link5')]
        # Recorded endpoint drift: J6 is outside the departure-only 0.5 degree
        # band, but the stationary rest meets the worker's 2 degree tolerance.
        endpoint = [math.radians(v) for v in [.08, -.15, .39, .02, -.03, -.64]]
        approach = [0., 0., math.radians(10), 0., 0., 0.]

        def check(q, stroke, *args, **kwargs):
            if math.degrees(q[2]) > 3:
                return False
            if guard._fold_release_contact(q, fold, contacts,
                                           kwargs.get('measured_fold_settle', False)):
                return True
            raise RouteCollision(q, [('link1', 'link5')])

        guard._check_state = Mock(side_effect=check)
        with self.assertRaises(RouteCollision):
            guard.check_route([approach, endpoint], 1., fold_release_origin=fold)
        self.assertGreater(guard.check_route([approach, endpoint], 1.,
                                            fold_release_origin=fold,
                                            measured_fold_settle=True), 30)
        with self.assertRaisesRegex(RuntimeError, 'never reaches'):
            guard.check_route([endpoint], 1., fold_release_origin=fold,
                              measured_fold_settle=True)
        excessive = endpoint.copy()
        excessive[5] = math.radians(-2.01)
        with self.assertRaisesRegex(ValueError, 'reached rest endpoint'):
            guard.check_route([approach, excessive], 1., fold_release_origin=fold,
                              measured_fold_settle=True)
        with self.assertRaises(ValueError):
            guard.check_route([approach, endpoint], 1., measured_fold_settle=True)

    def test_measured_fold_settle_does_not_allow_other_pairs_or_remote_poses(self):
        fold = [0.] * 6
        known = [SimpleNamespace(contact_body_1='link5', contact_body_2='link1')]
        other = known + [SimpleNamespace(contact_body_1='link1', contact_body_2='link6')]
        for degrees in ([0, 0, 0, 0, 0, -2.01], [0, 0, -2.01, 0, 0, 0],
                        [0, 0, 10.26, 0, 0, 0], [0, 2.01, 0, 0, 0, 0]):
            pose = list(map(math.radians, degrees))
            self.assertFalse(MotionRouteGuard._fold_release_contact(pose, fold, known, True))
        self.assertFalse(MotionRouteGuard._fold_release_contact(fold, fold, other, True))
        self.assertFalse(MotionRouteGuard._fold_release_contact(fold, fold, [], True))

    def test_tool_relative_delta_uses_measured_gripper_axes(self):
        import numpy as np
        transform = np.eye(4)
        transform[:3, 3] = [.2, -.1, .3]
        target = tool_relative_target(transform, [.05, 0, 0],
                                      {'forward_mm': 7, 'right_mm': 10,
                                       'up_mm': -3, 'spin_deg': 2})
        np.testing.assert_allclose(target['position_mm'], [257., -90., 297.])
        xyz, rotation = target_pose(target)
        np.testing.assert_allclose(xyz, [257, -90, 297])
        np.testing.assert_allclose(rotation[:, 0], [1, 0, 0], atol=1e-9)
        with self.assertRaisesRegex(ValueError, 'limited'):
            tool_relative_target(transform, [0, 0, 0], {'forward_mm': 26})

    def test_one_millimeter_feedback_overshoot_recovers_before_next_command(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.sample = Mock(side_effect=[([0.] * 6 + [81.], [0.] * 7),
                                               ([0.] * 6 + [79.], [0.] * 7)])
            session.current_monitor = Mock(limits=[SimpleNamespace(instant_sdk=5)] * 7)
            session.motor = Mock()
            session.motor.sample.return_value = ([0.] * 6 + [79.], [0.] * 7, [0.] * 7)
            session.command_gripper_stroke = Mock()
            session.wait_gripper_still = Mock()
            self.assertTrue(session.recover_operating_gripper())
            session.command_gripper_stroke.assert_called_once_with(78.)
            session.motor.event.assert_called_once()
            self.assertEqual(session.collision_stroke(81.), 80.)
            with self.assertRaisesRegex(RuntimeError, 'far outside'):
                session.collision_stroke(83.)

    def test_route_uses_bounded_stroke_during_feedback_overshoot(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.sample = Mock(return_value=([0.] * 6 + [81.], [0.] * 7))
            session.guard = Mock()
            session.motor = Mock()
            session.write = Mock()
            session.recover_operating_gripper = Mock(return_value=True)
            session.audio = Mock()
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.stream([[0.] * 6], 3.5)
            self.assertTrue(result['reached'])
            self.assertEqual(result['warning'], 'Gripper stroke returned inside 80 mm')
            self.assertTrue(all(call.args[1] == 80. for call in session.guard.check_route.call_args_list))

    def test_physical_overopen_is_bounded_and_clamped_for_collision_checks(self):
        angles = tuple(1.58 * index / 80 for index in range(81))
        stroke, excess = bounded_gripper_stroke(1.964, angles)
        self.assertEqual(stroke, 80.)
        self.assertAlmostEqual(excess, .384)
        with self.assertRaisesRegex(RuntimeError, 'recovery range'):
            bounded_gripper_stroke(2.1, angles)

    def test_fold_return_rechecks_approach_to_measured_endpoint(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', Path(temporary) / 'stop')
            start = [0., 0., .1, 0., 0., 0.]
            fold = [0.] * 6
            measured = [0., 0., .003, 0., 0., 0.]
            session.state = 'holding'
            session.sample = Mock(side_effect=[(start + [4.], [0.] * 7),
                                               (measured + [4.], [0.] * 7)] +
                                  [(measured + [4.], [0.] * 7)] * 6)
            session.guard = Mock()
            session.motor = Mock()
            session.audio = Mock()
            session.write = Mock()
            session.recover_operating_gripper = Mock(return_value=False)
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.stream([fold], 3.5, fold_contact_origin=fold)
            self.assertTrue(result['reached'])
            session.guard.check_route.assert_called_with([start, measured], 4.,
                                                        fold_release_origin=fold,
                                                        measured_fold_settle=True)
            self.assertTrue(all('measured_fold_settle' not in call.kwargs
                                for call in session.guard.check_route.call_args_list[:-1]))

    def test_overopen_recovery_stops_on_gripper_current(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.gripper = Mock()
            session.sample = Mock(return_value=([0.] * 6 + [80.], [0.] * 7))
            session.current_monitor = Mock(fault=None,
                                           limits=[SimpleNamespace(instant_sdk=5)] * 7)
            session.motor = Mock()
            session.motor.sample.return_value = ([0.] * 6 + [82.], [0.] * 7,
                                                 [0.] * 6 + [4.])
            with self.assertRaisesRegex(RuntimeError, 'current limit'):
                session.recover_overopen_gripper(.384)
            session.current_monitor.command.assert_called_once()
            session.motor.sample.return_value = ([0.] * 6 + [80.], [0.] * 7,
                                                 [0.] * 7)
            session.recover_overopen_gripper(.384)
            session.motor.event.assert_called_with('armfarm_gripper_overopen_recovered',
                                                   'Returned from 0.384 rad over operating endpoint')

    def test_joint_prelimit_blocks_motion_until_current_settles(self):
        current = [0.] * 7
        moving = [True]
        notices = []
        rx = [0]
        def read_rx():
            rx[0] += 1
            return rx[0]
        monitor = ActuatorCurrentMonitor('can0', lambda: current[:], read_rx,
                                         lambda *event: notices.append(event),
                                         is_moving=lambda: moving[0])
        current[3] = monitor.limits[3].instant_sdk * .81
        monitor.start()
        try:
            for _ in range(30):
                if monitor.soft_trip:
                    break
                import time
                time.sleep(.01)
            self.assertIn('J4', monitor.soft_trip)
            self.assertIsNone(monitor.fault)
            with self.assertRaises(JointCurrentPrelimit):
                monitor.command(lambda: None)
            moving[0] = False
            current[3] = 0.
            monitor.clear_prelimit()
            self.assertIsNone(monitor.soft_trip)
        finally:
            monitor.stop()

    def test_prelimit_recovery_rolls_back_opens_then_parks(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings',
                       return_value=('test', {'fold_deg_s': 3.5})):
                session = Session('left', Path(temporary) / 'stop')
            session.enabled = True
            session.confirmed_pose = [0.] * 6
            session.origin = [0.] * 6 + [40.]
            session.lease = Mock()
            session.sample = Mock(return_value=([.1] * 6 + [40.], [0.] * 7))
            session.hold = Mock(return_value=True)
            session.current_monitor = Mock(fault=None)
            session.guard = Mock()
            session.stream = Mock(return_value={'reached': True})
            session.command_gripper_stroke = Mock()
            session.command_gripper_stroke.side_effect = lambda _: setattr(
                session.sample, 'return_value', ([0.] * 6 + [80.], [0.] * 7))
            session.park_route = Mock(return_value=[[0.] * 6])
            session.motor = Mock()
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.recover_prelimit('J4 prelimit')
            self.assertTrue(result['parked'])
            self.assertEqual(session.stream.call_count, 2)
            session.command_gripper_stroke.assert_called_once_with(80.)
            self.assertEqual(session.state, 'fold')

    def test_park_uses_checked_direct_route_instead_of_move_history(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.sample = Mock(return_value=([.4] * 6 + [79.], [0.] * 7))
            session.origin = tuple([0.] * 6 + [79.])
            session.departure = [[.1] * 6, [.2] * 6]
            session.history = [[.3] * 6] * 30
            session.guard = Mock()
            self.assertEqual(session.park_route(), [[0.] * 6])
            self.assertEqual(session.guard.check_route.call_count, 2)

    def test_park_uses_checked_fold_corridor_when_direct_route_collides(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.sample = Mock(return_value=([.4] * 6 + [79.], [0.] * 7))
            session.origin = tuple([0.] * 6 + [79.])
            session.departure = [[.1] * 6, [.2] * 6]
            session.guard = Mock()
            session.guard.check_route.side_effect = [RouteCollision([.4] * 6, []), None, None]
            self.assertEqual(session.park_route(), [[.2] * 6, [.1] * 6, [0.] * 6])
            self.assertEqual(session.guard.check_route.call_count, 3)

    def test_park_refuses_motion_when_both_short_routes_collide(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', Path(temporary) / 'stop')
            session.sample = Mock(return_value=([.4] * 6 + [79.], [0.] * 7))
            session.origin = tuple([0.] * 6 + [79.])
            session.departure = [[.1] * 6, [.2] * 6]
            session.guard = Mock()
            session.guard.check_route.side_effect = RouteCollision([.4] * 6, [])
            with self.assertRaisesRegex(ValueError, 'No checked direct or fold-corridor'):
                session.park_route()
            self.assertEqual(session.guard.check_route.call_count, 2)

    def test_missing_cartesian_planner_rejects_enable_before_opening_motion_lease(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})), \
                    patch('metal_armfarm_worker.Path.home', return_value=root), \
                    patch('metal_armfarm_worker.StationMotionLease') as lease:
                session = Session('left', root/'stop')
                with self.assertRaisesRegex(ValueError, 'Cartesian planner is missing'):
                    session.execute(dict(operation='enable'))
                lease.assert_not_called()

    def test_partial_enable_is_distinct_from_a_motor_fault(self):
        arm = StationArm.__new__(StationArm)
        arm.feedback = Mock()
        arm.feedback.snapshot.return_value = ([1] * 5, None)
        arm.sdk = Mock()
        arm.sdk.GetJointErrorCode.return_value = [1] * 5 + [0, 0]
        with self.assertRaises(IncompleteEnabledFeedback):
            arm.sample()
        arm.sdk.GetJointErrorCode.return_value[-1] = 8
        with self.assertRaises(RuntimeError) as fault:
            arm.sample()
        self.assertNotIsInstance(fault.exception, IncompleteEnabledFeedback)

    def test_newer_stop_cannot_be_cleared_by_queued_resume(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'stop').touch()
            (root / 'stop-generation-left.json').write_text('2')
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('left', root / 'stop')
            session.enabled = True
            session.paused = True
            session.stream = Mock()
            with self.assertRaises(StaleStop):
                session.execute(dict(operation='park', resume_after_pause=True,
                                     expected_stop_generation=1))
            session.stream.assert_not_called()
            self.assertTrue((root / 'stop').exists())

    def test_session_lifecycle_with_fake_sdk_and_real_streamer(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            bus = 'can0'

            def __init__(self):
                self.q = [0.] * 6 + [79.]
                self.angles = tuple(range(81))
                self.sdk = self
                self.recording = Mock()
                self.power = False

            def disabled_pose(self):
                self.assert_disabled = not self.power
                return tuple(self.q)

            def sample(self):
                return tuple(self.q), (0.,) * 7, (0.,) * 7

            def target(self, joints):
                self.q[:6] = joints

            def enable(self):
                self.power = True

            def disable(self):
                self.power = False

            def SetGripperStroke(self, stroke, _speed):
                self.q[-1] = stroke

            def GetMotorCurrent(self):
                return [0.] * 7

            def GetRotorTemperature(self):
                return [25.] * 7

            def event(self, *_args):
                pass

        with tempfile.TemporaryDirectory() as temporary:
            settings = dict(broad_deg_s=7, fold_deg_s=3.5)
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', settings)):
                session = Session('left', Path(temporary) / 'stop')
            session.motor = Motor()
            session.origin = session.motor.disabled_pose()
            session.departure = [[.01] * 6]
            session.history = [list(session.origin[:6])]
            session.guard = Mock()
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.gripper = MetalStrokeGripper(session.motor)
            session.limits = [(-180, 180)] * 6
            session.audio = Mock(available=True)
            session.initialize = Mock()
            monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            monitor.command.side_effect = lambda call, *args: call(*args)
            def qualified_anchor(generation, *, commissioned_park=False):
                # This fixture exercises SDK streaming, not the passive receiver.
                # Real raw-frame settling/Stop/timeout coverage lives in
                # test_rental_prepare's post-enable anchor regressions.
                self.assertTrue(session.motor.power)
                self.assertIs(session.current_monitor,monitor)
                self.assertEqual(generation,0)
                session.park_confirmation=list(session.motor.q[:6])
                session.owner_prepared=not commissioned_park
                if commissioned_park:
                    session.origin=tuple(session.motor.q)
                    session.departure=session.checked_fold_departure(session.origin)
                    session.history=[list(session.origin[:6])]
                    session.confirmed_pose=list(session.origin[:6])
                    session.state='fold'
                    session.motor.recording.set_stage('fold')
            with patch('metal_armfarm_worker.read_peer', return_value=SimpleNamespace(overopen_rad=0)), \
                    patch('metal_armfarm_worker.ActuatorCurrentMonitor', return_value=monitor), \
                    patch('metal_armfarm_worker.threading.Thread'), \
                    patch('metal_armfarm_worker.time.sleep'), \
                    patch.object(session,'qualify_owner_park_anchor',side_effect=qualified_anchor) as qualify, \
                    patch.object(session.motor, 'sample', side_effect=[
                        IncompleteEnabledFeedback('Four CAN replies'),
                        session.motor.sample(), session.motor.sample()
                    ]) as startup_sample:
                session.execute(dict(operation='enable'))
                self.assertTrue(session.motor.power)
                qualify.assert_called_once_with(0)
                self.assertTrue(session.owner_prepared)
                session.motor.recording.set_stage.assert_called_with('fold')
                self.assertEqual(startup_sample.call_count, 3)
                startup_sample.side_effect = lambda: (tuple(session.motor.q), (0.,) * 7, (0.,) * 7)
                session.plan = Mock(return_value=dict(route=[[.01] * 6], target={}))
                result = session.execute(dict(operation='move', target={}))
                self.assertTrue(result['reached'])
                result = session.execute(dict(operation='gripper', opening=.5))
                self.assertEqual(result['stroke_mm'], 40)
                self.assertTrue(result['completed'])
                self.assertFalse(result['current_limited'])
                session.execute(dict(operation='park'))
                self.assertEqual(session.state, 'fold')
                self.assertFalse(session.owner_prepared)
                session.motor.recording.set_stage.assert_called_with('fold')
                session.execute(dict(operation='disable', operator_confirmed=True))
                self.assertFalse(session.motor.power)
                self.assertEqual(session.state, 'disabled')
                self.assertGreaterEqual(session.guard.check_route.call_count, 4)

    def test_close_stops_at_soft_current_then_eases_open(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            def __init__(self):
                self.stroke = 60.
                self.commands = []
                self.sdk = self

            def sample(self):
                current = 3.5 if self.stroke <= 55.5 else 3.2 if self.stroke <= 56 else 0.
                return ([0.] * 6 + [self.stroke], [0.] * 7,
                        [0.] * 6 + [current])

            def SetGripperStroke(self, stroke, _speed):
                self.commands.append(stroke)
                self.stroke = max(55., math.floor(stroke + .5)) if stroke < self.stroke else math.floor(stroke + .5)

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            with patch('metal_armfarm_worker.time.sleep') as delay:
                result = session.close_gripper_to_contact(20)
            self.assertEqual(min(session.motor.commands), 20)
            self.assertEqual(session.motor.commands[-1], 56)
            self.assertGreater(delay.call_count, 0)
            self.assertTrue(result['completed'])
            self.assertTrue(result['current_limited'])
            self.assertFalse(result['reached'])
            self.assertAlmostEqual(result['current_a'], 3.2)
            self.assertAlmostEqual(result['soft_limit_a'], 10 / 3)

    def test_slow_one_mm_step_does_not_fault_before_configured_settle_time(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 79.
                self.target = 79.
                self.samples_after_command = 0
                self.sdk = self

            def sample(self):
                if self.target != 79.:
                    self.samples_after_command += 1
                    if self.samples_after_command >= 90:
                        self.stroke = self.target
                return ([0.] * 6 + [self.stroke], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, _speed):
                self.target = stroke

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_step_settle_s': 8.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            clock = [0.]
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                    patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                result = session.close_gripper_to_contact(78.)
            self.assertGreater(clock[0], 1.5)
            self.assertTrue(result['completed'])
            self.assertEqual(result['stroke_mm'], 78.)

    def test_no_progress_returns_incomplete_without_latching_a_fault(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.commands = []
                self.sdk = self

            def sample(self):
                return ([0.] * 6 + [79.], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, speed):
                self.commands.append((stroke, speed))

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_step_settle_s': 2.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            clock = [0.]
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                    patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                result = session.close_gripper_to_contact(70.)
            self.assertEqual(session.motor.commands, [(70., 5), (70., 5), (79., 1)])
            self.assertFalse(result['completed'])
            self.assertFalse(result['reached'])
            self.assertEqual(result['stroke_mm'], 79.)
            self.assertIsNone(session.fault)

    def test_loaded_gripper_probes_bounded_setpoint_and_keeps_contact(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 79.
                self.target = 79.
                self.commands = []
                self.sdk = self

            def sample(self):
                if self.target == 0:
                    self.stroke = 58.
                    current = .6
                elif self.target < 58:
                    self.stroke = 58.
                    current = .35 + .3 * (58 - self.target)
                else:
                    current = .1
                return ([0.] * 6 + [self.stroke], [0.] * 7,
                        [0.] * 6 + [current])

            def SetGripperStroke(self, stroke, _speed):
                self.target = stroke
                self.commands.append(stroke)

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_step_settle_s': 2.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            clock = [0.]
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                    patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                result = session.close_gripper_to_contact(0.)
            self.assertTrue(result['completed'])
            self.assertTrue(result['contact_hold'])
            self.assertEqual(result['stroke_mm'], 58.)
            self.assertEqual(session.motor.commands[-1], 52.)
            self.assertGreaterEqual(result['current_a'], 2.)

    def test_loaded_probe_releases_when_current_does_not_build(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 79.
                self.target = 79.
                self.commands = []
                self.sdk = self

            def sample(self):
                if self.target < 58:
                    self.stroke = 58.
                current = .6 if self.target < 58 else .1
                return ([0.] * 6 + [self.stroke], [0.] * 7,
                        [0.] * 6 + [current])

            def SetGripperStroke(self, stroke, _speed):
                self.target = stroke
                self.commands.append(stroke)

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_step_settle_s': 2.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            clock = [0.]
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                    patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                result = session.close_gripper_to_contact(0.)
            self.assertFalse(result['completed'])
            self.assertEqual(min(session.motor.commands), 0.)
            self.assertEqual(session.motor.commands[-2:], [52., 58.])
            self.assertEqual(result['stroke_mm'], 58.)

    def test_free_air_uses_one_direct_slow_trajectory(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 80.
                self.commands = []
                self.sdk = self

            def sample(self):
                return ([0.] * 6 + [self.stroke], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, _speed):
                self.commands.append(stroke)
                self.stroke = stroke

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_ambient_step_mm': 2.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.close_gripper_to_contact(76.)
            self.assertEqual(session.motor.commands, [76.])
            self.assertTrue(result['completed'])

    def test_free_air_accepts_one_mm_shortfall_after_actual_motion(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 80.
                self.commands = []
                self.sdk = self

            def sample(self):
                return ([0.] * 6 + [self.stroke], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, _speed):
                self.commands.append(stroke)
                self.stroke = stroke + 1

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.close_gripper_to_contact(60.)
            self.assertEqual(session.motor.commands, [60.])
            self.assertTrue(result['completed'])
            self.assertTrue(result['reached'])
            self.assertEqual(result['stroke_mm'], 61.)

    def test_free_air_reissues_target_after_no_progress(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 80.
                self.commands = []
                self.sdk = self

            def sample(self):
                return ([0.] * 6 + [self.stroke], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, _speed):
                self.commands.append(stroke)
                if stroke == 74. and self.commands.count(74.) == 2:
                    self.stroke = 74.

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_ambient_step_mm': 2., 'gripper_step_settle_s': 2.})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.current_monitor = Mock(fault=None, soft_trip=None, limits=[SimpleNamespace(
                sdk_per_phase_amp=1, instant_a=5)] * 7)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            clock = [0.]
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), \
                    patch('metal_armfarm_worker.time.sleep', side_effect=sleep):
                result = session.close_gripper_to_contact(74.)
            self.assertEqual(session.motor.commands, [74., 74.])
            self.assertTrue(result['completed'])

    def test_open_tolerates_two_mm_transient_feedback_overshoot(self):
        from normalized_gripper import MetalStrokeGripper

        class Motor:
            sdk = None

            def __init__(self):
                self.stroke = 79.
                self.open_samples = 0
                self.sdk = self

            def sample(self):
                if self.stroke == 80.:
                    self.open_samples += 1
                    value = 81. if self.open_samples == 1 else 80.
                else:
                    value = self.stroke
                return ([0.] * 6 + [value], [0.] * 7, [0.] * 7)

            def SetGripperStroke(self, stroke, _speed):
                self.stroke = stroke

        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})):
                session = Session('right', Path(temporary) / 'stop')
            session.motor = Motor()
            session.gripper = MetalStrokeGripper(session.motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call, *args: call(*args)
            session.guard = Mock()
            session.limits = [(-180, 180)] * 6
            session.audio = Mock()
            session.enabled = True
            session.current_monitor = Mock(fault=None, soft_trip=None)
            session.current_monitor.command.side_effect = lambda call, *args: call(*args)
            with patch('metal_armfarm_worker.time.sleep'):
                result = session.execute(dict(operation='gripper', opening=1.))
            self.assertTrue(result['reached'])
            self.assertEqual(result['stroke_mm'], 80.)
            self.assertIsNone(session.fault)

    def test_orientation_is_explicit_and_tool_axis_points_down(self):
        import numpy as np
        target = dict(frame='wood', position_mm=[200, -180, 200],
                      orientation=dict(mode='downward', spin_deg=90))
        xyz, rotation = target_pose(target)
        self.assertEqual(xyz.tolist(), [200, -180, 200])
        self.assertTrue(np.allclose(rotation[:, 0], [0, 0, -1]))
        self.assertAlmostEqual(np.linalg.det(rotation), 1)
        with self.assertRaisesRegex(ValueError, 'orientation'):
            target_pose(dict(frame='wood', position_mm=[0, 0, 200]))

    def test_tilted_orientation_rotates_gripper_approach_axis(self):
        import numpy as np
        base = dict(frame='wood', position_mm=[200, -180, 200])
        for tilt, azimuth, expected in ((0, 0, [0, 0, -1]),
                                        (90, 0, [1, 0, 0]),
                                        (90, 90, [0, 1, 0]),
                                        (180, 0, [0, 0, 1])):
            _, rotation = target_pose({**base, 'orientation': {
                'mode': 'tilted', 'tilt_deg': tilt,
                'tilt_azimuth_deg': azimuth, 'spin_deg': 35}})
            self.assertTrue(np.allclose(rotation[:, 0], expected, atol=1e-8))
            self.assertTrue(np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8))
            self.assertAlmostEqual(np.linalg.det(rotation), 1)
            if tilt == 0:
                _, previous = target_pose({**base, 'orientation': {
                    'mode': 'downward', 'spin_deg': 35}})
                self.assertTrue(np.allclose(rotation, previous, atol=1e-8))
        with self.assertRaisesRegex(ValueError, 'tilt_deg'):
            target_pose({**base, 'orientation': {'mode': 'tilted', 'tilt_deg': 181,
                                                 'tilt_azimuth_deg': 0, 'spin_deg': 0}})

    def test_park_residual_preserves_recovery_history(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {'fold_deg_s': 3.5})):
                session = Session('left', Path(temporary) / 'stop')
            session.enabled = True
            session.origin = [0] * 6 + [79]
            session.history = [[0] * 6, [.1] * 6]
            session.state = 'holding'
            session.park_route = Mock(return_value=[[0] * 6])
            session.stream = Mock(return_value=dict(reached=False, endpoint_error_deg=3))
            session.recover_operating_gripper = Mock(return_value=False)
            session.execute(dict(operation='park'))
            self.assertEqual(session.state, 'holding')
            self.assertEqual(len(session.history), 2)

    def test_pause_requires_explicit_new_command(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch('metal_armfarm_worker.load_session_settings', return_value=('test', {'broad_deg_s': 7})):
                session = Session('left', Path(temporary) / 'stop')
            session.enabled = True
            session.paused = True
            session.plan = Mock(return_value=dict(route=[[0] * 6], target={}))
            session.stream = Mock(return_value=dict(reached=True))
            session.recover_operating_gripper = Mock(return_value=False)
            with self.assertRaisesRegex(ValueError, 'resume_after_pause'):
                session.execute(dict(operation='move', target={}))
            session.stream.assert_not_called()
            session.execute(dict(operation='move', target={}, resume_after_pause=True,
                                 expected_stop_generation=0))
            session.stream.assert_called_once()


if __name__ == '__main__':
    unittest.main()
