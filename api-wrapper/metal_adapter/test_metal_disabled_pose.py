"""Disabled-state proof from real decoded reply fixtures; no SDK or CAN I/O."""
import unittest
from unittest.mock import Mock, patch

from metal_peer_state import PartialPeerFeedback, PeerPose
from metal_station_arm import StationArm


class DisabledPoseTests(unittest.TestCase):
    def setUp(self):
        self.arm = StationArm.__new__(StationArm)
        self.arm.arm = 'left'
        self.arm.angles = tuple(i * .02 for i in range(81))
        self.arm.sdk = Mock()

    def replies(self, statuses):
        return {i: bytes(((status << 4) | i, 0x80, 0, 0x80, 0, 0, 25, 26))
                for i, status in enumerate(statuses, 1)}

    def test_all_seven_disabled_return_measured_pose(self):
        with patch('metal_peer_state.read_motor_replies', return_value=self.replies([0] * 7)):
            measured = self.arm.disabled_pose()
        self.assertEqual(len(measured), 7)
        self.assertAlmostEqual(measured[0], (32768 / 65535 * 2 - 1) * 6.28)

    def test_uniform_enabled_cannot_confirm_disabled(self):
        with patch('metal_peer_state.read_motor_replies', return_value=self.replies([1] * 7)):
            with self.assertRaisesRegex(RuntimeError, 'all seven motors'):
                self.arm.disabled_pose()

    def test_mixed_power_does_not_confirm_disabled(self):
        with patch('metal_peer_state.read_motor_replies', return_value=self.replies([0] * 6 + [1])):
            with self.assertRaisesRegex(PartialPeerFeedback, 'transitioning motor power'):
                self.arm.disabled_pose()

    def test_partial_feedback_does_not_confirm_disabled(self):
        with patch('metal_peer_state.read_motor_replies', return_value=self.replies([0] * 6)):
            with self.assertRaisesRegex(PartialPeerFeedback, '6/7 motors'):
                self.arm.disabled_pose()

    def test_no_feedback_does_not_confirm_disabled(self):
        with patch('metal_peer_state.read_motor_replies', return_value={}):
            with self.assertRaisesRegex(RuntimeError, 'No disabled motor feedback'):
                self.arm.disabled_pose()

    def test_unknown_power_proof_does_not_confirm_disabled(self):
        pose = PeerPose('left', (0.,) * 6, 0., 'measured', enabled=None)
        with patch('metal_station_arm.read_peer', return_value=pose):
            with self.assertRaisesRegex(RuntimeError, 'all seven motors'):
                self.arm.disabled_pose()

    def test_lost_gripper_off_retries_only_off_until_fresh_disabled(self):
        mixed = self.replies([0] * 6 + [1])
        off = self.replies([0] * 7)
        with patch('metal_peer_state.read_motor_replies', side_effect=[mixed, off]) as read, \
                patch('metal_station_arm.time.sleep'):
            self.arm.disable()
        self.assertEqual(read.call_count, 2)
        self.assertEqual(self.arm.sdk.SetEnableArm.call_args_list,
                         [unittest.mock.call(False), unittest.mock.call(False)])
        self.assertEqual(self.arm.sdk.mock_calls,
                         [unittest.mock.call.SetEnableArm(False)] * 2)

    def test_persistent_mixed_or_enabled_or_partial_replies_fail_bounded(self):
        for statuses in ([0] * 6 + [1], [1] * 7, [0] * 6, []):
            with self.subTest(statuses=statuses):
                self.arm.sdk.reset_mock()
                with patch('metal_peer_state.read_motor_replies', return_value=self.replies(statuses)) as read, \
                        patch('metal_station_arm.time.sleep'):
                    with self.assertRaises(RuntimeError):
                        self.arm.disable()
                self.assertEqual(read.call_count, 3)
                self.assertEqual(self.arm.sdk.mock_calls,
                                 [unittest.mock.call.SetEnableArm(False)] * 3)

    def test_already_off_succeeds_with_one_off_write_and_actual_proof(self):
        with patch('metal_peer_state.read_motor_replies', return_value=self.replies([0] * 7)) as read, \
                patch('metal_station_arm.time.sleep'):
            self.arm.disable()
        self.assertEqual(read.call_count, 1)
        self.arm.sdk.SetEnableArm.assert_called_once_with(False)

    def test_sdk_exception_does_not_claim_disable_or_suppress_error(self):
        self.arm.sdk.SetEnableArm.side_effect = OSError('transport failed')
        with patch('metal_peer_state.read_motor_replies') as read:
            with self.assertRaises(OSError):
                self.arm.disable()
        read.assert_not_called()
        self.arm.sdk.SetEnableArm.assert_called_once_with(False)


if __name__ == '__main__':
    unittest.main()
