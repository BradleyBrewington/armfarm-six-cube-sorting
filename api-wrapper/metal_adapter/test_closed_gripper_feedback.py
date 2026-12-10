"""Closed encoder-bin fixtures; no SDK construction, queries or motor writes."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from metal_peer_state import read_peer
from metal_session_recording import normalize_motor_feedback
from metal_station_arm import StationArm
from monitor.metal_can import decode_reply

BOOT = '11111111-1111-4111-8111-111111111111'
ANGLES = (.002,) + tuple(.002 + 1.58 * i / 80 for i in range(1, 81))


def frames(code=0x7fff, *, status=1, stamp=99.99):
    result = {i:(stamp, bytes((status << 4 | i, 0x80, 0, 0x80, 0, 0, 25, 23)))
              for i in range(1, 8)}
    # Exact capture payload at code 0x7fff: 177fff7ff7ff1a17.
    result[7] = (stamp, bytes((status << 4 | 7, code >> 8, code & 255, 0x7f, 0xf7, 0xff, 26, 23)))
    return result


class ClosedGripperFeedbackTests(unittest.TestCase):
    def normalize(self, raw):
        return normalize_motor_feedback('can0', raw, ANGLES, decode_reply, BOOT, now=100., monotonic=1000.)

    def test_actual_stable_closed_code_qualifies_without_rewriting_raw_angle(self):
        # The capture's 13,341 enabled replies all used code 0x7fff.
        sample = self.normalize(frames())
        measured = (0x7fff / 65535 * 2 - 1) * 6.28
        self.assertAlmostEqual(measured, -6.28 / 65535)
        self.assertEqual(sample['gripper']['stroke_mm'], 0.)
        self.assertEqual(sample['gripper']['opening'], 0.)
        self.assertEqual(sample['gripper']['position_rad'], measured)
        self.assertEqual(sample['motors'][6]['position_rad'], measured)
        self.assertEqual(sample['motors'][6]['raw_reply_hex'], frames()[7][1].hex())
        self.assertEqual(sample['motors'][6]['received_unix_time_second'], 99.99)

    def test_every_closed_interval_bin_maps_monotonically_without_rewriting_angle(self):
        first_table_code = round((ANGLES[0] / 6.28 + 1) / 2 * 65535)
        openings = []
        for code in range(0x7fff, first_table_code + 1):
            with self.subTest(code=code):
                sample = self.normalize(frames(code))
                openings.append(sample['gripper']['opening'])
                self.assertEqual(sample['gripper']['stroke_mm'], 0.)
                self.assertEqual(sample['gripper']['position_rad'], (code / 65535 * 2 - 1) * 6.28)
        self.assertEqual(openings, sorted(openings))
        code = round((.001 / 6.28 + 1) / 2 * 65535)
        self.assertEqual(self.normalize(frames(code))['gripper']['stroke_mm'], 0.)
        # Negative values beyond quantized physical zero remain invalid.
        for angle in (-.05, -.001):
            code = round((angle / 6.28 + 1) / 2 * 65535)
            with self.subTest(angle=angle), self.assertRaises(ValueError):self.normalize(frames(code))
        with self.assertRaises(ValueError):self.normalize(frames(0x7ffe))

    def test_midrange_and_open_out_of_range_behavior_is_preserved(self):
        angle = ANGLES[40];code = round((angle / 6.28 + 1) / 2 * 65535)
        self.assertEqual(self.normalize(frames(code))['gripper']['stroke_mm'], 40.)
        for angle in (ANGLES[-1] + .01, 2.):
            code = round((angle / 6.28 + 1) / 2 * 65535)
            with self.subTest(angle=angle), self.assertRaises(ValueError):self.normalize(frames(code))

    def test_closed_zero_does_not_relax_freshness_power_or_fault_requirements(self):
        for defect in ('stale', 'future', 'missing', 'mixed', 'fault'):
            raw = frames()
            if defect == 'stale':raw[7] = (99.84, raw[7][1])
            elif defect == 'future':raw[7] = (100.01, raw[7][1])
            elif defect == 'missing':raw.pop(7)
            elif defect == 'mixed':raw[7] = (99.99, bytes((7,)) + raw[7][1][1:])
            else:raw[7] = (99.99, bytes((0x87,)) + raw[7][1][1:])
            with self.subTest(defect=defect), self.assertRaises(ValueError):self.normalize(raw)

    def test_strict_clean_start_peer_check_accepts_closed_interval_not_negative_bin(self):
        first_table_code = round((ANGLES[0] / 6.28 + 1) / 2 * 65535)
        for code in range(0x7fff, first_table_code + 1):
            with patch('metal_peer_state.read_motor_replies', return_value={i:b for i,(_,b) in frames(code,status=0).items()}) as read:
                pose = read_peer('left', ANGLES, require_gripper_range=True)
            self.assertFalse(pose.enabled);self.assertEqual(pose.stroke_mm, 0.)
            read.assert_called_once_with('left')
        with patch('metal_peer_state.read_motor_replies', return_value={i:b for i,(_,b) in frames(0x7ffe,status=0).items()}):
            with self.assertRaises(ValueError):read_peer('left', ANGLES, require_gripper_range=True)

    def test_post_enable_measured_feedback_uses_same_qualified_raw_sample_once(self):
        motor = StationArm.__new__(StationArm);motor.bus = 'can0'
        motor.recording = SimpleNamespace(feedback_decoder=decode_reply, gripper_angles=ANGLES,
                                         provenance={'os_boot_id':BOOT})
        motor.feedback = Mock();motor.feedback.raw_snapshot.return_value = frames()
        with patch('metal_station_arm.time.time', return_value=100.), \
                patch('metal_station_arm.time.monotonic', return_value=1000.):
            positions, velocities, currents = motor.measured_enabled_sample()
        self.assertEqual(positions[6], 0.)
        self.assertTrue(all(math.isfinite(x) for x in (*positions, *velocities, *currents)))
        motor.feedback.raw_snapshot.assert_called_once_with()

    def test_telemetry_recorder_publishes_closed_sample_and_original_raw_reply(self):
        from test_metal_feedback_recording import FeedbackRecordingTests
        provider = Mock(return_value=frames())
        recorder = FeedbackRecordingTests().recorder(provider);recorder.gripper_angles = ANGLES
        with patch('metal_session_recording.time.time', return_value=100.), \
                patch('metal_session_recording.time.monotonic', return_value=1000.):
            row = recorder._sample_row(None, False)
        self.assertIsNone(row['motor_feedback_error_detail'])
        self.assertEqual(row['motor_feedback']['gripper']['stroke_mm'], 0.)
        self.assertEqual(row['motor_feedback']['motors'][6]['raw_reply_hex'], frames()[7][1].hex())
        provider.assert_called_once_with()

    def test_qualified_bridge_accepts_retained_raw_zero_without_schema_or_angle_rewrite(self):
        from test_metal_feedback_observation import FeedbackObservationTests
        fixture = FeedbackObservationTests();fixture.setUp();self.addCleanup(fixture.doCleanups)
        sample = normalize_motor_feedback('can0', frames(stamp=999.95), ANGLES, decode_reply,
            fixture.expected['os_boot_id'], now=1000., monotonic=2000.)
        row = dict(fixture.row, motor_feedback=sample)
        result = fixture.qualified(row)
        self.assertTrue(result['fresh'])
        self.assertEqual(result['gripper']['stroke_mm'], 0.)
        self.assertEqual(result['gripper']['position_rad'], sample['motors'][6]['position_rad'])


if __name__ == '__main__':unittest.main()
