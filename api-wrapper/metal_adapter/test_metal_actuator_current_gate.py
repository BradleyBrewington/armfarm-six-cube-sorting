import time
import unittest

from metal_actuator_current_gate import (
    ActuatorCurrentGate,
    ActuatorCurrentMonitor,
    actuator_limits,
)
from metal_settings import DEFAULTS


class GripperTemperatureGateTests(unittest.TestCase):
    def setUp(self):
        self.limits = actuator_limits('can0', DEFAULTS)
        self.gripper = self.limits[6]

    def test_gripper_holds_above_rated_current_past_180s_when_cool(self):
        gate = ActuatorCurrentGate(self.gripper, max_temp_c=50.0)
        hold_sdk = 3.0 * self.gripper.sdk_per_phase_amp
        for t in (0.0, 15.0, 160.0, 200.0, 600.0):
            self.assertIsNone(gate.observe(hold_sdk, t, temp_c=42.0))
        self.assertIsNone(gate.fault)

    def test_gripper_instant_current_limit_still_faults_when_cold(self):
        gate = ActuatorCurrentGate(self.gripper, max_temp_c=50.0)
        event = gate.observe(self.gripper.instant_sdk, 0.0, temp_c=25.0)
        self.assertEqual(event[0], 'fault')
        self.assertIn('instant limit', event[1])

    def test_gripper_temperature_warning_hysteresis_and_fault(self):
        gate = ActuatorCurrentGate(self.gripper, max_temp_c=50.0)
        hold_sdk = 3.0 * self.gripper.sdk_per_phase_amp

        self.assertIsNone(gate.observe(hold_sdk, 0.0, temp_c=44.0))
        warn = gate.observe(hold_sdk, 1.0, temp_c=45.0)
        self.assertEqual(warn[0], 'temperature_high')
        self.assertIn('45 C', warn[1])

        # Does not re-warn while oscillating above the re-arm threshold (43 C).
        self.assertIsNone(gate.observe(hold_sdk, 2.0, temp_c=44.0))
        self.assertIsNone(gate.observe(hold_sdk, 3.0, temp_c=46.0))

        # Re-arms once cooled to <= max_temp_c - 7 (43 C).
        self.assertIsNone(gate.observe(hold_sdk, 4.0, temp_c=43.0))
        warn2 = gate.observe(hold_sdk, 5.0, temp_c=46.0)
        self.assertEqual(warn2[0], 'temperature_high')

        # Faults at the configured limit.
        fault = gate.observe(hold_sdk, 6.0, temp_c=50.0)
        self.assertEqual(fault[0], 'fault')
        self.assertIn('50 C', fault[1])
        self.assertEqual(gate.fault, fault[1])

    def test_invalid_temperature_feedback_faults(self):
        for bad in (None, float('nan'), float('inf'), True, '40'):
            with self.subTest(bad=bad):
                gate = ActuatorCurrentGate(self.gripper, max_temp_c=50.0)
                event = gate.observe(0.0, 0.0, temp_c=bad)
                self.assertEqual(event[0], 'fault')
                self.assertIn('temperature feedback', event[1])

    def test_monitor_applies_temp_gate_to_gripper_only_and_keeps_joint_timers(self):
        currents = [0.0] * 7
        temps = [25.0] * 7
        notices = []
        rx = [0]

        def read_rx():
            rx[0] += 1
            return rx[0]

        settings = {**DEFAULTS, 'gripper_max_temp_c': 55.0}
        monitor = ActuatorCurrentMonitor(
            'can0',
            lambda: currents[:],
            read_rx,
            lambda *event: notices.append(event),
            settings=settings,
            read_temperature=lambda: temps[:],
        )
        self.assertTrue(all(g.max_temp_c is None for g in monitor.gates[:6]))
        self.assertEqual(monitor.gates[6].max_temp_c, 55.0)

        # Gripper holds 3.0 A safely below 55 C, then faults at 55 C.
        currents[6] = 3.0 * monitor.limits[6].sdk_per_phase_amp
        temps[6] = 55.0
        monitor.start()
        try:
            for _ in range(40):
                if monitor.fault is not None:
                    break
                time.sleep(0.01)
            self.assertIsNotNone(monitor.fault)
            self.assertIn('Gripper temperature 55 C reached limit (55 C)', monitor.fault)
        finally:
            monitor.stop()

    def test_monitor_without_read_temperature_keeps_legacy_timed_gate(self):
        monitor = ActuatorCurrentMonitor(
            'can0',
            lambda: [0.0] * 7,
            lambda: 1,
            lambda *_: None,
        )
        self.assertIsNone(monitor.gates[6].max_temp_c)

    def test_monitor_faults_on_short_temperature_vector(self):
        rx = [0]

        def read_rx():
            rx[0] += 1
            return rx[0]

        monitor = ActuatorCurrentMonitor(
            'can0',
            lambda: [0.0] * 7,
            read_rx,
            lambda *_: None,
            read_temperature=lambda: [25.0] * 6,
        )
        monitor.start()
        try:
            for _ in range(40):
                if monitor.fault is not None:
                    break
                time.sleep(0.01)
            self.assertIsNotNone(monitor.fault)
            self.assertIn('seven actuator temperatures', monitor.fault)
        finally:
            monitor.stop()


if __name__ == '__main__':
    unittest.main()
