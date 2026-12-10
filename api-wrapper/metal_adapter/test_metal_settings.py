import json
from pathlib import Path
import tempfile
import unittest

from metal_settings import DEFAULTS, read_profiles, validate_settings


class MetalSettingsTests(unittest.TestCase):
    def test_existing_profile_gets_default_slowdown_without_rewriting_it(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'profiles.json'
            legacy = {key: value for key, value in DEFAULTS.items()
                      if key not in {'gripper_max_temp_c',
                                     'gripper_slowdown_factor', 'gripper_step_settle_s',
                                     'gripper_close_timeout_s', 'gripper_open_timeout_s',
                                     'gripper_ambient_step_mm',
                                     'gripper_ambient_velocity_ratio'}}
            path.write_text(json.dumps({'active': 'Legacy',
                                        'profiles': {'Legacy': legacy}}))
            loaded = read_profiles(path)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_max_temp_c'], 50.)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_slowdown_factor'], .8)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_step_settle_s'], 8.)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_close_timeout_s'], 90.)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_open_timeout_s'], 90.)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_ambient_step_mm'], 2.)
            self.assertEqual(loaded['profiles']['Legacy']['gripper_ambient_velocity_ratio'], 5.)
            self.assertEqual(json.loads(path.read_text())['profiles']['Legacy'], legacy)

    def test_slowdown_is_bounded_and_not_a_gripper_command(self):
        self.assertEqual(validate_settings({**DEFAULTS,
            'gripper_slowdown_factor': 0})['gripper_slowdown_factor'], 0)
        with self.assertRaisesRegex(ValueError, 'slowdown'):
            validate_settings({**DEFAULTS, 'gripper_slowdown_factor': 1.1})

    def test_free_air_velocity_is_an_integer_sdk_ratio(self):
        with self.assertRaisesRegex(ValueError, 'whole-number'):
            validate_settings({**DEFAULTS, 'gripper_ambient_velocity_ratio': 2.5})

    def test_close_timeout_is_bounded(self):
        for value in (True, 0, 4.9, 181, float('inf')):
            with self.assertRaises(ValueError):
                validate_settings({**DEFAULTS, 'gripper_close_timeout_s': value})
        self.assertEqual(validate_settings({**DEFAULTS,'gripper_close_timeout_s':45})['gripper_close_timeout_s'],45)

    def test_open_timeout_is_bounded_without_changing_close_budget(self):
        for value in (True,0,4.9,181,float('inf')):
            with self.assertRaises(ValueError):validate_settings({**DEFAULTS,'gripper_open_timeout_s':value})
        values=validate_settings({**DEFAULTS,'gripper_open_timeout_s':30})
        self.assertEqual(values['gripper_open_timeout_s'],30)
        self.assertEqual(values['gripper_close_timeout_s'],90)

    def test_gripper_max_temp_is_bounded(self):
        for value in (True, 39.9, 70.1, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                validate_settings({**DEFAULTS, 'gripper_max_temp_c': value})
        self.assertEqual(
            validate_settings({**DEFAULTS, 'gripper_max_temp_c': 60})['gripper_max_temp_c'],
            60.0,
        )


if __name__ == '__main__':
    unittest.main()
