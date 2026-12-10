"""Select the station's analog playback device across installed PC models."""
import unittest
from unittest.mock import patch

from metal_motion_audio import analog_card


class AnalogCardTests(unittest.TestCase):
    def test_supported_realtek_codecs(self):
        for codec in ('ALC897', 'ALC222'):
            with self.subTest(codec=codec), patch(
                    'metal_motion_audio.Path.read_text',
                    return_value=f'00-00: {codec} Analog : playback 1 : capture 1\n'):
                self.assertEqual(analog_card(), 0)

    def test_nonzero_card_after_hdmi_and_capture_devices(self):
        listing = ('00-03: HDMI 0 : playback 1\n'
                   '02-00: USB Analog : capture 1\n'
                   '03-00: ALC222 Analog : playback 1 : capture 1\n')
        with patch('metal_motion_audio.Path.read_text', return_value=listing):
            self.assertEqual(analog_card(), 3)

    def test_no_analog_playback_remains_unavailable(self):
        with patch('metal_motion_audio.Path.read_text',
                   return_value='00-03: HDMI 0 : playback 1\n'):
            self.assertIsNone(analog_card())

    def test_missing_device_inventory_remains_unavailable(self):
        with patch('metal_motion_audio.Path.read_text', side_effect=OSError):
            self.assertIsNone(analog_card())


if __name__ == '__main__':
    unittest.main()
