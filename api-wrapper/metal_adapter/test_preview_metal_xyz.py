"""Offline native regression tests; these never open CAN or a controller.

Set METAL_PREVIEW_BINARY and METAL_PREVIEW_URDF on a configured SDK host.
"""
import os
from pathlib import Path
import subprocess
import unittest


@unittest.skipUnless(os.environ.get('METAL_PREVIEW_BINARY') and
                     os.environ.get('METAL_PREVIEW_URDF'),
                     'Requires the compiled helper and SDK URDF')
class PreviewRegressionTests(unittest.TestCase):
    seed = [-0.41004228591918945, -1.618607997894287,
            1.0039753913879395, -0.9393887519836426,
            0.003928661346435547, -1.9655003547668457]
    # This is a Link6 pose in base coordinates, not a fingertip command.
    downward_pose = [.215, -.0938, .19500019650602635,
                     -1.5707963267948963, 1.5707963267948966, 0.]

    def run_preview(self, seed, pose):
        binary = Path(os.environ['METAL_PREVIEW_BINARY']).resolve(strict=True)
        urdf = Path(os.environ['METAL_PREVIEW_URDF']).resolve(strict=True)
        return subprocess.run([str(binary), str(urdf),
                               *map(str, seed), *map(str, pose)],
                              capture_output=True, text=True, timeout=15)

    def test_exactly_downward_pose_avoids_euler_roundtrip_rejection(self):
        result = self.run_preview(self.seed, self.downward_pose)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('solution_joint_rad', result.stdout)
        self.assertIn('OFFLINE ONLY', result.stdout)

    def test_unreachable_pose_remains_rejected(self):
        result = self.run_preview(self.seed, [10., 10., 10., 0., 0., 0.])
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('solution_joint_rad', result.stdout)

    def test_out_of_bounds_seed_remains_rejected(self):
        result = self.run_preview([100., *self.seed[1:]], self.downward_pose)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Seed outside SDK command limits', result.stderr)


if __name__ == '__main__':
    unittest.main()
