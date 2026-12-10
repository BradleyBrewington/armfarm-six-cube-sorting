"""Zero-frame admission, unbiased Cartesian targeting, and nominal parking."""

import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from emma_joint_profile import check_joint_limits, fold_issue
from metal_armfarm_worker import Session


class SharedZeroProfileTests(unittest.TestCase):
    def test_fold_accepts_independent_start_offsets_inside_shared_joint_limits(self):
        import itertools
        self.assertIsNone(fold_issue([0.] * 6))
        for pose in itertools.product((-15., 15.), (-10., 2.7), (-2.75, 10.),
                                      (-30., 30.), (-30., 30.), (-135., 145.)):
            self.assertIsNone(fold_issue(pose))
        for pose in ([0., 0., 5.5, 9.3, 0., 0.],
                     [.4777, -.0055, -.1482, .313, 1.3561, 2.5311],
                     [1.3781, -.0055, -2.2017, 10.1848, 1.3342, 2.5311]):
            self.assertIsNone(fold_issue(pose))
        for index, outside in ((0, 15.01), (1, -10.01), (2, 10.01),
                               (3, -30.01), (3, 30.01), (4, 30.01)):
            pose = [0.] * 6
            pose[index] = outside
            self.assertIn('J'+str(index+1), fold_issue(pose))
        for index in range(6):
            pose = [0.] * 6
            pose[index] = float('nan')
            self.assertIn('finite', fold_issue(pose))
        self.assertIn('finite', fold_issue([0.] * 5))

    def test_fold_admission_does_not_expand_shared_motor_limits(self):
        for index, outside in ((1, 2.71), (2, -2.76), (5, -135.01), (5, 145.01)):
            pose = [0.] * 6
            pose[index] = outside
            self.assertIn('Shared joint limit', fold_issue(pose))

    def test_admitted_offset_still_requires_forward_and_reverse_route_checks(self):
        with tempfile.TemporaryDirectory() as directory:
            for side in ('left', 'right'):
                with self.subTest(side=side), patch(
                        'metal_armfarm_worker.load_session_settings',
                        return_value=('test', {})):
                    session = Session(side, Path(directory) / 'stop')
                    session.guard = Mock()
                    pose = list(map(math.radians, [12., -5., 5.5, 9.3, 20., 60.])) + [0.]
                    departure = session.checked_fold_departure(pose)
                    self.assertEqual(session.guard.check_route.call_count, 2)
                    forward, reverse = session.guard.check_route.call_args_list
                    self.assertEqual(forward.args[0], [pose[:6]] + departure)
                    self.assertEqual(reverse.args[0], list(reversed(forward.args[0])))
                    session.guard.check_route.side_effect = RuntimeError('collision')
                    with self.assertRaisesRegex(RuntimeError, 'collision'):
                        session.checked_fold_departure(pose)

    def test_normal_joint_limits_still_apply_outside_fold_admission(self):
        check_joint_limits([0.] * 6)
        for index, outside in ((0, 159.1), (2, -2.76), (5, 145.1)):
            pose = [0.] * 6
            pose[index] = math.radians(outside)
            with self.assertRaisesRegex(RuntimeError, 'Shared joint limit rejected'):
                check_joint_limits(pose)

    def test_both_sides_target_the_requested_jaw_point_without_legacy_correction(self):
        with tempfile.TemporaryDirectory() as directory:
            home = Path(directory)
            (home/'left-touch-calibration.json').write_text('{}')
            legacy = Mock()
            legacy.corrected_target.side_effect = lambda xyz, _: (np.array(xyz) + 30, [30]*3, None)
            for side, bearing in (('left', 90), ('right', -90)):
                for spin in (90., 270.):
                    with self.subTest(side=side, spin=spin), \
                            patch('metal_armfarm_worker.load_session_settings', return_value=('test', {})), \
                            patch('metal_armfarm_worker.Path.home', return_value=home), \
                            patch.dict(sys.modules, {'left_touch_correction': legacy}):
                        session = Session(side, home/'stop')
                        session.state = 'holding'
                        session.limits = [(-180, 180)] * 6
                        session.sample = Mock(return_value=([0.]*6 + [79.], [0.]*7))
                        session.guard = Mock()
                        session.guard.bounds.model_offsets_rad = np.zeros(6)
                        session.urdf = home/'model.urdf'
                        wood_t_base = np.eye(4)
                        wood_t_base[:3, :3] = Rotation.from_euler('z', bearing, degrees=True).as_matrix()
                        wood_t_base[:3, 3] = [(-.3 if side == 'left' else .3), -.45, .005]
                        tip = np.array([.16735, 0., 0.])
                        session.frame_path = home/(side+'.json')
                        session.frame_path.write_text(json.dumps({
                            'wood_T_'+side+'_base': wood_t_base.tolist(),
                            side+'_link6_T_jaw_midpoint_translation_m': tip.tolist(),
                        }))
                        requested = [(-350. if side == 'left' else 350.), -150., 170.]
                        target = dict(frame='wood', position_mm=requested,
                                      orientation=dict(mode='downward', spin_deg=spin))
                        with patch('metal_armfarm_worker.subprocess.run', return_value=SimpleNamespace(
                                returncode=0, stdout='solution_joint_rad [0,0,0,0,0,0]', stderr='')) as solver:
                            plan = session.plan(target)
                        pose = np.array(list(map(float, solver.call_args.args[0][-6:])))
                        base_t_tool = np.eye(4)
                        base_t_tool[:3, :3] = Rotation.from_euler('xyz', pose[3:]).as_matrix()
                        base_t_tool[:3, 3] = pose[:3]
                        actual = (wood_t_base @ base_t_tool @ np.r_[tip, 1])[:3] * 1000
                        np.testing.assert_allclose(actual, requested, atol=1e-7)
                        self.assertEqual(plan['correction_mm'], [0., 0., 0.])
            legacy.corrected_target.assert_not_called()

    def test_park_targets_zero_from_a_nonzero_supported_start_on_both_sides(self):
        with tempfile.TemporaryDirectory() as directory:
            for side in ('left', 'right'):
                with self.subTest(side=side), \
                        patch('metal_armfarm_worker.load_session_settings', return_value=('test', {'fold_deg_s': 3.5})):
                    session = Session(side, Path(directory)/(side+'-stop'))
                    session.enabled = True
                    session.state = 'holding'
                    session.origin = (.1, .01, .06, -.12, .02, .03, 79.)
                    session.recover_operating_gripper = Mock()
                    session.park_route = Mock(return_value=[[0.]*6])
                    session.stream = Mock(return_value={'reached': True})
                    session.motor = Mock()
                    # This test covers the nominal command target. Real passive
                    # commissioning/turnover is exercised by test_measured_park_origin.
                    session.qualify_owner_park_anchor = Mock()
                    result = session.execute({'operation': 'park'})
                    session.park_route.assert_called_once_with([0.]*6)
                    self.assertEqual(session.stream.call_args.kwargs['fold_contact_origin'], [0.]*6)
                    self.assertEqual(result['fold_target_deg'], [0.]*6)
                    session.qualify_owner_park_anchor.assert_called_once_with(0,commissioned_park=True)
                    self.assertEqual(session.state, 'holding','Only successful passive qualification may publish fold')
                    session.motor.measured_enabled_sample.assert_not_called()


if __name__ == '__main__':
    unittest.main()
