import os
from pathlib import Path
import unittest

import numpy as np
from metal_pair_clearance import ArmSweep, Sweep, assess, path_sweeps


def box(a,b):
    return Sweep(("tool",),np.array([[a,0.,0.]]),np.array([[b,1.,1.]]))


class PairClearanceTests(unittest.TestCase):
    def test_lagging_right_arm_intersects_left_second_segment(self):
        left = [box(0,1),box(1,2)]
        right = [box(1.8,2.8),box(2.8,3.8)]
        self.assertTrue(all(assess([a],[b])["separated"] for a,b in zip(left,right)))
        result = assess(left,right)
        self.assertFalse(result["separated"])
        self.assertEqual(result["segments"],[1,0])

    def test_separated_segments_report_minimum_gap(self):
        result = assess([box(0,1),box(1,2)],[box(3,4),box(4,5)])
        self.assertEqual(result["segment_pairs"],4)
        self.assertAlmostEqual(result["minimum_box_gap_m"],1)

    def test_contact_and_invalid_inputs_fail_closed(self):
        self.assertFalse(assess([box(0,1)],[box(1,2)])["separated"])
        for left in ([],[box(2,1)],[box(0,np.nan)]):
            with self.assertRaises(ValueError):
                assess(left,[box(2,3)])
        with self.assertRaises(ValueError):
            path_sweeps(None,[[0]*6]*2,joint_margin_rad=[-1]*6,linear_margin_m=0)

    @unittest.skipUnless(os.getenv("METAL_PAIR_PREVIEW_RUNTIME"), "Requires commissioned Metal geometry")
    def test_sweep_contains_direct_fk_with_independent_joint_errors(self):
        from metal_peer_scene import link_transforms

        runtime = Path(os.environ["METAL_PAIR_PREVIEW_RUNTIME"])
        rng = np.random.default_rng(19)
        for side, prefix in (("left", ""), ("right", "right-")):
            model = ArmSweep(side, runtime / (prefix + "camera-wood-frame-provisional.json"), 74)
            for _ in range(5):
                a, b = rng.uniform(-1, 1, (2, 6))
                margin = np.radians(np.full(6, 4.5))
                bound = model.sweep(a, b, margin, 0.)
                # Sample the entire joint box (including arbitrary corners),
                # larger than a linear segment with independent tracking error.
                for i in range(64):
                    delta = rng.choice([-1., 1.], 6) if i % 2 else rng.uniform(-1, 1, 6)
                    q = (a+b)/2 + delta * (abs(a-b)/2 + margin)
                    positions = dict(zip((f"joint{n}" for n in range(1,7)), q + model.model.offsets))
                    positions["joint7"] = -model.stroke/2000
                    tf = link_transforms(model.model.model, positions)
                    for n, (link, local) in enumerate(zip(model.links, model.boxes)):
                        frame = model.model.active_t_peer @ tf[link]
                        vertices = local @ frame[:3,:3].T + frame[:3,3]
                        self.assertTrue((vertices >= bound.low[n]).all() and (vertices <= bound.high[n]).all())
