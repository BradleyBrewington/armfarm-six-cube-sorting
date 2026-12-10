import json
import os
from pathlib import Path
import unittest

import numpy as np
from metal_kinematic_model import select_model
from metal_operating_bounds import LeftJawOperatingBounds
from metal_park_profiles import fold_departure_waypoints
from metal_pair_preview import preview, screen_stop_travel, subdivide


class PairPreviewTests(unittest.TestCase):
    def test_subdivision_preserves_corners(self):
        q = np.zeros(6)
        r = subdivide([q, q + .1, q], max_step_rad=.03)
        self.assertEqual(len(r), 9)
        self.assertTrue(np.allclose(r[4], q+.1))
        self.assertTrue(np.max(np.abs(np.diff(r, axis=0))) <= .03)

    @unittest.skipUnless(os.getenv("METAL_PAIR_SIM_PREVIEW"), "requires a saved pair plan")
    def test_saved_reach_requires_clearance_after_extra_stopping_travel(self):
        plan = json.loads(Path(os.environ["METAL_PAIR_SIM_PREVIEW"]).read_text())
        args = Path(os.environ["METAL_PAIR_PREVIEW_RUNTIME"]), plan["inputs"], plan["candidates"]
        zero = {s: [0.] * 6 for s in ("left", "right")}
        self.assertEqual(screen_stop_travel(*args, zero), plan["inter_arm"])
        modest = screen_stop_travel(*args, dict(zero, right=[.01] * 6))
        self.assertTrue(modest["separated"])
        self.assertLess(modest["minimum_box_gap_m"], plan["inter_arm"]["minimum_box_gap_m"])
        self.assertFalse(screen_stop_travel(*args, dict(zero, left=[1.] * 6))["separated"])
        for bounds in ({"left": [0.] * 6}, dict(zero, right=[0.] * 5),
                       dict(zero, left=[-.01] * 6), dict(zero, left=[float("nan")] * 6)):
            with self.subTest(bounds=bounds), self.assertRaises(ValueError):
                screen_stop_travel(*args, bounds)

    @unittest.skipUnless(os.getenv("METAL_PAIR_PREVIEW_RUNTIME"), "requires installed X0 models and IK helper")
    def test_offline_cartesian_targets_for_both_members(self):
        runtime = Path(os.environ["METAL_PAIR_PREVIEW_RUNTIME"])
        inputs = {}
        for side in ("left","right"):
            frame = runtime / (("" if side == "left" else "right-")+"camera-wood-frame-provisional.json")
            bounds = LeftJawOperatingBounds(frame,select_model(frame).sdk_urdf)
            start = [0.]*6
            q = np.asarray(fold_departure_waypoints(start)[-1])+np.deg2rad([0,0,3,0,0,0])
            goal = dict(frame="wood", position_mm=np.asarray(bounds.jaw_tip_wood_mm(q)).tolist(),
                        orientation=dict(mode="matrix",rotation=bounds.link6_transform_wood(q)[:3,:3].tolist()))
            inputs[side] = dict(start_rad=start, start_state="parked", target=goal, fixed_stroke_mm=79.,
                                joint_margin_rad=np.deg2rad([1]*6).tolist(), linear_margin_m=.005)
        receipt = preview(runtime,inputs)
        self.assertTrue(receipt["inter_arm"]["separated"], receipt["inter_arm"])
        for side, item in inputs.items():
            self.assertEqual(receipt["candidates"][side]["target"], item["target"])
            self.assertGreater(len(receipt["candidates"][side]["route"]),1)
        if os.getenv("METAL_PAIR_PREVIEW_RECEIPT"):
            Path(os.environ["METAL_PAIR_PREVIEW_RECEIPT"]).write_text(json.dumps(receipt,indent=2))
