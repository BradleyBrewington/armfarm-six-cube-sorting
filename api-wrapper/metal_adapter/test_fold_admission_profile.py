"""Startup offsets are admission bounds, never a collision or motion waiver."""
import math
import unittest
from station.metal_adapter.emma_joint_profile import fold_issue, check_joint_limits


class FoldAdmissionTests(unittest.TestCase):
    def test_operator_parked_measured_offsets_fit_independent_admission(self):
        for pose in ([3.113,-.060,1.202,-4.387,.972,.598],
                     [-3.388,-.082,1.795,-7.055,.511,1.653]):
            self.assertIsNone(fold_issue(pose))

    def test_admission_still_rejects_outside_offsets_joint_limits_and_unknowns(self):
        for index,value in ((0,15.01),(1,-10.01),(1,2.71),(2,-2.76),(2,10.01),
                            (3,-30.01),(3,30.01),(4,30.01),(5,-135.01),(5,145.01)):
            q=[0.]*6;q[index]=value
            self.assertIsNotNone(fold_issue(q))
        for index in range(6):
            q=[0.]*6;q[index]=float('nan')
            self.assertIsNotNone(fold_issue(q))
        self.assertIsNotNone(fold_issue([0.]*5))
        with self.assertRaises(RuntimeError):check_joint_limits([math.radians(160)]+[0.]*5)
