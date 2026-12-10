import threading
import unittest
from unittest.mock import Mock

from metal_pair_barrier import prepare_both, prepare_member


def run_preparation(plan, observations, guards, decline=None):
    barrier = threading.Barrier(2)
    def worker(request):
        side = request["arm"]
        barrier.wait(timeout=2)
        if side == decline:
            return dict(ok=False, error=dict(message="fixture rejected the route"))
        return dict(ok=True, result=prepare_member(side, request, observations[side], guards[side]))
    return prepare_both(plan, "stage-1", worker)


class PairBarrierTests(unittest.TestCase):
    def setUp(self):
        self.members = {side: dict(start_rad=[0.]*6, start_state="parked", fixed_stroke_mm=79.)
                        for side in ("left", "right")}
        self.guards = {side: Mock() for side in self.members}
        self.samples = {s: Mock(return_value=([0.]*6 + [79.], [0.]*7)) for s in self.members}
        self.plan = dict(stop_generations=dict(left=4, right=7),
                         preview=dict(preview_sha256="a"*64, inputs=self.members,
                                      candidates={s:dict(route=[[.1]*6]) for s in self.members}))

    def test_concurrent_ready_bound_to_both_checked_routes(self):
        members = run_preparation(self.plan, self.samples, self.guards)
        self.assertEqual(set(members), {"left","right"})
        for s in members:
            self.assertEqual(self.guards[s].check_route.call_count, 2)
            self.assertEqual(self.samples[s].call_count, 2)
            self.assertEqual(members[s]["stage_id"], "stage-1")

    def test_one_ready_worker_is_insufficient(self):
        with self.assertRaisesRegex(ValueError, "right"):
            run_preparation(self.plan, self.samples, self.guards, decline="right")
        self.assertEqual(self.guards["left"].check_route.call_count, 2)

    def test_late_gripper_or_joint_drift_rejects_preparation(self):
        for i in (0, 6):
            initial = [0.]*6 + [79.]
            moved = initial.copy()
            moved[i] += .05
            self.samples["right"].side_effect = [(initial,[0.]*7),(moved,[0.]*7)]
            with self.subTest(axis=i), self.assertRaises(ValueError):
                run_preparation(self.plan, self.samples, self.guards)

    def test_wrong_worker_ack_rejected(self):
        def wrong(request):
            return dict(ok=True,result=dict(ready=True,stage_id="stage-1",
                                            arm="left",preview_sha256="a"*64))
        with self.assertRaisesRegex(ValueError,"right"):
            prepare_both(self.plan, "stage-1", wrong)
