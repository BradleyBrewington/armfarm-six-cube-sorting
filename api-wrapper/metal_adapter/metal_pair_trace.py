"""Replay software encoder traces with a moving peer in an isolated MoveIt scene."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from metal_kinematic_model import select_model
from metal_motion_guard import MotionRouteGuard
from metal_peer_state import PeerPose, other_arm


def trajectory(rows):
    stamps = np.asarray([row["sample_monotonic_time_second"] for row in rows], dtype=float)
    values = np.asarray([row["joint_position_radian"] for row in rows], dtype=float)
    if (len(stamps) < 2 or values.shape != (len(stamps),6) or not np.isfinite(stamps).all()
            or not np.isfinite(values).all() or not ((np.diff(stamps) > 0) & (np.diff(stamps) <= .15)).all()):
        raise ValueError("Invalid or discontinuous simulated encoder trace")
    return stamps, values


def replay(side, frame, trace):
    if trace["simulated"] is not True:
        raise ValueError("Expected a software simulation trace")
    sides = (side, other_arm(side))
    paths = {s:trajectory(trace["samples"][s]) for s in sides}
    first = max(t[0] for t,_ in paths.values())
    last = min(t[-1] for t,_ in paths.values())
    if first >= last:
        raise ValueError("Traces have no common interval")
    stamps = np.unique(np.concatenate([t[(t >= first) & (t <= last)] for t,_ in paths.values()]))
    poses = {s:np.array([np.interp(stamps, t, q[:,i]) for i in range(6)]).T
             for s,(t,q) in paths.items()}
    member,peer = [trace["inputs"][s] for s in sides]
    def peer_pose(q):
        return PeerPose(sides[1], tuple(q), peer["fixed_stroke_mm"], "offline")
    guard = MotionRouteGuard(frame,select_model(frame).sdk_urdf,offline_peer=peer_pose(poses[sides[1]][0]))
    try:
        clear = 0
        minimum = math.inf
        for a,b in zip(poses[side],poses[sides[1]]):
            exempt = guard.check_paired_sample(a.tolist(),member["fixed_stroke_mm"],peer_pose(b),
                                               fold_release_origin=member["start_rad"])
            clear += not exempt
            minimum = min(minimum, guard.check_camera_table(a))
        if not clear:
            raise ValueError("Trace never left modeled fold contact")
    finally:
        guard.close()
    return dict(arm=side, scenario=trace["scenario"], preview_sha256=trace["preview_sha256"],
                checked=len(stamps), clear_samples=clear, minimum_camera_table_mm=minimum,
                simulated_interval_s=float(last-first))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arm",choices=("left","right"))
    parser.add_argument("frame",type=Path)
    parser.add_argument("trace",type=Path)
    args = parser.parse_args()
    print(json.dumps(replay(args.arm,args.frame,json.loads(args.trace.read_text())),allow_nan=False))
