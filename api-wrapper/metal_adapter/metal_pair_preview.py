"""Generate both Metal Cartesian IK candidates and screen their inter-arm clearance offline."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from emma_joint_profile import JOINT_LIMITS_DEG, check_joint_limits, fold_issue
from metal_armfarm_worker import cartesian_candidate
from metal_kinematic_model import select_model
from metal_operating_bounds import LeftJawOperatingBounds
from metal_pair_clearance import screen_paths
from metal_park_profiles import fold_departure_waypoints


PREVIEW_SCOPE = "offline Cartesian IK and inter-arm geometry; individual scenes and execution not verified"


def preview_digest(payload):
    encoded = json.dumps(payload, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def subdivide(route, max_step_rad=math.radians(2)):
    points = [np.asarray(route[0], dtype=float)]
    for endpoint in route[1:]:
        start, end = points[-1], np.asarray(endpoint, dtype=float)
        steps = max(1, math.ceil(np.max(abs(end-start)) / max_step_rad))
        if steps + len(points) > 257:
            raise ValueError("Candidate exceeds pair preview segment budget")
        points.extend(np.linspace(start, end, steps+1)[1:])
    return [point.tolist() for point in points]


def screen_stop_travel(runtime, inputs, candidates, stop_travel_rad):
    """Expand the checked routes by a stopping-travel bound in either direction at each joint."""
    paths = {}
    if set(stop_travel_rad) != {"left", "right"}:
        raise ValueError("Stopping travel is required for both arms")
    for side in ("left", "right"):
        item = inputs[side]
        travel, tracking = stop_travel_rad[side], item["joint_margin_rad"]
        if (len(travel) != 6 or len(tracking) != 6 or
                any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in (*travel, *tracking))):
            raise ValueError("Expected six finite nonnegative joint bounds per arm")
        paths[side] = dict(waypoints_rad=subdivide([item["start_rad"], *candidates[side]["route"]]),
                           fixed_stroke_mm=item["fixed_stroke_mm"], gripper_stroke_bounds_mm=item.get("gripper_stroke_bounds_mm"),
                           payload=item.get("payload"),
                           linear_margin_m=item["linear_margin_m"],
                           joint_margin_rad=[a + b for a, b in zip(tracking, travel)])
    return screen_paths(runtime, paths)


def preview(runtime, inputs):
    plans = {}
    for side in ("left", "right"):
        item = inputs[side]
        from metal_pair_payload import require_registered_load
        require_registered_load(item)
        frame = runtime / (("" if side == "left" else "right-") + "camera-wood-frame-provisional.json")
        model = select_model(frame)
        bounds = LeftJawOperatingBounds(frame, model.sdk_urdf)
        if bounds.arm != side:
            raise ValueError("Cartesian target frame belongs to the other arm")
        start = item["start_rad"]
        check_joint_limits(start)
        state = item["start_state"]
        if state not in ("parked", "holding"):
            raise ValueError("Specify a parked or holding start")
        if item.get("payload") is not None and state != "holding":
            raise ValueError("Registered payload requires a measured holding start, not parked exemptions")
        if state == "parked":
            issue = fold_issue(np.rad2deg(start))
            if issue:
                raise ValueError(f"{side} parked start: {issue}")
        departure = fold_departure_waypoints(start) if state == "parked" else []
        candidate = cartesian_candidate(side, frame, model.sdk_urdf, bounds, JOINT_LIMITS_DEG,
                                        item["target"], start, departure)
        for q in candidate["route"]:
            check_joint_limits(q)
        plans[side] = candidate
    result = screen_stop_travel(runtime, inputs, plans, {side: [0.] * 6 for side in plans})
    payload = dict(inputs=inputs, candidates=plans, inter_arm=result,
                   scope=PREVIEW_SCOPE)
    payload["preview_sha256"] = preview_digest(payload)
    return payload


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path)
    parser.add_argument("--runtime", required=True, type=Path)
    args = parser.parse_args()
    receipt = preview(args.runtime, json.loads(args.inputs.read_text()))
    print(json.dumps(receipt, allow_nan=False))
    raise SystemExit(0 if receipt["inter_arm"]["separated"] else 1)
