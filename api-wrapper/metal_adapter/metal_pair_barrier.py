"""Two-worker readiness checks for a broker-owned Metal pair plan."""
import math
import os
import time

from metal_pair_payload import payload_scope, check_payload_route, require_registered_load
from concurrent.futures import ThreadPoolExecutor

SIDES = ("left", "right")


def check_start(sample, start_rad, fixed_stroke_mm, stroke_bounds_mm=None):
    joints, velocities = sample
    if (len(joints) != 7 or len(velocities) != 7 or len(start_rad) != 6
            or not all(math.isfinite(v) for v in (*joints, *velocities, *start_rad))):
        raise ValueError("Incomplete pair starting feedback")
    if any(abs(v) >= .02 for v in velocities):
        raise ValueError("Arm is moving at the staged pair start")
    if any(abs(j - q) > math.radians(.5) for j, q in zip(joints, start_rad)):
        raise ValueError("Arm has moved from the checked pair start")
    from metal_pair_coordinator import CheckedPath
    checked = CheckedPath([start_rad, start_rad], [math.radians(.5)]*6,
                          fixed_stroke_mm, stroke_bounds_mm)
    checked.check(joints[:6], joints[6])


def prepare_member(side, request, sample, guard):
    member = request["member"]
    require_registered_load(member)
    check_start(sample(), member["start_rad"], member["fixed_stroke_mm"], member.get("gripper_stroke_bounds_mm"))
    # JSON stage metadata uses lists; CheckedPath execution uses immutable tuples.
    # Present one canonical waypoint type to the ordinary route guard.
    route = [list(point) for point in (member["start_rad"], *request["route"])]
    if member["start_state"] not in ("parked", "holding"):
        raise ValueError("Pair start must be parked or holding")
    origin = route[0] if member["start_state"] == "parked" else None
    if len(route) < 2:
        raise ValueError("Empty pair trajectory")
    options = dict(fold_release_origin=origin)
    if member.get("gripper_stroke_bounds_mm") is not None:
        options["gripper_stroke_bounds_mm"] = member["gripper_stroke_bounds_mm"]
    if member.get("payload") is not None and member["start_state"] != "holding":
        raise ValueError("Loaded preparation cannot use parked contact exemptions")
    with payload_scope(guard, member.get("payload")):
        check_payload_route(guard, member, route)
        outward = guard.check_route(route, member["fixed_stroke_mm"], **options)
        returning = guard.check_route(route[::-1], member["fixed_stroke_mm"], **options)
    check_start(sample(), member["start_rad"], member["fixed_stroke_mm"], member.get("gripper_stroke_bounds_mm"))
    return dict(ready=True, arm=side, worker_pid=os.getpid(), stage_id=request["stage_id"],
                preview_sha256=request["preview_sha256"], measured_monotonic_s=time.monotonic(),
                outward_samples=outward, return_samples=returning)


def prepare_both(plan, stage_id, send):
    """Dispatch preparations concurrently. Neither message permits a setpoint."""
    preview = plan["preview"]
    digest = preview["preview_sha256"]
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {}
        for side, peer in zip(SIDES, reversed(SIDES)):
            request = dict(arm=side, operation="_prepare_pair_member", stage_id=stage_id,
                           preview_sha256=digest, member=preview["inputs"][side],
                           expected_stop_generation=plan["stop_generations"][side],
                           route=preview["candidates"][side]["route"],
                           peer_member=preview["inputs"][peer], peer_route=preview["candidates"][peer]["route"],
                           peer_stop_generation=plan["stop_generations"][peer])
            jobs[side] = pool.submit(send, request)
        members = {}
        for side, job in jobs.items():
            response = job.result()
            record = response.get("result", {})
            if (response.get("ok") is not True or record.get("ready") is not True
                    or record.get("arm") != side or record.get("stage_id") != stage_id
                    or record.get("preview_sha256") != digest):
                detail = response.get("error", {}).get("message", "mismatched worker acknowledgement")
                raise ValueError(f"{side} pair preparation failed: {detail}")
            members[side] = record
    return members
