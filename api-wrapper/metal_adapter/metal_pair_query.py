"""Read-only pair preview from measured disabled-parked or enabled stationary starts."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

from metal_pair_preview import preview
from metal_peer_state import read_peer, sdk_gripper_angles, verify_disabled_motors

SIDES = ("left", "right")


def snapshot(angles):
    samples = {}
    for side in SIDES:
        verify_disabled_motors(side)
        pose = read_peer(side, angles)
        if pose is None or pose.source != "measured" or pose.overopen_rad:
            raise ValueError(f"{side} requires fresh, in-range gripper and joint feedback")
        samples[side] = pose
    return samples


def check_scene(runtime, side, receipt, digest):
    process = subprocess.run(
        ["bash", str(runtime / "adapter/run-metal-armfarm-worker.sh"),
         side, "--offline-pair-scene", str(receipt)],
        text=True, stdout=subprocess.PIPE, check=True)
    for line in reversed(process.stdout.splitlines()):
        if line.startswith("{"):
            record = json.loads(line)
            if record.get("preview_sha256") == digest and record.get("arm") == side:
                return record
    raise ValueError(f"Missing {side} scene result for this preview")


def query(runtime, targets, parked_samples=None, payloads=None):
    if not isinstance(targets, dict) or set(targets) != set(SIDES):
        raise ValueError("Supply a Cartesian target for each of left and right")
    if payloads is not None:
        from metal_pair_payload import validate_payload
        if not isinstance(payloads, dict) or set(payloads) != set(SIDES) or parked_samples is None:
            raise ValueError("Both registered payloads and enabled holding samples are required")
        payloads = {side: validate_payload(value) for side, value in payloads.items()}
    angles = sdk_gripper_angles(Path.home() / "metal-python-ros/metal_sdk/native/can_manager.h")
    with (Path.home() / ".metal-pair-preview.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if parked_samples is None:
            parked_samples = {side: dict(start_rad=list(pose.joints_rad), fixed_stroke_mm=pose.stroke_mm)
                              for side, pose in snapshot(angles).items()}
            check_disabled = True
        else:
            check_disabled = False
        inputs = {}
        for side in SIDES:
            member = dict(parked_samples[side])
            member.setdefault("start_state", "parked")
            if payloads is not None:
                member["payload"] = payloads[side]
            inputs[side] = dict(target=targets[side], **member,
                                joint_margin_rad=[math.radians(4.5)] * 6, linear_margin_m=.005)
        result = preview(runtime, inputs)
        digest = result["preview_sha256"]
        report = dict(operation="plan-pair", executed=False, preview_sha256=digest,
                      inter_arm=result["inter_arm"], inputs=inputs,
                      scope="Measured-start preview at the worker tracking threshold plus a 5 mm geometry allowance. Gripper targets are preserved; grasp retention and stopping travel require qualification.")
        if not result["inter_arm"]["separated"]:
            return dict(report, planned=False)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "preview.json"
            path.write_text(json.dumps(result, allow_nan=False))
            with ThreadPoolExecutor(max_workers=2) as pool:
                jobs = {side: pool.submit(check_scene, runtime, side, path, digest) for side in SIDES}
                scenes = {side: jobs[side].result() for side in SIDES}
        if check_disabled:
            for side, pose in snapshot(angles).items():
                measured = parked_samples[side]
                if abs(measured["fixed_stroke_mm"] - pose.stroke_mm) > 1 or any(
                        abs(a-b) > math.radians(.5) for a,b in zip(measured["start_rad"], pose.joints_rad)):
                    raise ValueError(f"{side} measured start changed during planning")
        return dict(report, planned=True, scenes=scenes, candidates=result["candidates"])


if __name__ == "__main__":
    try:
        payload = json.load(sys.stdin)
        print(json.dumps(query(Path(sys.argv[1]), payload["targets"], payload.get("parked_samples"), payload.get("payloads")), allow_nan=False))
    except (ValueError, RuntimeError, OSError, subprocess.SubprocessError, KeyError, TypeError) as exc:
        print(json.dumps(dict(operation="plan-pair", planned=False, executed=False, error=str(exc))))
        sys.exit(1)
