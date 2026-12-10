"""Check one Cartesian pair preview in an isolated station MoveIt scene, without a motor session."""

import argparse
import json
from pathlib import Path

from metal_pair_preview import preview_digest
from metal_pair_barrier import prepare_member
from metal_kinematic_model import select_model
from metal_motion_guard import MotionRouteGuard
from metal_peer_state import PeerPose, other_arm


def check(side, frame, receipt):
    document = json.loads(receipt.read_text())
    digest = document.pop("preview_sha256")
    if preview_digest(document) != digest or document["inter_arm"]["separated"] is not True:
        raise ValueError("Expected an intact, separated inter-arm preview")
    member = document["inputs"][side]
    peer_side = other_arm(side)
    peer = document["inputs"][peer_side]
    peer_pose = PeerPose(peer_side, tuple(peer["start_rad"]), peer["fixed_stroke_mm"], "offline")
    pose = [*member["start_rad"], member["fixed_stroke_mm"]]
    request = dict(member=member, route=document["candidates"][side]["route"],
                   stage_id="offline", preview_sha256=digest)
    guard = MotionRouteGuard(frame, select_model(frame).sdk_urdf, offline_peer=peer_pose)
    try:
        result = prepare_member(side, request, lambda: (pose, [0.]*7), guard)
    finally:
        guard.close()
    return dict(arm=side, preview_sha256=digest, outward_samples=result["outward_samples"], return_samples=result["return_samples"],
                scope="Offline nominal route in the commissioned scene with the peer at its start")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=("left", "right"))
    parser.add_argument("frame", type=Path)
    parser.add_argument("receipt", type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.side, args.frame, args.receipt)))
