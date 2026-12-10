"""Offline inter-arm clearance for two piecewise-linear joint paths in the wood frame.

Checks every combination of path segments. A positive result covers modeled
inter-arm geometry only; fixtures, individual routes and execution guards are separate.
"""
from dataclasses import dataclass
from itertools import product
from types import SimpleNamespace

import numpy as np

from metal_peer_scene import PeerCollisionGeometry, link_transforms
from metal_peer_state import PeerPose


def corners(low, high):
    return np.array(list(product(*zip(low, high))))


@dataclass(frozen=True)
class Sweep:
    names: tuple
    low: np.ndarray
    high: np.ndarray


class ArmSweep:
    def __init__(self, side, frame, stroke_mm, payload=None):
        peer = PeerPose(side, (0.,) * 6, stroke_mm, "offline")
        model = PeerCollisionGeometry(peer, SimpleNamespace(wood_t_base=np.eye(4)), frame)
        model.build(peer)
        self.model = model
        self.stroke = stroke_mm
        base = model.active_t_peer
        if (not np.allclose(base[3], [0, 0, 0, 1]) or
                not np.allclose(base[:3,:3].T @ base[:3,:3], np.eye(3), atol=1e-7, rtol=0)
                or np.linalg.det(base[:3,:3]) <= 0):
            raise ValueError("Expected a rigid wood-to-base transform")
        self.links = list(model.mesh_links) + ["link6"]
        boxes = []
        for mesh in model.meshes:
            v = np.array([[p.x, p.y, p.z] for p in mesh.vertices])
            boxes.append(corners(v.min(axis=0), v.max(axis=0)))
        c = np.array(model.camera["center_link6_m"])
        half = np.array(model.primitives[0].dimensions) / 2
        boxes.append(corners(c-half, c+half))
        self.boxes = boxes
        self.names = tuple(model.mesh_links) + ("wrist_camera",)
        if payload is not None:
            from metal_pair_payload import validate_payload, inflated_dimensions
            payload = validate_payload(payload)
            c = np.array(payload['center_link6_m'])
            half = np.array(inflated_dimensions(payload))/2
            self.links.append('link6')
            self.boxes.append(corners(c-half, c+half))
            self.names += ('held_registered_box',)
        joints = {j.find("child").get("link"): j for j in model.model.findall("joint")}
        self.ancestors = {}
        for link in self.links:
            cursor = link
            axes = []
            while cursor != "base_link":
                joint = joints[cursor]
                kind = joint.get("type")
                if kind == "revolute":
                    index = [f"joint{i}" for i in range(1, 7)].index(joint.get("name"))
                    axis = np.array(joint.find("axis").get("xyz").split(), dtype=float)
                    if axis.shape != (3,) or not np.isclose(np.linalg.norm(axis), 1.):
                        raise ValueError("Expected a unit revolute axis")
                    axes.append((index, cursor, axis / np.linalg.norm(axis)))
                elif kind not in ("fixed", "prismatic"):
                    raise ValueError("Unsupported joint in swept geometry")
                elif kind == "prismatic":
                    mimic = joint.find("mimic")
                    if joint.get("name") != "joint7" and (mimic is None or mimic.get("joint") != "joint7"):
                        raise ValueError("Expected fixed-stroke gripper geometry")
                cursor = joint.find("parent").get("link")
            self.ancestors[link] = axes

    def sweep(self, a, b, joint_margin, linear_margin):
        center = (a+b)/2
        positions = {f"joint{i}": q for i,q in enumerate(center+self.model.offsets, 1)}
        positions["joint7"] = -self.stroke/2000
        tf = link_transforms(self.model.model, positions)
        uncertainty = abs(a-b)/2 + joint_margin
        poses = {name: self.model.active_t_peer @ pose for name, pose in tf.items()}
        low, high = [], []
        for link, local in zip(self.links, self.boxes):
            pose = poses[link]
            vertices = local @ pose[:3,:3].T + pose[:3,3]
            # Telescope rotations from root to tip. Earlier ancestor rotations
            # rigidly transform both the current axis and vertex, preserving
            # their distance. Each arc is bounded by its midpoint radius times
            # its angle, regardless of the other joints' errors.
            pad = np.full(len(vertices), linear_margin + 1e-8)
            for index, child, axis in self.ancestors[link]:
                frame = poses[child]
                radii = np.linalg.norm(np.cross(vertices - frame[:3,3], frame[:3,:3] @ axis), axis=1)
                pad += radii * uncertainty[index]
            low.append((vertices - pad[:, None]).min(axis=0))
            high.append((vertices + pad[:, None]).max(axis=0))
        return Sweep(self.names, np.array(low), np.array(high))


def assess(left, right):
    """Return a conservative lower bound or the first pair of unresolved link boxes."""
    if not left or not right or len(left)*len(right) > 65536:
        raise ValueError("Empty or oversized paired sweep")
    best = float("inf")
    for side in (left,right):
        for s in side:
            if (not s.names or s.low.shape != (len(s.names),3) or s.low.shape != s.high.shape
                    or not np.isfinite(s.low).all() or not np.isfinite(s.high).all()
                    or (s.low > s.high).any()):
                raise ValueError("Invalid segment bounds")
    for i, a in enumerate(left):
        for j, b in enumerate(right):
            gap = np.maximum(a.low[:,None,:]-b.high, b.low-a.high[:,None,:])
            distances = np.linalg.norm(np.maximum(0., gap), axis=2)
            x,y = np.unravel_index(distances.argmin(), distances.shape)
            if distances[x,y] <= 1e-8:
                return dict(separated=False, segments=[i,j], links=[a.names[x], b.names[y]])
            best = min(best, float(distances[x,y]))
    return dict(separated=True, minimum_box_gap_m=best, segment_pairs=len(left)*len(right))


def path_sweeps(model, path, *, joint_margin_rad, linear_margin_m):
    path = np.asarray(path, dtype=float)
    margin = np.asarray(joint_margin_rad, dtype=float)
    if (path.ndim != 2 or path.shape[1] != 6 or not 2 <= len(path) <= 1025
            or not np.isfinite(path).all() or (abs(path) > 2*np.pi).any()
            or margin.shape != (6,) or not np.isfinite(margin).all() or (margin < 0).any()
            or not np.isfinite(linear_margin_m) or linear_margin_m < 0):
        raise ValueError("Invalid joint path or uncertainty envelope")
    return [model.sweep(a,b,margin,linear_margin_m) for a,b in zip(path,path[1:])]


def screen_paths(runtime, document):
    sweeps = []
    for side in ("left", "right"):
        item = document[side]
        filename = ("" if side == "left" else "right-") + "camera-wood-frame-provisional.json"
        from metal_pair_coordinator import CheckedPath
        checked = CheckedPath(item["waypoints_rad"], item["joint_margin_rad"],
                              item["fixed_stroke_mm"], item.get("gripper_stroke_bounds_mm"))
        bounds = []
        for stroke in sorted(set(checked.stroke_bounds)):
            model = ArmSweep(side, runtime / filename, stroke, item.get("payload"))
            bounds.append(path_sweeps(model, item["waypoints_rad"],
                                     joint_margin_rad=item["joint_margin_rad"],
                                     linear_margin_m=item["linear_margin_m"]))
        # Joint7 and its mimic are prismatic: endpoints bound all intermediate
        # jaw geometry at every six-joint path/error sample.
        sweeps.append([Sweep(group[0].names, np.minimum.reduce([s.low for s in group]),
                            np.maximum.reduce([s.high for s in group]))
                       for group in zip(*bounds)])
    result = assess(*sweeps)
    return result


def main():
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, help="JSON with left/right paths, fixed stroke and explicit margins")
    parser.add_argument("--runtime", required=True, type=Path, help="Commissioned metal-runtime directory")
    args = parser.parse_args()
    document = json.loads(args.paths.read_text())
    result = screen_paths(args.runtime, document)
    result["scope"] = "offline inter-arm clearance only"
    print(json.dumps(result, allow_nan=False))
    return 0 if result["separated"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
