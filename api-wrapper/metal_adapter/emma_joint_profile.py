"""Common Emma joint configuration in the calibrated encoder frame."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROFILE = json.loads((ROOT / 'shared-joint-profile.json').read_text())
JOINT_LIMITS_DEG = tuple(tuple(bounds) for bounds in PROFILE['limits_deg'])
FOLD = PROFILE['fold']


def fold_issue(joints_deg):
    if len(joints_deg) != 6 or not all(map(math.isfinite, joints_deg)):
        return 'Fresh finite J1-J6 feedback required'
    try:
        check_joint_limits(tuple(map(math.radians, joints_deg)))
    except RuntimeError as exc:
        return str(exc)
    for index, angle in enumerate(joints_deg[:5], 1):
        name = f'j{index}'
        bound = FOLD[f'{name}_deg']
        if abs(angle) > bound + 1e-10:
            return f'{name.upper()} is {angle:.2f} degrees from zero; limit is {bound:g}'
    return None


def check_joint_limits(joints_rad):
    if len(joints_rad) != 6:
        raise ValueError('Expected six joint angles')
    for i, (position, (lo, hi)) in enumerate(zip(joints_rad, JOINT_LIMITS_DEG), 1):
        angle = math.degrees(position)
        if not math.isfinite(angle) or angle < lo - 1e-10 or angle > hi + 1e-10:
            raise RuntimeError(f'Shared joint limit rejected J{i}: {angle:.3f} degrees outside [{lo:g}, {hi:g}]')
