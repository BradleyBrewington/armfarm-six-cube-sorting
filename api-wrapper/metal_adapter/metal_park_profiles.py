"""Observed disabled left-arm folds for the two wrist mount configurations."""

import math


PARK_REFERENCES_DEG = {
    'tag': [1.2683, 7.2090, 0.0604, 6.0560, 2.5201, -15.5325],
    'wrist-camera': [4.1673, 7.2090, 1.5648, -0.4887, 4.0355, -2.7178],
}


def matches_park_mount(joints_rad, mount, tolerance_deg=2.0):
    reference = PARK_REFERENCES_DEG[mount]
    if len(joints_rad) != 6 or any(not math.isfinite(value) for value in joints_rad):
        return False
    return all(abs(math.degrees(value)-expected) <= tolerance_deg
               for value, expected in zip(joints_rad, reference))


def matches_startup_mount(joints_rad, mount):
    """Recognize a supported fold before an explicit guarded HOME."""
    reference = PARK_REFERENCES_DEG[mount]
    if len(joints_rad) != 6 or any(not math.isfinite(value) for value in joints_rad):
        return False
    tolerances = [5.0, 2.0, 3.0, 9.0, 60.0, 60.0] if mount == 'wrist-camera' else [2.0]*6
    return all(abs(math.degrees(value)-expected) <= tolerance
               for value, expected, tolerance in zip(joints_rad, reference, tolerances))


def fold_departure_waypoints(park_q):
    """Build the fold corridor from the measured park pose in radians."""
    waypoints = []
    for j2, j3_delta in (
        (park_q[1], 10), (park_q[1], 20),
        (park_q[1] - math.radians(5), 20),
        (park_q[1] - math.radians(10), 20),
        (park_q[1] - math.radians(15), 20),
        (math.radians(-10), 20), (math.radians(-10), 30),
        (math.radians(-10), 40), (math.radians(-10), 50),
    ):
        point = list(park_q)
        point[1] = j2
        point[2] += math.radians(j3_delta)
        waypoints.append(point)
    return waypoints
