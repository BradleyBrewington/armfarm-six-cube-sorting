"""Station-facing gripper opening contract and MakerMods Metal adapter.

Opening is dimensionless: 0 is closed, 1 is open. Backends own the
conversion to their hardware units; callers never send motor positions.
"""

import math
from typing import Protocol


class GripperBackend(Protocol):
    def set_opening(self, opening: float) -> None:
        """Command a normalized opening in [0, 1]."""

    def opening_from_feedback(self, position: float) -> float:
        """Convert an opaque actuator position to normalized opening."""

    def at_opening(self, position: float, target: float) -> bool:
        """Check the backend's measured-position tolerance."""


class MetalStrokeGripper:
    """MakerMods Metal SDK gripper; stroke 0..80 mm, slowest SDK speed."""

    MAX_STROKE_MM = 80.0

    def __init__(self, sdk, velocity_ratio: int = 1):
        if not 1 <= velocity_ratio <= 10:
            raise ValueError("velocity_ratio must be in [1, 10]")
        self.sdk = sdk
        self.velocity_ratio = velocity_ratio

    @classmethod
    def stroke_for_opening(cls, opening: float) -> float:
        if not math.isfinite(opening) or not 0.0 <= opening <= 1.0:
            raise ValueError("gripper opening must be a finite number in [0, 1]")
        return opening * cls.MAX_STROKE_MM

    def set_opening(self, opening: float) -> None:
        stroke_mm = self.stroke_for_opening(opening)
        self.sdk.SetGripperStroke(stroke_mm, self.velocity_ratio)

    def opening_from_feedback(self, position: float) -> float:
        if not math.isfinite(position) or not 0.0 <= position <= self.MAX_STROKE_MM:
            raise ValueError("gripper stroke feedback outside [0, 80] mm")
        return position / self.MAX_STROKE_MM

    def at_opening(self, position: float, target: float) -> bool:
        self.stroke_for_opening(target)
        return abs(self.opening_from_feedback(position) - target) <= 2 / self.MAX_STROKE_MM
