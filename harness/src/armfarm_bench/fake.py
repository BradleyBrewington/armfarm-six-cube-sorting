"""Deterministic software fixture. Never accesses a device or network."""

import asyncio
import base64
import hashlib
import io
import time

from PIL import Image, ImageDraw

from .transport import PUBLIC_OPERATIONS, ArmError


class FakeStation:
    def __init__(self, duration=0.25):
        self.duration = duration
        self.generation = {"left": 0, "right": 0}
        self.active = {"left": False, "right": False}
        self.positions = {side: [0.0, 0.0, 100.0] for side in self.active}
        self.opening = {side: 1.0 for side in self.active}
        self.serial = asyncio.Lock()
        self.history = []
        self.receipts = {}
        picture = Image.new("RGB", (320, 240), "#233449")
        ImageDraw.Draw(picture).text((20, 100), "SIMULATED ARM STATION", fill="white")
        buffer = io.BytesIO()
        picture.save(buffer, format="JPEG")
        self.jpeg = buffer.getvalue()

    async def request(self, arm, operation, values, request_id, timeout):
        self.history.append((time.monotonic(), arm, operation, request_id))
        if operation == "capabilities":
            return {
                "protocol_version": 1,
                "operations": sorted(PUBLIC_OPERATIONS),
                "position_frame": "wood",
                "position_units": "mm",
                "gripper_units": "normalized_opening",
                "simulation": True,
                "orientations": ["downward", "maintain", "tilted", "matrix"],
                "synchronized_gripper_start": True,
                "maintain_orientation_protocol": 1,
                "read_api_protocol": 1,
                "pixel_projection_protocol": 1,
                "scheduling": "independent enabled sessions; one motion operation at a time",
                "source_revision": "fake-v1",
                "cameras": [
                    {"id": "overhead", "format": "image/jpeg"},
                    {"id": f"wrist_{arm}", "format": "image/jpeg"},
                ],
            }
        if operation == "telemetry":
            return {
                "available": True,
                "source_revision": "fake-v1",
                "os_boot_id": "fake-boot",
                "sdk_header_sha256": "fake-sdk",
                "simulation": True,
            }
        if operation == "observe":
            return {
                "arm": arm,
                "state": "moving" if self.active[arm] else "holding",
                "fresh": True,
                "age_seconds": 0.0,
                "simulation": True,
                "position_mm": self.positions[arm],
                "joints_rad": [0.0] * 6,
                "gripper": {"opening": self.opening[arm]},
                "warnings": [],
                "stop_generation": self.generation[arm],
                "resume_required": False,
                "motors": [
                    {
                        "id": i,
                        "connected": True,
                        "status": 1,
                        "faults": [],
                        "age_seconds": 0.0,
                        "velocity_rad_s": 0.0,
                    }
                    for i in range(1, 8)
                ],
            }
        if operation == "camera_frame":
            offset, length = values.get("offset", 0), values.get("length", 32768)
            part = self.jpeg[offset : offset + length]
            return {
                "available": True,
                "camera_id": values["camera_id"],
                "frame_id": "fake-frame-" + values["camera_id"],
                "offset": offset,
                "length": len(part),
                "total_bytes": len(self.jpeg),
                "sha256": hashlib.sha256(self.jpeg).hexdigest(),
                "data_base64": base64.b64encode(part).decode(),
                "receive_unix_s": time.time(),
                "exposure_time_known": False,
            }
        if operation == "project_pixel":
            return {"position_mm": [0.0, 0.0, values["height_mm"]], "simulation": True}
        if operation == "stop":
            self.generation[arm] += 1
            self.active[arm] = False
            return {"stopped": True, "stop_generation": self.generation[arm]}
        if operation == "plan":
            return {"planned": True, "target": values["target"], "simulation": True}
        if operation not in {"move", "gripper"}:
            raise ArmError("unsupported", "Unknown fake operation")
        if request_id in self.receipts:
            return self.receipts[request_id]
        generation = self.generation[arm]
        async with self.serial:
            if generation != self.generation[arm]:
                raise ArmError("stale_stop", "Stop superseded queued movement")
            self.active[arm] = True
            try:
                deadline = time.monotonic() + self.duration
                while time.monotonic() < deadline:
                    if generation != self.generation[arm]:
                        raise ArmError("stale_stop", "Stop superseded movement")
                    await asyncio.sleep(min(0.01, self.duration or 0.01))
                if generation != self.generation[arm]:
                    raise ArmError("stale_stop", "Stop superseded movement")
                if operation == "move":
                    self.positions[arm] = values["target"]["position_mm"]
                else:
                    self.opening[arm] = values["opening"]
                result = {
                    "completed": True,
                    "simulation": True,
                    "position_mm": self.positions[arm],
                    "gripper": {"opening": self.opening[arm]},
                }
                self.receipts[request_id] = result
                return result
            finally:
                self.active[arm] = False
