from __future__ import annotations

import asyncio
import base64
import hashlib
import io
import time
from uuid import uuid4

from .config import StationConfig, TrialConfig
from .fake import FakeStation
from .geometry import operator_geometry
from .protocol import ADMIN_OPERATIONS
from .transport import ArmError, OperatorTransport, ProtectedTransport


def compact(value: dict):
    """Preserve decisions and outcomes while moving provenance into the journal."""
    omitted = {
        "adapter_source_sha256",
        "source_revision",
        "sdk_header_sha256",
        "feedback_source_sha256",
        "recording_path",
        "recording_session_id",
        "worker_pid",
        "worker_starttime",
        "os_boot_id",
        "raw_reply_hex",
        "received_unix_time_second",
        "sample_unix_time_second",
        "data_base64",
        "route",
    }

    def clean(item):
        if isinstance(item, dict):
            return {k: clean(v) for k, v in item.items() if k not in omitted}
        if isinstance(item, list):
            return [clean(v) for v in item]
        return item

    result = clean(value)
    if isinstance(result.get("motors"), list):
        motors = result.pop("motors")
        result.pop("joints_deg", None)
        result["enabled_motors"] = (
            sum(
                m.get("connected") is True and type(m.get("status")) is int and m["status"] == 1
                for m in motors
            )
            if result.get("fresh") is True
            else None
        )
        result["motor_faults"] = [
            {key: m[key] for key in ("id", "connected", "status", "faults") if key in m}
            for m in motors
            if m.get("connected") is not True or m.get("status") != 1 or m.get("faults")
        ]
    return result


def observation_problem(value, max_age):
    age = value.get("age_seconds")
    if value.get("fresh") is not True or type(age) not in (int, float) or not 0 <= age <= max_age:
        return "stale_or_missing_feedback"
    if value.get("resume_required") is True or value.get("broker_reset", {}).get("needed") is True:
        return "operator_recovery_required"
    if value.get("state") in {"inactive", "disabled", "faulted", "fault", "stopped"}:
        return "arm_not_ready"
    motors = value.get("motors")
    if not isinstance(motors, list) or len(motors) != 7:
        return "enabled_motor_feedback_missing"
    if any(
        type(m.get("age_seconds")) not in (int, float) or not 0 <= m["age_seconds"] <= max_age
        for m in motors
    ):
        return "stale_or_missing_feedback"
    if any(
        m.get("connected") is not True
        or type(m.get("status")) is not int
        or m["status"] != 1
        or m.get("faults")
        for m in motors
    ):
        return "motor_not_ready"
    return None


class Station:
    def __init__(self, config: StationConfig, journal=None, fake=None):
        self.config, self.journal = config, journal
        self.fake = fake or (
            FakeStation(config.fake_motion_s) if config.backend == "fake" else None
        )
        self.transports = {
            arm: (
                OperatorTransport(
                    endpoint, arm, config.endpoints.get("right" if arm == "left" else "left")
                )
                if config.backend == "operator"
                else ProtectedTransport(endpoint)
            )
            for arm, endpoint in config.endpoints.items()
        }
        self.capabilities = {}
        self.frames = {}
        self.frame_data = {}
        # Native operator admission uses a short-lived station ownership lock.
        # Keep state queries from racing each other; cameras/local helpers still
        # overlap, and no read waits behind the long-running motion-job lock.
        self.operator_reads = asyncio.Lock()

    async def call(self, arm, operation, values=None, request_id=None):
        request_id = request_id or uuid4().hex
        values = values or {}
        timeout = (
            self.config.rpc_timeout_s
            if operation
            in {
                "move",
                "gripper",
                "plan",
                "go",
                "leave_parking_spot",
                "nudge",
                "nudge_plan",
                "nudge_move",
                "rotate",
                "rotate_plan",
                "park",
                "plan_pair",
                "stage_pair",
                "execute_pair",
                "gripper_pair",
                *ADMIN_OPERATIONS,
            }
            else self.config.read_timeout_s
        )
        if self.journal:
            self.journal.write(
                "api_request", arm=arm, operation=operation, request_id=request_id, arguments=values
            )
        if operation in {"go", "leave_parking_spot", "nudge"}:
            preview_op, move_op = (
                ("nudge_plan", "nudge_move") if operation == "nudge" else ("plan", "move")
            )
            preview_values = {k: v for k, v in values.items() if k in {"target", "adjustment"}}
            preview = await self.call(arm, preview_op, preview_values, request_id + "-preview")
            if preview.get("planned") is False or preview.get("ok") is False:
                raise ArmError("plan_rejected", "Preview rejected; no movement was submitted")
            receipt = await self.call(arm, move_op, values, request_id)
            result = {"planned": True, "executed": True, "preview": preview, "receipt": receipt}
            for key in ("reached", "completed", "outcome_unknown", "error", "ok", "timed_out"):
                if key in receipt:
                    result[key] = receipt[key]
        elif self.fake:
            result = await self.fake.request(arm, operation, values, request_id, timeout)
        elif operation in {"guide", "contract"} and self.config.backend != "operator":
            caps = await self.call(arm, "capabilities")
            key = "agent_guide" if operation == "guide" else "interface_contract"
            result = caps.get(key)
            if not isinstance(result, dict):
                raise ArmError(
                    "unsupported", "The bound API does not provide this commissioned document"
                )
            selected = values.get("contract_operation")
            if selected:
                result = {
                    **result.get("operations", {}),
                    **result.get("client_expansions", {}),
                }.get(selected)
                if not isinstance(result, dict):
                    raise ArmError("unsupported", "No commissioned contract for this operation")
        elif self.config.backend == "operator" and operation in {
            "observe",
            "capabilities",
            "telemetry",
        }:
            async with self.operator_reads:
                result = await self.transports[arm].request(operation, values, request_id, timeout)
        else:
            result = await self.transports[arm].request(operation, values, request_id, timeout)
        if operation == "observe" and result.get("arm") != arm:
            raise ArmError(
                "wrong_arm_binding",
                "Observation does not identify the configured arm",
                uncertain=True,
            )
        if self.journal:
            self.journal.write(
                "api_result", arm=arm, operation=operation, request_id=request_id, result=result
            )
        return result

    async def doctor(self, trial: TrialConfig):
        checks = {}
        required = {"capabilities", "observe", "plan", "move", "gripper", "stop", "camera_frame"}
        if trial.require_projection:
            required.add("project_pixel")
        for arm in ("left", "right"):
            errors = []
            try:
                caps = await self.call(arm, "capabilities")
                self.capabilities[arm] = caps
                if caps.get("protocol_version") != 1:
                    errors.append("unsupported_protocol")
                errors.extend(
                    "missing_operation:" + op
                    for op in sorted(required - set(caps.get("operations", [])))
                )
                if caps.get("position_frame") != "wood" or caps.get("position_units") != "mm":
                    errors.append("unsupported_position_units_or_frame")
                if caps.get("gripper_units") != "normalized_opening":
                    errors.append("unsupported_gripper_units")
                if self.config.backend == "protected" and caps.get("simulation") is not False:
                    errors.append("physical_mode_not_attested")
                provenance = {
                    k: caps[k]
                    for k in ("source_revision", "os_boot_id", "sdk_header_sha256")
                    if k in caps
                }
                if "telemetry" in caps.get("operations", []):
                    try:
                        telemetry = await self.call(arm, "telemetry", {"view": "simple"})
                        provenance.update(
                            {
                                k: telemetry[k]
                                for k in ("source_revision", "os_boot_id", "sdk_header_sha256")
                                if k in telemetry
                            }
                        )
                    except ArmError:
                        provenance["telemetry_available"] = False
                revision = self.config.expected_controller_revision
                if revision and provenance.get("source_revision") != revision:
                    errors.append("controller_revision_not_attested")
                observation = await self.call(arm, "observe")
                if self.config.backend == "operator" and (
                    observation.get("source") != "native_motor_feedback"
                    or caps.get("simulation") is True
                ):
                    errors.append("native_feedback_not_attested")
                problem = observation_problem(observation, self.config.max_observation_age_s)
                authorized_start = self.config.backend == "operator" and any(
                    approval.arm == arm
                    and approval.operation in {*ADMIN_OPERATIONS, "resume"}
                    and approval.expected_stop_generation == observation.get("stop_generation")
                    for approval in trial.operator_approvals
                )
                if problem and not authorized_start:
                    errors.append(problem)
                if observation.get("state") == "moving":
                    errors.append("arm_already_moving")
                checks[arm] = {
                    "capabilities": caps,
                    "provenance": provenance,
                    "observation": observation,
                    "errors": errors,
                    "operator_initialization_required": problem if authorized_start else None,
                }
            except ArmError as exc:
                checks[arm] = {"errors": [exc.as_dict()]}
        offered = {c["id"] for caps in self.capabilities.values() for c in caps.get("cameras", [])}
        missing_cameras = sorted(set(trial.required_cameras) - offered)
        camera_checks = {}
        for camera_id in trial.required_cameras:
            if camera_id in missing_cameras:
                continue
            try:
                metadata, frame = await self.camera(camera_id)
                camera_checks[camera_id] = {"available": frame is not None, "metadata": metadata}
                if camera_id == "overhead" and frame and trial.require_projection:
                    from PIL import Image

                    with Image.open(
                        io.BytesIO(self.frame_data[metadata["frame_id"]][1])
                    ) as picture:
                        width, height = picture.size
                    projection, _ = await self.geometry(
                        "project_pixel",
                        metadata["frame_id"],
                        {"pixel": [width / 2, height / 2], "height_mm": 0.0},
                    )
                    camera_checks[camera_id]["projection_check"] = projection
            except ArmError as exc:
                camera_checks[camera_id] = {"available": False, "error": exc.as_dict()}
        report = {
            "station_id": self.config.station_id,
            "motion_mode": self.config.motion_mode,
            "access_profile": self.config.backend,
            "simulation": self.config.backend == "fake",
            "arms": checks,
            "missing_cameras": missing_cameras,
            "cameras": camera_checks,
            "external_watchdog_confirmed": self.config.external_watchdog_confirmed,
        }
        report["ready"] = (
            not missing_cameras
            and all(c["available"] for c in camera_checks.values())
            and not any(v["errors"] for v in checks.values())
            and (self.config.backend != "protected" or self.config.external_watchdog_confirmed)
        )
        return report

    def camera_arm(self, camera_id):
        for arm, caps in self.capabilities.items():
            if any(c.get("id") == camera_id for c in caps.get("cameras", [])):
                return arm
        raise ArmError("unsupported", "Camera is not advertised by this station")

    async def camera(self, camera_id):
        arm = self.camera_arm(camera_id)
        if self.config.backend == "operator":
            request_id = uuid4().hex
            if self.journal:
                self.journal.write(
                    "operator_camera_request", request_id=request_id, arm=arm, camera_id=camera_id
                )
            metadata, data = await self.transports[arm].camera(
                camera_id, self.config.read_timeout_s
            )
            if self.journal:
                self.journal.write(
                    "operator_camera_result", request_id=request_id, arm=arm, metadata=metadata
                )
            return self._camera_result(arm, metadata, data)
        values = {"camera_id": camera_id, "offset": 0, "length": 32768}
        data = bytearray()
        identity = None
        first = None
        while True:
            result = await self.call(arm, "camera_frame", values)
            if result.get("available") is not True:
                if data:
                    raise ArmError("camera_integrity", "Frame became unavailable during transfer")
                return compact(result), None
            try:
                current = (result["frame_id"], result["total_bytes"], result["sha256"])
                if identity is None:
                    identity, first = current, result
                if (
                    current != identity
                    or result["camera_id"] != camera_id
                    or type(result["total_bytes"]) is not int
                    or not 0 < result["total_bytes"] <= 8388608
                    or type(result["offset"]) is not int
                    or result["offset"] != len(data)
                ):
                    raise ValueError("Frame identity or offset changed")
                part = base64.b64decode(result["data_base64"], validate=True)
                if not part or len(part) != result["length"] or len(part) > 32768:
                    raise ValueError("Invalid chunk size")
                data.extend(part)
                if len(data) > identity[1]:
                    raise ValueError("Frame exceeds declared size")
                if len(data) == identity[1]:
                    if hashlib.sha256(data).hexdigest() != identity[2] or not data.startswith(
                        b"\xff\xd8"
                    ):
                        raise ValueError("Frame hash or JPEG signature mismatch")
                    break
                values.update(frame_id=identity[0], offset=len(data))
            except (KeyError, ValueError, TypeError) as exc:
                raise ArmError("camera_integrity", "Invalid camera transfer") from exc
        metadata = {
            k: first[k]
            for k in (
                "camera_id",
                "frame_id",
                "sha256",
                "total_bytes",
                "receive_unix_s",
                "exposure_time_known",
            )
            if k in first
        }
        metadata["available"] = True
        return self._camera_result(arm, metadata, data)

    def _camera_result(self, arm, metadata, data):
        # Retain only a bounded, fresh set of frame bytes; callers supply opaque IDs.
        for key, (meta, _) in list(self.frame_data.items()):
            if time.time() - meta.get("receive_unix_s", 0) > 120:
                self.frame_data.pop(key)
                self.frames.pop(key, None)
        key = metadata["frame_id"]
        if key in self.frame_data and self.frame_data[key][0]["sha256"] != metadata["sha256"]:
            raise ArmError("camera_integrity", "Existing frame ID changed bytes")
        self.frames[key] = (arm, metadata["camera_id"])
        self.frame_data[key] = (dict(metadata), bytes(data))
        while len(self.frame_data) > 16:
            oldest = next(iter(self.frame_data))
            self.frame_data.pop(oldest)
            self.frames.pop(oldest, None)
        if "receive_unix_s" in metadata:
            metadata["receipt_age_s"] = max(0, time.time() - metadata["receive_unix_s"])
        if self.journal:
            filename = "image-" + metadata["sha256"] + ".jpg"
            (self.journal.path / filename).write_bytes(data)
            self.journal.write("camera_image", file=filename, **metadata)
        return metadata, "data:image/jpeg;base64," + base64.b64encode(data).decode()

    async def geometry(self, operation, frame_id, values):
        if self.frames.get(frame_id, (None, None))[1] != "overhead":
            raise ArmError("unknown_frame", "Use a retained overhead frame returned in this trial")
        arm = self.frames[frame_id][0]
        metadata, data = self.frame_data[frame_id]
        if not 0 <= time.time() - metadata.get("receive_unix_s", 0) <= 120:
            raise ArmError(
                "stale_frame", "Acquire a fresh overhead frame (maximum receipt age 120s)"
            )
        if hashlib.sha256(data).hexdigest() != metadata["sha256"]:
            raise ArmError("camera_integrity", "Retained frame bytes changed")
        if self.journal:
            self.journal.write(
                "geometry_request", operation=operation, frame_id=frame_id, arguments=values
            )
        if self.config.backend == "operator":
            result, annotation = await operator_geometry(
                self.config.endpoints[arm],
                operation,
                values,
                metadata,
                data,
                self.config.read_timeout_s,
            )
        elif operation == "project_pixel":
            result = await self.call(
                arm, operation, dict(values, camera_id="overhead", frame_id=frame_id)
            )
            annotation = b""
        elif operation == "annotate":
            # App-owned rendering of verified bytes; never infer objects or geometry.
            from PIL import Image, ImageDraw

            with Image.open(io.BytesIO(data)) as picture:
                x, y = values["pixel"]
                if not 0 <= x < picture.width or not 0 <= y < picture.height:
                    raise ArmError("invalid_pixel", "Selected pixel is outside this image")
                draw = ImageDraw.Draw(picture)
                draw.line((x - 12, y, x + 12, y), fill="red", width=2)
                draw.line((x, y - 12, x, y + 12), fill="red", width=2)
                buffer = io.BytesIO()
                picture.save(buffer, format="JPEG")
                annotation = buffer.getvalue()
            result = {
                "pixel": values["pixel"],
                "annotation_marker_drawn": True,
                "image_sha256": metadata["sha256"],
                "meaning": "Selected pixel only; no detection",
            }
        else:
            raise ArmError(
                "unsupported", "Reverse projection requires the commissioned operator helper"
            )
        result["frame_id"] = frame_id
        if self.journal:
            self.journal.write("geometry_result", operation=operation, result=result)
            if annotation:
                filename = "annotation-" + hashlib.sha256(annotation).hexdigest() + ".jpg"
                (self.journal.path / filename).write_bytes(annotation)
                self.journal.write("annotation_image", frame_id=frame_id, file=filename)
        image = (
            "data:image/jpeg;base64," + base64.b64encode(annotation).decode()
            if annotation
            else None
        )
        return compact(result), image
