"""Bound API transports; operator access requires an explicit deployment profile."""

from __future__ import annotations

import asyncio
import hashlib
import json
import math

from .config import Endpoint
from .protocol import ADMIN_OPERATIONS

PUBLIC_OPERATIONS = frozenset(
    {
        "capabilities",
        "observe",
        "plan",
        "move",
        "gripper",
        "stop",
        "camera_frame",
        "project_pixel",
        "telemetry",
        "nudge_plan",
        "nudge_move",
        "park",
        "enable",
        "disable",
        "reset_broker",
        "super_reset",
        "turn_start",
        "turn_end",
        "plan_pair",
        "stage_pair",
        "execute_pair",
        "gripper_pair",
        "stop_pair",
    }
)


class ArmError(Exception):
    def __init__(self, code: str, message: str, *, uncertain: bool = False):
        self.code, self.message, self.uncertain = code, message, uncertain
        super().__init__(f"{code}: {message}")

    def as_dict(self):
        return {"code": self.code, "message": self.message, "outcome_unknown": self.uncertain}


def decode_response(raw: bytes, operation: str, request_id: str, endpoint: Endpoint):
    limit = 65536 if operation in {"camera_frame", "telemetry"} else 1048576
    try:
        if len(raw) > limit or not raw.endswith(b"\n"):
            raise ValueError("Incomplete or oversized response")
        response = json.loads(raw, parse_constant=lambda _: (_ for _ in ()).throw(ValueError()))
        if (
            not isinstance(response, dict)
            or response.get("operation") != operation
            or response.get("request_id") != request_id
        ):
            raise ValueError("Response does not match request")
        if endpoint.resource_id and response.get("resource_id") != endpoint.resource_id:
            raise ValueError("Response does not match bound resource")
        if response.get("ok") is False and isinstance(response.get("error"), dict):
            error = response["error"]
            code = str(error.get("code", "unknown"))
            raise ArmError(
                code,
                str(error.get("message", "Request failed")),
                uncertain=code in {"outcome_unknown", "transport", "protocol"},
            )
        if response.get("ok") is not True or not isinstance(response.get("result"), dict):
            raise ValueError("Invalid result envelope")
        return response["result"]
    except (ValueError, UnicodeError) as exc:
        raise ArmError("protocol", str(exc), uncertain=True) from exc


class ProtectedTransport:
    def __init__(self, endpoint: Endpoint):
        self.endpoint = endpoint

    async def request(self, operation: str, values: dict, request_id: str, timeout: float):
        allowed = PUBLIC_OPERATIONS
        if self.endpoint.transport == "operator_local":
            allowed = allowed | {"guide", "contract", "rotate", "rotate_plan"}
        if operation not in allowed:
            raise ArmError("unsupported", "Operation is outside the application allowlist")
        if operation in ADMIN_OPERATIONS and (
            self.endpoint.transport != "operator_local"
            or values.get("operator_confirmed") is not True
        ):
            raise ArmError(
                "operator_approval_required",
                "Administration requires the explicit operator profile and a configured approval",
            )
        if set(values) & {
            "arm",
            "operator_access",
            "_rental",
            "resource_id",
            "operation",
            "request_id",
        }:
            raise ArmError(
                "invalid_request", "Authority fields cannot be supplied in tool arguments"
            )
        payload = dict(values, operation=operation, request_id=request_id)
        if self.endpoint.resource_id:
            payload["resource_id"] = self.endpoint.resource_id
        wire = (json.dumps(payload, allow_nan=False, separators=(",", ":")) + "\n").encode()
        if len(wire) > 65536:
            raise ArmError("invalid_request", "Request exceeds protocol bound")
        try:
            async with asyncio.timeout(timeout):
                raw = await self._exchange(wire)
            return decode_response(raw, operation, request_id, self.endpoint)
        except (
            OSError,
            TimeoutError,
            asyncio.LimitOverrunError,
            asyncio.IncompleteReadError,
        ) as exc:
            raise ArmError(
                "transport",
                "API connection failed; outcome may be unknown",
                uncertain=True,
            ) from exc

    async def _exchange(self, wire):
        if self.endpoint.transport == "unix":
            return await self._unix(wire)
        if self.endpoint.transport == "ssh":
            return await self._ssh(wire)
        raise ArmError("invalid_transport", "Operator transport requires the operator profile")

    async def _unix(self, wire):
        reader, writer = await asyncio.open_unix_connection(
            self.endpoint.socket_path, limit=1048577
        )
        try:
            writer.write(wire)
            await writer.drain()
            return await reader.readuntil(b"\n")
        finally:
            writer.close()
            await writer.wait_closed()

    async def _ssh(self, wire):
        # No shell, no caller-selected remote command; the station-issued key MUST
        # have the server-side protected-rental-client forced-command restriction.
        e = self.endpoint
        return await self._process(
            [
                "ssh",
                "-F",
                "none",
                "-T",
                "-o",
                "BatchMode=yes",
                "-o",
                "IdentitiesOnly=yes",
                "-o",
                "StrictHostKeyChecking=yes",
                "-o",
                "ConnectTimeout=10",
                "-o",
                "ClearAllForwardings=yes",
                "-o",
                f"UserKnownHostsFile={e.known_hosts_file}",
                "-i",
                e.identity_file,
                f"{e.ssh_user}@{e.ssh_host}",
            ],
            wire,
        )

    async def _process(self, argv, wire):
        process = await asyncio.create_subprocess_exec(
            *argv,
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.DEVNULL,
            limit=1048577,
        )
        try:
            process.stdin.write(wire)
            await process.stdin.drain()
            process.stdin.close()
            raw = await process.stdout.readuntil(b"\n")
            await process.wait()
            if process.returncode:
                raise OSError("API client transport failed")
            return raw
        finally:
            if process.returncode is None:
                process.kill()
                await process.wait()


# Fixed trusted program: all model input is JSON data on stdin, never Python or shell.
# Uses the same commissioned ArmClient as the existing arm-control CLI. The model
# never selects credentials, authority, paths, executable names or Python source.
OPERATOR_CLIENT = """
import json, sys
sys.path.insert(0, sys.argv[2])
from arm_client import ArmClient, ArmError
from arm_contract import agent_guide, interface_contract
request = json.loads(sys.stdin.readline(65537))
operation = request.pop("operation")
request_id = request.pop("request_id")
try:
    client = ArmClient.from_settings(sys.argv[1], side=sys.argv[3], operator=True)
    if operation in ("guide", "contract", "capabilities", "rotate", "rotate_plan"):
        if operation == "guide":
            result = agent_guide()
        elif operation == "contract":
            result = interface_contract()
            selected = request.get("contract_operation")
            if selected is not None:
                result = {**result["operations"], **result["client_expansions"]}[selected]
        elif operation == "capabilities":
            result = client.capabilities(summary=True)
        else:
            request.pop("expected_stop_generation", None)
            result = client.rotate(preview_only=operation == "rotate_plan", request_id=request_id, **request)
        response = {"ok": True, "operation": operation, "result": result}
    else:
        if operation.endswith("_pair"):
            peer = json.load(open(sys.argv[4]))["arm"]
            own = json.load(open(sys.argv[1]))["arm"]
            if (own["station_id"] != peer["station_id"] or own["socket_path"] != peer["socket_path"]
                    or own.get("side") != "left" or peer.get("side") != "right"):
                raise ValueError("Pair endpoints must bind the same commissioned station broker")
        response = client.request(operation, request_id=request_id, **request)
    if response.get("request_id", request_id) != request_id:
        raise ValueError("Response request ID mismatch")
    response["request_id"] = request_id
except Exception as exc:
    response = {"ok": False, "operation": operation, "request_id": request_id,
                "error": {"code": getattr(exc, "code", "transport"),
                          "message": str(exc)}}
print(json.dumps(response, allow_nan=False, separators=(",", ":")))
"""


OPERATOR_CAMERA_CLIENT = """
import hashlib, json, sys, time, uuid
sys.path.insert(0, sys.argv[2])
from metal_camera import read_jpeg
camera_id, arm = sys.argv[3], sys.argv[4]
try:
    if camera_id not in ("overhead", "wrist_" + arm):
        raise ValueError("Camera does not belong to the configured arm")
    data = read_jpeg("top" if camera_id == "overhead" else "wrist", sys.argv[1])
    if not isinstance(data, bytes) or not 0 < len(data) <= 8388608 or not data.startswith(b"\\xff\\xd8"):
        raise ValueError("Invalid camera JPEG")
    result = {"available": True, "camera_id": camera_id,
              "frame_id": "operator-" + uuid.uuid4().hex,
              "total_bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
              "receive_unix_s": time.time(), "exposure_time_known": False,
              "source": "operator_camera_helper", "projection_supported": camera_id == "overhead"}
except Exception as exc:
    result = {"available": False, "error": {"code": "camera_unavailable",
              "message": "Configured operator camera could not be read",
              "type": type(exc).__name__}}
    data = b""
sys.stdout.buffer.write(json.dumps(result, allow_nan=False).encode() + b"\\n" + data)
sys.stdout.buffer.flush()
"""


class OperatorTransport(ProtectedTransport):
    def __init__(self, endpoint, arm, peer_endpoint=None):
        super().__init__(endpoint)
        self.arm = arm
        self.peer_endpoint = peer_endpoint

    async def _exchange(self, wire):
        return await self._process(
            [
                "/usr/bin/sudo",
                "-n",
                "-u",
                "rbalakit",
                "-H",
                "/usr/bin/python3",
                "-B",
                "-c",
                OPERATOR_CLIENT,
                self.endpoint.operator_settings,
                self.endpoint.operator_client_dir,
                self.arm,
                self.peer_endpoint.operator_settings if self.peer_endpoint else "",
            ],
            wire,
        )

    def _camera_command(self, camera_id):
        return [
            "/usr/bin/sudo",
            "-n",
            "-u",
            "rbalakit",
            "-H",
            "/usr/bin/python3",
            "-B",
            "-c",
            OPERATOR_CAMERA_CLIENT,
            self.endpoint.operator_settings,
            self.endpoint.operator_client_dir,
            camera_id,
            self.arm,
        ]

    async def camera(self, camera_id, timeout):
        """Use the commissioned operator helper, never a rental-error fallback."""
        if camera_id not in ("overhead", "wrist_" + self.arm):
            raise ArmError("unsupported", "Camera does not belong to this endpoint")
        process = None
        try:
            async with asyncio.timeout(timeout):
                process = await asyncio.create_subprocess_exec(
                    *self._camera_command(camera_id),
                    stdin=asyncio.subprocess.DEVNULL,
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.DEVNULL,
                    limit=4096,
                )
                raw = await process.stdout.readuntil(b"\n")
                metadata = json.loads(raw)
                if not isinstance(metadata, dict):
                    raise ValueError("Invalid camera metadata")
                if metadata.get("available") is not True:
                    raise ArmError(
                        "camera_unavailable", "Configured operator camera could not be read"
                    )
                size = metadata.get("total_bytes")
                received = metadata.get("receive_unix_s")
                if (
                    metadata.get("camera_id") != camera_id
                    or type(size) is not int
                    or not 0 < size <= 8388608
                    or not isinstance(metadata.get("frame_id"), str)
                    or not metadata["frame_id"].startswith("operator-")
                    or type(received) not in (int, float)
                    or not math.isfinite(received)
                    or received <= 0
                    or metadata.get("source") != "operator_camera_helper"
                    or metadata.get("projection_supported") is not (camera_id == "overhead")
                    or metadata.get("exposure_time_known") is not False
                ):
                    raise ValueError("Invalid camera identity or size")
                data = await process.stdout.readexactly(size)
                trailing = await process.stdout.read(1)
                await process.wait()
                if (
                    trailing
                    or process.returncode
                    or not data.startswith(b"\xff\xd8")
                    or hashlib.sha256(data).hexdigest() != metadata.get("sha256")
                ):
                    raise ValueError("Camera bytes failed integrity checks")
                return metadata, data
        except (
            OSError,
            TimeoutError,
            ValueError,
            asyncio.IncompleteReadError,
            asyncio.LimitOverrunError,
        ) as exc:
            raise ArmError("camera_unavailable", "Operator camera transfer failed") from exc
        finally:
            if process is not None and process.returncode is None:
                process.kill()
                await process.wait()
