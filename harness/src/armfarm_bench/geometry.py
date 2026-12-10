"""Bound commissioned geometry helper. Model inputs never become file paths or code."""

import asyncio
import hashlib
import json

from .transport import ArmError

OPERATOR_GEOMETRY_CLIENT = r"""
import hashlib, json, os, sys, tempfile, time
from pathlib import Path
sys.path.insert(0, sys.argv[2])
data = b""
try:
    from metal_pixel import project, project_point, annotate, calibration_frame
    request = json.loads(sys.stdin.buffer.readline(8193))
    size = request["total_bytes"]
    if type(size) is not int or not 0 < size <= 8388608:
        raise ValueError("Invalid frame size")
    raw = sys.stdin.buffer.read(size)
    if len(raw) != size or hashlib.sha256(raw).hexdigest() != request["sha256"]:
        raise ValueError("Frame integrity failure")
    if not 0 <= time.time() - request["receive_unix_s"] <= 120:
        raise ValueError("Frame expired; acquire a fresh overhead frame")
    with tempfile.TemporaryDirectory(prefix="armfarm-bench-geometry-") as directory:
        image = Path(directory) / "frame.jpg"
        image.write_bytes(raw)
        os.utime(image, (request["receive_unix_s"], request["receive_unix_s"]))
        operation, values = request["operation"], request["values"]
        intrinsics = Path.home() / "armfarm-metal/camera-intrinsics-resume.json"
        if operation == "project_pixel":
            result = project(image, values["pixel"], values["height_mm"], intrinsics,
                             calibration_frame(Path(sys.argv[1])))
        elif operation == "project_point":
            result = project_point(image, values["wood_xyz_mm"], intrinsics,
                                   calibration_frame(Path(sys.argv[1])))
        elif operation == "annotate":
            output = Path(directory) / "annotated.jpg"
            result = annotate(image, {"pixel": values["pixel"], "image_sha256": request["sha256"]}, output)
            data = output.read_bytes()
            result.pop("annotated_image", None)
        else:
            raise ValueError("Unsupported geometry operation")
        result.pop("geometry_source", None)
    response = {"ok": True, "result": result, "total_bytes": len(data),
                "sha256": hashlib.sha256(data).hexdigest()}
except Exception as exc:
    response = {"ok": False, "error": {"code": "geometry_unavailable", "message": str(exc)},
                "total_bytes": 0}
    data = b""
sys.stdout.buffer.write(json.dumps(response, allow_nan=False).encode() + b"\n" + data)
sys.stdout.buffer.flush()
"""


def geometry_command(endpoint):
    return [
        "/usr/bin/sudo",
        "-n",
        "-u",
        "rbalakit",
        "-H",
        "/usr/bin/python3",
        "-B",
        "-c",
        OPERATOR_GEOMETRY_CLIENT,
        endpoint.operator_settings,
        endpoint.operator_client_dir,
    ]


async def operator_geometry(endpoint, operation, values, metadata, data, timeout):
    header = {
        "operation": operation,
        "values": values,
        **{key: metadata[key] for key in ("total_bytes", "sha256", "receive_unix_s")},
    }
    wire = json.dumps(header, allow_nan=False).encode() + b"\n" + data
    process = None

    async def transfer():
        process.stdin.write(wire)
        await process.stdin.drain()
        process.stdin.close()
        raw = await process.stdout.readuntil(b"\n")
        response = json.loads(raw)
        if response.get("ok") is not True:
            raise ArmError(
                "geometry_unavailable", response.get("error", {}).get("message", "Helper failed")
            )
        size = response.get("total_bytes")
        if type(size) is not int or not 0 <= size <= 8388608:
            raise ValueError("Invalid image bound")
        image = await process.stdout.readexactly(size)
        trailing = await process.stdout.read(1)
        await process.wait()
        if (
            trailing
            or process.returncode
            or hashlib.sha256(image).hexdigest() != response.get("sha256")
        ):
            raise ValueError("Geometry response integrity failure")
        result = response["result"]
        if not isinstance(result, dict) or result.get("image_sha256") != metadata["sha256"]:
            raise ValueError("Geometry does not reference the input image")
        if operation == "annotate" and not image.startswith(b"\xff\xd8"):
            raise ValueError("Missing annotation image")
        return result, image

    try:
        async with asyncio.timeout(timeout):
            process = await asyncio.create_subprocess_exec(
                *geometry_command(endpoint),
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL,
                limit=16384,
            )
            return await transfer()
    except (
        OSError,
        TimeoutError,
        ValueError,
        KeyError,
        TypeError,
        asyncio.IncompleteReadError,
        asyncio.LimitOverrunError,
    ) as exc:
        raise ArmError("geometry_unavailable", "Commissioned geometry helper failed") from exc
    finally:
        if process is not None and process.returncode is None:
            process.kill()
            await process.wait()
