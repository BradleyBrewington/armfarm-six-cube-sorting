import hashlib
import json
import sys
import time

import pytest

import armfarm_bench.geometry as geometry
from armfarm_bench.config import Endpoint, StationConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.station import Station
from armfarm_bench.transport import ArmError


@pytest.fixture
def operator_station(tmp_path, monkeypatch):
    # The actual subprocess, framing, binding, freshness and hash verification are
    # exercised. Geometry mathematics belongs to the commissioned station helper.
    (tmp_path / "metal_pixel.py").write_text("""
import hashlib
from pathlib import Path
def calibration_frame(settings):
    assert settings.name == "settings.json"
    return settings.parent / "calibration.json"
def project(image, pixel, height, intrinsics, frame):
    assert intrinsics.name == "camera-intrinsics-resume.json"
    assert frame.name == "calibration.json"
    return {"pixel": pixel, "wood_xyz_mm": [pixel[0]*2, pixel[1]*2, height],
            "image_sha256": hashlib.sha256(image.read_bytes()).hexdigest()}
def project_point(image, xyz, intrinsics, frame):
    return {"pixel": [xyz[0]/2, xyz[1]/2], "wood_xyz_mm": xyz,
            "image_sha256": hashlib.sha256(image.read_bytes()).hexdigest()}
def annotate(image, result, output):
    output.write_bytes(image.read_bytes())
    return {**result, "annotation_marker_drawn": True, "annotated_image": str(output)}
""")
    settings = tmp_path / "settings.json"
    settings.write_text("{}")
    endpoint = Endpoint(
        transport="operator_local",
        operator_settings="/unused/settings",
        operator_client_dir="/unused/tools",
    )
    monkeypatch.setattr(
        geometry,
        "geometry_command",
        lambda _: [
            sys.executable,
            "-B",
            "-c",
            geometry.OPERATOR_GEOMETRY_CLIENT,
            str(settings),
            str(tmp_path),
        ],
    )
    station = Station(
        StationConfig(
            station_id="test", backend="operator", endpoints={"left": endpoint, "right": endpoint}
        )
    )
    data = FakeStation().jpeg
    meta = {
        "camera_id": "overhead",
        "frame_id": "operator-test",
        "total_bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "receive_unix_s": time.time(),
    }
    station._camera_result("left", meta, data)
    return station


async def test_bound_geometry_roundtrip_and_inline_annotation(operator_station):
    station = operator_station
    point, image = await station.geometry(
        "project_pixel", "operator-test", {"pixel": [20.0, 30.0], "height_mm": 25.0}
    )
    assert point["wood_xyz_mm"] == [40.0, 60.0, 25.0] and image is None
    pixel, _ = await station.geometry(
        "project_point", "operator-test", {"wood_xyz_mm": point["wood_xyz_mm"]}
    )
    assert pixel["pixel"] == [20.0, 30.0]
    marked, image = await station.geometry("annotate", "operator-test", {"pixel": pixel["pixel"]})
    assert image.startswith("data:image/jpeg;base64,")
    assert "annotated_image" not in marked
    assert marked["frame_id"] == "operator-test"
    assert "settings.json" not in json.dumps(point)


@pytest.mark.parametrize(
    "corruption,code",
    [("stale", "stale_frame"), ("bytes", "camera_integrity"), ("wrist", "unknown_frame")],
)
async def test_geometry_fails_before_helper_on_untrusted_frame(
    operator_station, monkeypatch, corruption, code
):
    station = operator_station
    meta, data = station.frame_data["operator-test"]
    if corruption == "stale":
        meta["receive_unix_s"] -= 121
    elif corruption == "bytes":
        station.frame_data["operator-test"] = (meta, data + b"changed")
    else:
        station.frames["operator-test"] = ("left", "wrist_left")

    def forbidden(_):
        raise AssertionError("Must reject before starting a subprocess")

    monkeypatch.setattr(geometry, "geometry_command", forbidden)
    with pytest.raises(ArmError, match=code):
        await station.geometry(
            "project_pixel", "operator-test", {"pixel": [20.0, 30.0], "height_mm": 25.0}
        )


def test_frame_retention_is_bounded(operator_station):
    station = operator_station
    meta, data = station.frame_data["operator-test"]
    for i in range(25):
        station._camera_result("left", dict(meta, frame_id=f"frame-{i}"), data)
    assert len(station.frames) == len(station.frame_data) == 16
    assert "operator-test" not in station.frames
