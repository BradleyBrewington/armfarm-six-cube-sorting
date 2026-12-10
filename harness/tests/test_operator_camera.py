import base64
import hashlib
import json
import sys

import pytest

from armfarm_bench.config import Endpoint, StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.journal import Journal
from armfarm_bench.station import Station
from armfarm_bench.transport import OPERATOR_CAMERA_CLIENT, ArmError, OperatorTransport


@pytest.fixture
def camera_setup(tmp_path, monkeypatch):
    # Stand-in for the commissioned helper, with the same read_jpeg interface.
    # The real application subprocess protocol and image verification run unchanged.
    (tmp_path / "metal_camera.py").write_text(
        "import json\nfrom pathlib import Path\n"
        "def read_jpeg(role, settings):\n"
        "    config = json.loads(Path(settings).read_text())\n"
        "    return Path(config[role]).read_bytes()\n"
    )
    images = {"top": FakeStation().jpeg, "wrist": FakeStation().jpeg}
    for role, data in images.items():
        (tmp_path / (role + ".jpg")).write_bytes(data)
    settings = tmp_path / "settings.json"
    settings.write_text(json.dumps({role: str(tmp_path / (role + ".jpg")) for role in images}))
    endpoint = Endpoint(
        transport="operator_local",
        operator_settings="/unused/settings",
        operator_client_dir="/unused/tools",
    )

    def command(self, camera_id):
        return [
            sys.executable,
            "-B",
            "-c",
            OPERATOR_CAMERA_CLIENT,
            str(settings),
            str(tmp_path),
            camera_id,
            self.arm,
        ]

    monkeypatch.setattr(OperatorTransport, "_camera_command", command)
    return endpoint, tmp_path, images


@pytest.mark.parametrize(
    "arm,camera_id", [("left", "overhead"), ("left", "wrist_left"), ("right", "wrist_right")]
)
async def test_operator_camera_real_subprocess_protocol(camera_setup, arm, camera_id):
    endpoint, _, images = camera_setup
    transport = OperatorTransport(endpoint, arm)
    metadata, data = await transport.camera(camera_id, 5)
    assert data == images["top" if camera_id == "overhead" else "wrist"]
    assert metadata["source"] == "operator_camera_helper"
    assert metadata["sha256"] == hashlib.sha256(data).hexdigest()
    assert metadata["projection_supported"] is (camera_id == "overhead")
    assert metadata["exposure_time_known"] is False


async def test_operator_camera_tool_records_image_without_broker_read(camera_setup):
    endpoint, root, images = camera_setup
    journal = Journal(root / "runs", "test")
    station = Station(
        StationConfig(
            station_id="test", backend="operator", endpoints={"left": endpoint, "right": endpoint}
        ),
        journal,
    )
    station.capabilities = {"left": {"cameras": [{"id": "overhead"}]}}

    async def forbidden(*args, **kwargs):
        raise AssertionError("Operator camera must not call the rental broker")

    station.call = forbidden
    try:
        metadata, image = await station.camera("overhead")
        assert base64.b64decode(image.split(",", 1)[1]) == images["top"]
        assert (journal.path / ("image-" + metadata["sha256"] + ".jpg")).read_bytes() == images[
            "top"
        ]
        assert station.frames[metadata["frame_id"]] == ("left", "overhead")
        events = [
            json.loads(line) for line in (journal.path / "events.jsonl").read_text().splitlines()
        ]
        assert [e["kind"] for e in events] == [
            "operator_camera_request",
            "operator_camera_result",
            "camera_image",
        ]
    finally:
        journal.close()


@pytest.mark.parametrize("camera_id", ["wrist_right", "http://example.com/frame", "/etc/passwd"])
async def test_operator_camera_rejects_unbound_names_before_execution(
    camera_setup, monkeypatch, camera_id
):
    endpoint, _, _ = camera_setup
    transport = OperatorTransport(endpoint, "left")

    def forbidden(*args):
        raise AssertionError("Invalid names must not start a helper")

    monkeypatch.setattr(transport, "_camera_command", forbidden)
    with pytest.raises(ArmError, match="unsupported"):
        await transport.camera(camera_id, 5)


@pytest.mark.parametrize("data", [b"not-jpeg", b"\xff\xd8" + b"x" * 8388608])
async def test_operator_camera_rejects_invalid_or_oversized_bytes(camera_setup, data):
    endpoint, root, _ = camera_setup
    (root / "top.jpg").write_bytes(data)
    with pytest.raises(ArmError, match="camera_unavailable"):
        await OperatorTransport(endpoint, "left").camera("overhead", 5)


async def test_rental_camera_refusal_never_falls_back_to_operator_helper(monkeypatch):
    endpoint = Endpoint(socket_path="/protected/control.sock")
    station = Station(
        StationConfig(station_id="test", endpoints={"left": endpoint, "right": endpoint})
    )
    station.capabilities = {"left": {"cameras": [{"id": "overhead"}]}}

    async def denied(*args, **kwargs):
        raise ArmError("ownership_unavailable", "Rental admission required")

    async def forbidden(*args, **kwargs):
        raise AssertionError("A protected run cannot invoke the operator helper")

    station.call = denied
    monkeypatch.setattr(OperatorTransport, "camera", forbidden)
    with pytest.raises(ArmError, match="ownership_unavailable"):
        await station.camera("overhead")


async def test_operator_profile_requires_working_commissioned_geometry(camera_setup):
    endpoint, _, _ = camera_setup
    station = Station(
        StationConfig(
            station_id="test", backend="operator", endpoints={"left": endpoint, "right": endpoint}
        ),
        fake=FakeStation(),
    )
    report = await station.doctor(
        TrialConfig(task_id="test", prompt="test", require_projection=True)
    )
    assert not report["ready"]
    assert report["cameras"]["overhead"]["error"]["code"] == "geometry_unavailable"
