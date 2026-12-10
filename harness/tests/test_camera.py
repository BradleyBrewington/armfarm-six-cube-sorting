import base64

import pytest

from armfarm_bench.config import StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.station import Station
from armfarm_bench.transport import ArmError


async def test_inline_image_matches_verified_bytes():
    station = Station(StationConfig(station_id="fake", backend="fake"))
    await station.doctor(TrialConfig(task_id="test", prompt="test"))
    metadata, image = await station.camera("overhead")
    assert metadata["available"]
    assert image.startswith("data:image/jpeg;base64,")
    assert base64.b64decode(image.split(",", 1)[1]) == station.fake.jpeg
    assert metadata["frame_id"] in station.frames


@pytest.mark.parametrize("corruption", ["offset", "sha256", "length", "total_bytes"])
async def test_rejects_corrupted_frame(corruption):
    class Corrupt(FakeStation):
        async def request(self, arm, operation, values, request_id, timeout):
            result = await super().request(arm, operation, values, request_id, timeout)
            if operation == "camera_frame":
                result[corruption] = "bad" if corruption == "sha256" else -1
            return result

    station = Station(StationConfig(station_id="fake", backend="fake"), fake=Corrupt())
    await station.doctor(TrialConfig(task_id="test", prompt="test"))
    with pytest.raises(ArmError, match="camera_integrity"):
        await station.camera("overhead")
