import pytest

from armfarm_bench.config import StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.station import Station


async def test_misbound_arms_fail_preflight():
    class WrongArm(FakeStation):
        async def request(self, arm, operation, values, request_id, timeout):
            value = await super().request(arm, operation, values, request_id, timeout)
            if operation == "observe":
                value["arm"] = "right" if arm == "left" else "left"
            return value

    report = await Station(StationConfig(station_id="x", backend="fake"), fake=WrongArm()).doctor(
        TrialConfig(task_id="x", prompt="test")
    )
    assert not report["ready"]
    assert report["arms"]["left"]["errors"][0]["code"] == "wrong_arm_binding"


@pytest.mark.parametrize("revision,ready", [("fake-v1", True), ("different", False)])
async def test_controller_revision_attestation(revision, ready):
    report = await Station(
        StationConfig(station_id="x", backend="fake", expected_controller_revision=revision)
    ).doctor(TrialConfig(task_id="x", prompt="test"))
    assert report["ready"] is ready
