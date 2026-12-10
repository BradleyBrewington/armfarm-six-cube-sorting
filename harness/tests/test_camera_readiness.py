from armfarm_bench.config import StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.runner import run_trial
from armfarm_bench.transport import ArmError


async def test_camera_authorization_refusal_blocks_trial_before_control_or_inference(tmp_path):
    class Refused(FakeStation):
        async def request(self, arm, op, values, request_id, timeout):
            if op == "camera_frame":
                raise ArmError(
                    "ownership_unavailable",
                    "Recorded reads require an active canonical rental lease",
                )
            return await super().request(arm, op, values, request_id, timeout)

    class MustNotGenerate:
        async def generate(self, messages, contract):
            raise AssertionError("Preflight must block inference")

    fake = Refused()
    path, result = await run_trial(
        StationConfig(station_id="test", backend="fake"),
        TrialConfig(task_id="test", prompt="test"),
        tmp_path,
        fake=fake,
        model=MustNotGenerate(),
    )
    assert result["status"] == "preflight_failed"
    assert result["model_calls"] == 0
    assert not any(op in {"move", "gripper", "stop"} for _, _, op, _ in fake.history)
    assert "ownership_unavailable" in (path / "preflight.json").read_text()
