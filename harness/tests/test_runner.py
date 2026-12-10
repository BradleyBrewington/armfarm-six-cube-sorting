import asyncio
import json

import pytest

from armfarm_bench.config import Limits, StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.journal import Journal
from armfarm_bench.models import ScriptedDemo, tool_output
from armfarm_bench.runner import run_trial


async def test_end_to_end_real_loop_fake_station(tmp_path):
    station = StationConfig(station_id="demo", backend="fake", fake_motion_s=0.1)
    trial = TrialConfig(task_id="demo", prompt="Exercise both arms")
    path, result = await run_trial(station, trial, tmp_path)
    assert result["status"] == "completed"
    assert result["physical_success"] == "unscored"
    assert result["actions"] == 2
    assert result["closeout_clean"]
    assert list(path.glob("image-*.jpg"))
    events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
    submitted = [e for e in events if e["kind"] == "job_submitted"]
    completed = [e for e in events if e.get("event") == "action_completed"]
    assert submitted[1]["seq"] < completed[0]["seq"]
    delivered = [
        seq for e in events if e["kind"] == "events_delivered" for seq in e["event_sequences"]
    ]
    assert len(delivered) == len(set(delivered))


async def test_deadline_stops_both_arms_without_waiting_for_inference(tmp_path):
    class SlowModel:
        calls = 0

        async def generate(self, messages, contract):
            self.calls += 1
            if self.calls == 1:
                return tool_output("submit_gripper", {"arm": "left", "opening": 0.5})
            await asyncio.sleep(30)

    fake = FakeStation(9)
    trial = TrialConfig(task_id="deadline", prompt="test", limits=Limits(wall_time_s=0.15))
    _, result = await run_trial(
        StationConfig(station_id="demo", backend="fake"),
        trial,
        tmp_path,
        model=SlowModel(),
        fake=fake,
    )
    assert result["status"] == "budget_exhausted"
    assert result["elapsed_s"] < 2
    assert {arm for _, arm, op, _ in fake.history if op == "stop"} == {"left", "right"}


async def test_no_scripted_driver_on_physical_station(tmp_path):
    from armfarm_bench.config import Endpoint

    station = StationConfig(
        station_id="physical",
        endpoints={"left": Endpoint(socket_path="/left"), "right": Endpoint(socket_path="/right")},
    )
    with pytest.raises(ValueError, match="fake"):
        await run_trial(station, TrialConfig(task_id="x", prompt="x"), tmp_path)


async def test_unavailable_feedback_prevents_all_motion(tmp_path):
    class Stale(FakeStation):
        async def request(self, arm, op, values, request_id, timeout):
            result = await super().request(arm, op, values, request_id, timeout)
            if op == "observe":
                result["fresh"] = False
            return result

    fake = Stale()
    path, result = await run_trial(
        StationConfig(station_id="demo", backend="fake"),
        TrialConfig(task_id="test", prompt="test"),
        tmp_path,
        fake=fake,
    )
    assert result["status"] == "preflight_failed"
    assert not any(op in {"move", "gripper", "stop"} for _, _, op, _ in fake.history)
    assert (path / "summary.json").exists()


async def test_untrusted_tool_name_is_not_executed(tmp_path):
    class Malicious(ScriptedDemo):
        async def generate(self, messages, contract):
            self.turn += 1
            if self.turn == 1:
                return tool_output("exec_command", {"command": "arbitrary code"})
            return tool_output("finish", {"summary": "No movement"}, "finish")

    fake = FakeStation()
    path, result = await run_trial(
        StationConfig(station_id="demo", backend="fake"),
        TrialConfig(task_id="test", prompt="test"),
        tmp_path,
        model=Malicious(),
        fake=fake,
    )
    assert result["actions"] == 0
    assert "unknown_tool" in (path / "events.jsonl").read_text()


def test_crash_marker_blocks_next_physical_run(tmp_path):
    journal = Journal(tmp_path, "station")
    journal.mark_physical_open()
    journal.close()
    with pytest.raises(RuntimeError, match="reconciliation"):
        Journal(tmp_path, "station")


async def test_allocated_attempt_cannot_be_reexecuted(tmp_path):
    trial = TrialConfig(task_id="test", prompt="test", allocation_id="attempt-1")
    station = StationConfig(station_id="demo", backend="fake", fake_motion_s=0.01)
    await run_trial(station, trial, tmp_path)
    fake = FakeStation()
    _, result = await run_trial(station, trial, tmp_path, fake=fake)
    assert result["status"] == "failed"
    assert fake.history == []


async def test_station_fault_interrupts_pending_camera_read(tmp_path):
    from armfarm_bench.transport import ArmError

    camera_started = asyncio.Event()
    job_started = asyncio.Event()

    class Broken(FakeStation):
        async def request(self, arm, op, values, request_id, timeout):
            if op == "gripper":
                job_started.set()
                await camera_started.wait()
                raise ArmError("connection_lost", "Unknown outcome", uncertain=True)
            if op == "camera_frame" and job_started.is_set():
                camera_started.set()
                await asyncio.sleep(30)
            return await super().request(arm, op, values, request_id, timeout)

    class CameraModel:
        calls = 0

        async def generate(self, messages, contract):
            self.calls += 1
            if self.calls == 1:
                return tool_output("submit_gripper", {"arm": "left", "opening": 0.5})
            return tool_output("camera", {"camera_id": "overhead"})

    fake = Broken()
    _, result = await run_trial(
        StationConfig(station_id="demo", backend="fake"),
        TrialConfig(task_id="fault", prompt="test"),
        tmp_path,
        model=CameraModel(),
        fake=fake,
    )
    assert result["status"] == "reconciliation_required"
    assert result["elapsed_s"] < 2
    assert {arm for _, arm, op, _ in fake.history if op == "stop"} == {"left", "right"}
