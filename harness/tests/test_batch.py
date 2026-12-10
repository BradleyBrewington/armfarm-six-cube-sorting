import asyncio
import json
import time

import pytest
from inspect_ai.model import ModelUsage
from inspect_ai.tool import ToolCall

from armfarm_bench.config import Limits, OperatorApproval, StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.jobs import Executor
from armfarm_bench.journal import Journal
from armfarm_bench.models import tool_output
from armfarm_bench.runner import run_trial
from armfarm_bench.station import Station
from armfarm_bench.tools import Toolbox
from armfarm_bench.transport import ArmError


async def setup(tmp_path, fake=None, trial=None):
    journal = Journal(tmp_path, "test")
    station = Station(
        StationConfig(station_id="test", backend="fake", fake_motion_s=0.01), journal, fake
    )
    for arm in ("left", "right"):
        station.capabilities[arm] = await station.call(arm, "capabilities")
    executor = Executor(station, journal, 20)
    return (
        station,
        journal,
        executor,
        Toolbox(station, executor, trial or TrialConfig(task_id="test", prompt="test")),
    )


def call(name, arguments, index):
    return ToolCall(id=str(index), function=name, arguments=arguments)


async def test_multiple_actions_order_and_immediate_receipts(tmp_path):
    station, journal, executor, toolbox = await setup(tmp_path)
    try:
        results = await toolbox.dispatch_batch(
            [
                call("submit_move", dict(arm="left", x_mm=1.0, y_mm=2.0, z_mm=100.0), 0),
                call("submit_gripper", dict(arm="left", opening=0.2), 1),
                call("submit_move", dict(arm="left", x_mm=1.0, y_mm=2.0, z_mm=140.0), 2),
            ]
        )
        assert all(r["status"] == "submitted" for r in results)
        assert not any(op in {"move", "gripper"} for _, _, op, _ in station.fake.history)
        assert results[2]["depends_on"] == [results[1]["job_id"]]
        await asyncio.gather(*(j.task for j in executor.jobs.values()))
        assert [op for _, _, op, _ in station.fake.history if op in {"move", "gripper"}] == [
            "move",
            "gripper",
            "move",
        ]
        assert station.fake.positions["left"] == [1.0, 2.0, 140.0]
        assert len(executor.drain()) == 3
    finally:
        await executor.close()
        journal.close()


async def test_failed_predecessor_cancels_dependents_but_new_plan_can_follow(tmp_path):
    class Rejected(FakeStation):
        async def request(self, arm, operation, values, request_id, timeout):
            if operation == "plan":
                raise ArmError("collision", "Preview rejected")
            return await super().request(arm, operation, values, request_id, timeout)

    station, journal, executor, toolbox = await setup(tmp_path, Rejected(0.01))
    try:
        results = await toolbox.dispatch_batch(
            [
                call("submit_go", dict(arm="left", x_mm=1.0, y_mm=2.0, z_mm=100.0), 0),
                call("submit_gripper", dict(arm="left", opening=0.1), 1),
            ]
        )
        await asyncio.gather(*(j.task for j in executor.jobs.values()))
        assert [executor.jobs[r["job_id"]].status for r in results] == ["failed", "cancelled"]
        assert not any(op in {"move", "gripper"} for _, _, op, _ in station.fake.history)
        new = await toolbox.dispatch("submit_gripper", dict(arm="left", opening=0.8))
        await executor.jobs[new["job_id"]].task
        assert executor.jobs[new["job_id"]].status == "completed"
    finally:
        await executor.close()
        journal.close()


async def test_read_overlap_and_stop_does_not_wait_for_camera(tmp_path):
    station, journal, executor, toolbox = await setup(tmp_path)
    both_started = asyncio.Event()
    seen = set()
    original = station.call

    async def gated(arm, operation, *args):
        if operation == "observe":
            seen.add(arm)
            if len(seen) == 2:
                both_started.set()
            await asyncio.wait_for(both_started.wait(), 1)
        return await original(arm, operation, *args)

    station.call = gated
    try:
        results = await toolbox.dispatch_batch(
            [call("observe", {"arm": "left"}, 0), call("observe", {"arm": "right"}, 1)]
        )
        assert [r["arm"] for r in results] == ["left", "right"]
        stop_seen = asyncio.Event()

        async def camera(_):
            await asyncio.wait_for(stop_seen.wait(), 1)
            return {"available": False}, None

        async def stopped(_):
            stop_seen.set()
            return {"stopped": True}

        station.camera = camera
        executor.stop = stopped
        await toolbox.dispatch_batch(
            [call("camera", {"camera_id": "overhead"}, 0), call("stop", {"arm": "left"}, 1)]
        )
    finally:
        await executor.close()
        journal.close()


async def test_invalid_batch_has_no_partial_motion_and_ids_keep_order(tmp_path):
    station, journal, executor, toolbox = await setup(tmp_path)
    try:
        results = await toolbox.dispatch_batch(
            [
                call("submit_gripper", {"arm": "left", "opening": 0.5}, 1),
                call("submit_move", {"arm": "left", "x_mm": True}, 2),
            ]
        )
        assert [r["error"]["code"] for r in results] == ["batch_rejected", "invalid_arguments"]
        assert not executor.jobs
    finally:
        await executor.close()
        journal.close()


async def test_pair_job_reserves_both_arms(tmp_path):
    class Pair(FakeStation):
        async def request(self, arm, op, values, request_id, timeout):
            if op == "execute_pair":
                self.history.append((time.monotonic(), arm, op, request_id))
                await asyncio.sleep(0.04)
                return {"completed": True, "members": {"left": {}, "right": {}}}
            return await super().request(arm, op, values, request_id, timeout)

    station, journal, executor, toolbox = await setup(tmp_path, Pair(0.01))
    try:
        left = executor.submit("left", "gripper", {"opening": 0.8})
        right = executor.submit("right", "gripper", {"opening": 0.9})
        pair = await toolbox.dispatch("submit_execute_pair", {"stage_id": "fixture-stage"})
        after = executor.submit("right", "gripper", {"opening": 0.2})
        assert set(pair["depends_on"]) == {left["job_id"], right["job_id"]}
        assert after["depends_on"] == [pair["job_id"]]
        await asyncio.gather(*(j.task for j in executor.jobs.values()))
        events = executor.drain()
        assert [e["job_id"] for e in events] == [
            left["job_id"],
            right["job_id"],
            pair["job_id"],
            after["job_id"],
        ]
    finally:
        await executor.close()
        journal.close()


async def test_admin_requires_configured_single_use_generation_approval(tmp_path):
    trial = TrialConfig(
        task_id="test",
        prompt="test",
        operator_approvals=[
            OperatorApproval(arm="left", operation="enable", expected_stop_generation=0)
        ],
    )
    station, journal, executor, toolbox = await setup(tmp_path, trial=trial)
    # Keep the fake controller; select the operator permission policy for this test.
    station.config.backend = "operator"
    try:
        with pytest.raises(ArmError, match="operator_approval_required"):
            await toolbox.dispatch("submit_enable", {"arm": "right", "expected_stop_generation": 0})
        with pytest.raises(ArmError, match="invalid_arguments"):
            await toolbox.dispatch(
                "submit_enable",
                {"arm": "left", "expected_stop_generation": 0, "operator_confirmed": True},
            )
        result = await toolbox.dispatch(
            "submit_enable", {"arm": "left", "expected_stop_generation": 0}
        )
        assert executor.jobs[result["job_id"]].values["operator_confirmed"] is True
        with pytest.raises(ArmError, match="operator_approval_required"):
            await toolbox.dispatch("submit_enable", {"arm": "left", "expected_stop_generation": 0})
    finally:
        await executor.close()
        journal.close()


async def test_runner_multi_call_roundtrip_without_cumulative_cap(tmp_path):
    class Model:
        count = 0

        async def generate(self, messages, contract):
            self.count += 1
            if self.count == 1:
                output = tool_output("submit_gripper", {"arm": "left", "opening": 0.5})
                output.message.tool_calls.append(
                    call("submit_gripper", {"arm": "right", "opening": 0.5}, "second")
                )
            elif self.count == 2:
                tool_messages = [m for m in messages if m.role == "tool"]
                assert len(tool_messages) == 2
                assert tool_messages[1].tool_call_id == "second"
                await asyncio.sleep(0.1)
                output = tool_output("wait_events", {"timeout_s": 0.0})
            else:
                output = tool_output("finish", {"summary": "fixture complete"})
            output.usage = ModelUsage(
                input_tokens=1_000_000, output_tokens=10, total_tokens=1_000_010
            )
            return output

    trial = TrialConfig(task_id="test", prompt="test", limits=Limits(max_model_calls=5))
    assert trial.limits.wall_time_s is None and trial.limits.max_total_tokens is None
    path, summary = await run_trial(
        StationConfig(station_id="test", backend="fake", fake_motion_s=0.01),
        trial,
        tmp_path,
        model=Model(),
    )
    assert summary["status"] == "completed"
    assert summary["usage"]["total_tokens"] > 500_000
    assert summary["actions"] == 2
    manifest = json.loads((path / "manifest.json").read_text())
    assert manifest["trial"]["limits"]["wall_time_s"] is None


@pytest.mark.parametrize(
    "result", [{"reached": False}, {"completed": False}, {"timed_out": True, "completed": True}]
)
async def test_incomplete_grip_cancels_queued_lift(tmp_path, result):
    class Incomplete(FakeStation):
        async def request(self, arm, op, values, request_id, timeout):
            if op == "gripper":
                return result
            return await super().request(arm, op, values, request_id, timeout)

    station, journal, executor, toolbox = await setup(tmp_path, Incomplete(0.01))
    try:
        grip = executor.submit("left", "gripper", {"opening": 0.0})
        lift = executor.submit("left", "move", {"target": {"position_mm": [0.0, 0.0, 150.0]}})
        await asyncio.gather(*(j.task for j in executor.jobs.values()))
        assert executor.jobs[grip["job_id"]].status == "failed"
        assert executor.jobs[lift["job_id"]].status == "cancelled"
        assert not any(op == "move" for _, _, op, _ in station.fake.history)
    finally:
        await executor.close()
        journal.close()


async def test_unadvertised_pair_rejected_without_hardware_call(tmp_path):
    station, journal, executor, toolbox = await setup(tmp_path)
    try:
        for caps in station.capabilities.values():
            caps["operations"] = [op for op in caps["operations"] if not op.endswith("_pair")]
        before = len(station.fake.history)
        with pytest.raises(ArmError, match="unsupported"):
            await toolbox.dispatch("submit_execute_pair", {"stage_id": "fixture"})
        assert not executor.jobs and len(station.fake.history) == before
    finally:
        await executor.close()
        journal.close()


async def test_observe_pair_preserves_successful_peer_on_read_refusal(tmp_path):
    station, journal, executor, toolbox = await setup(tmp_path)
    original = station.call

    async def partial(arm, operation, *args):
        if arm == "right" and operation == "observe":
            raise ArmError("ownership_unavailable", "Read admission busy")
        return await original(arm, operation, *args)

    station.call = partial
    try:
        result = await toolbox.dispatch("observe_pair", {})
        assert result["complete"] is False
        assert result["members"]["left"]["observed"]["arm"] == "left"
        assert result["members"]["right"]["error"]["code"] == "ownership_unavailable"
    finally:
        station.call = original
        await executor.close()
        journal.close()
