import asyncio
import json
import time

import pytest

from armfarm_bench.config import StationConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.jobs import Executor
from armfarm_bench.journal import Journal
from armfarm_bench.station import Station
from armfarm_bench.transport import ArmError


def fixture(tmp_path, duration=0.2, fake=None):
    journal = Journal(tmp_path, "test")
    station = Station(
        StationConfig(station_id="test", backend="fake", fake_motion_s=duration), journal, fake
    )
    return station, journal, Executor(station, journal, 10)


async def test_two_submissions_return_before_nine_second_motion_finishes(tmp_path):
    station, journal, executor = fixture(tmp_path, 9.0)
    target = {"target": {"position_mm": [1.0, 2.0, 100.0]}}
    tick = time.monotonic()
    right = executor.submit("right", "move", target)
    await asyncio.sleep(0.02)
    left = executor.submit("left", "move", target)
    assert time.monotonic() - tick < 1.0
    assert right["completion_pending"] and left["completion_pending"]
    assert executor.jobs[right["job_id"]].status == "dispatched"
    assert executor.jobs[left["job_id"]].status == "submitted"
    assert [op for _, _, op, _ in station.fake.history].count("move") == 1
    assert await executor.close()
    assert [op for _, _, op, _ in station.fake.history].count("move") == 1
    journal.close()


async def test_each_completion_delivered_once_and_station_serial(tmp_path):
    station, journal, executor = fixture(tmp_path, 0.05)
    executor.submit("right", "gripper", {"opening": 0.5})
    executor.submit("left", "gripper", {"opening": 0.5})
    await asyncio.gather(*(j.task for j in executor.jobs.values()))
    events = executor.drain()
    assert len(events) == 2
    assert len({e["job_id"] for e in events}) == 2
    assert executor.drain() == []
    records = [
        json.loads(line) for line in (journal.path / "events.jsonl").read_text().splitlines()
    ]
    first_complete = next(e["seq"] for e in records if e["kind"] == "job_event")
    second_dispatch = [e["seq"] for e in records if e["kind"] == "job_dispatched"][1]
    assert first_complete < second_dispatch
    await executor.close()
    journal.close()


async def test_same_arm_queue_cancel_before_task_starts(tmp_path):
    station, journal, executor = fixture(tmp_path)
    receipt = executor.submit("left", "gripper", {"opening": 0.1})
    second = executor.submit("left", "gripper", {"opening": 0.2})
    assert second["depends_on"] == [receipt["job_id"]]
    await executor.stop("left")
    await asyncio.sleep(0)
    assert not executor.active
    assert executor.jobs[receipt["job_id"]].status == "cancelled"
    assert executor.jobs[second["job_id"]].status == "cancelled"
    assert not any(op == "gripper" for _, _, op, _ in station.fake.history)
    await executor.close()
    journal.close()


async def test_unknown_outcome_blocks_further_jobs_and_is_not_replayed(tmp_path):
    class Broken(FakeStation):
        async def request(self, arm, operation, values, request_id, timeout):
            if operation == "move":
                self.history.append((time.monotonic(), arm, operation, request_id))
                raise ArmError("transport", "Connection lost", uncertain=True)
            return await super().request(arm, operation, values, request_id, timeout)

    station, journal, executor = fixture(tmp_path, fake=Broken())
    executor.submit("left", "move", {})
    await asyncio.gather(*(j.task for j in executor.jobs.values()))
    assert executor.fault.is_set()
    with pytest.raises(ArmError, match="stopped"):
        executor.submit("right", "move", {})
    assert not await executor.close()
    assert sum(op == "move" for _, _, op, _ in station.fake.history) == 1
    journal.close()


async def test_finish_requires_delivery_of_completed_job_event(tmp_path):
    from armfarm_bench.config import TrialConfig
    from armfarm_bench.tools import Toolbox

    station, journal, executor = fixture(tmp_path, 0.01)
    toolbox = Toolbox(station, executor, TrialConfig(task_id="test", prompt="test"))
    executor.submit("left", "gripper", {"opening": 0.5})
    await asyncio.gather(*(job.task for job in executor.jobs.values()))
    assert not executor.active
    with pytest.raises(ArmError, match="events_pending"):
        await toolbox.dispatch("finish", {"summary": "Done"})
    executor.drain()
    assert (await toolbox.dispatch("finish", {"summary": "Done"}))["finished"]
    await executor.close()
    journal.close()
