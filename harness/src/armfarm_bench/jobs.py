from __future__ import annotations

import asyncio
from dataclasses import dataclass

from .protocol import ADMIN_OPERATIONS, PREVIEW_OPERATIONS
from .station import compact, observation_problem
from .transport import ArmError


@dataclass
class Job:
    job_id: str
    arm: str
    operation: str
    values: dict
    dependencies: tuple[str, ...] = ()
    status: str = "submitted"
    task: asyncio.Task | None = None

    @property
    def arms(self):
        return ("left", "right") if self.arm == "pair" else (self.arm,)


class Executor:
    def __init__(self, station, journal, max_actions):
        self.station, self.journal = station, journal
        self.max_actions, self.action_count = max_actions, 0
        self.jobs = {}
        self.active = {}
        self.events = asyncio.Queue()
        self.serial = asyncio.Lock()
        self.halted = False
        self.fault = asyncio.Event()
        self.paused = set()
        self.unknown = False

    def emit(self, event):
        saved = self.journal.write("job_event", **event)
        self.events.put_nowait({"seq": saved["seq"], "elapsed_s": saved["elapsed_s"], **event})

    def submit(self, arm, operation, values):
        arms = ("left", "right") if arm == "pair" else (arm,)
        recovery = operation in ADMIN_OPERATIONS or values.get("resume_after_pause") is True
        if self.halted or (any(side in self.paused for side in arms) and not recovery):
            raise ArmError(
                "stopped", "This arm requires operator reconciliation before further jobs"
            )
        if operation not in PREVIEW_OPERATIONS and self.action_count >= self.max_actions:
            raise ArmError("action_limit", "Trial action budget exhausted")
        job_id = f"{self.journal.run_id}-{len(self.jobs) + 1}"
        dependencies = tuple(dict.fromkeys(self.active[a] for a in arms if a in self.active))
        job = Job(job_id, arm, operation, dict(values), dependencies)
        self.journal.write(
            "job_submitted",
            job_id=job_id,
            arm=arm,
            operation=operation,
            arguments=values,
            dependencies=dependencies,
        )
        self.jobs[job_id] = job
        for side in arms:
            self.active[side] = job_id
        if operation not in PREVIEW_OPERATIONS:
            self.action_count += 1
        job.task = asyncio.create_task(self._execute(job), name=job_id)
        return {
            "job_id": job_id,
            "arm": arm,
            "status": "submitted",
            "accepted_by": "application",
            "motion_mode": "station_serial",
            "completion_pending": True,
            "depends_on": list(dependencies),
        }

    async def _execute(self, job):
        result = None
        try:
            # Shield predecessors: cancelling a queued dependent must not cancel a live move.
            if job.dependencies:
                await asyncio.gather(
                    *(asyncio.shield(self.jobs[key].task) for key in job.dependencies),
                    return_exceptions=True,
                )
                if any(self.jobs[key].status != "completed" for key in job.dependencies):
                    job.status = "cancelled"
                    self.emit(
                        {
                            "event": "action_cancelled",
                            "job_id": job.job_id,
                            "arm": job.arm,
                            "reason": "dependency_failed",
                            "depends_on": list(job.dependencies),
                        }
                    )
                    return
            # Serialize controller work, including plans that depend on the peer pose.
            # Inference, camera reads and stops never acquire this lock.
            async with self.serial:
                recovery = (
                    job.operation in ADMIN_OPERATIONS
                    or job.values.get("resume_after_pause") is True
                )
                if self.halted or (any(a in self.paused for a in job.arms) and not recovery):
                    job.status = "cancelled"
                    self.emit({"event": "action_cancelled", "job_id": job.job_id, "arm": job.arm})
                    return
                generations = {}
                for side in job.arms:
                    observation = await self.station.call(side, "observe")
                    if recovery:
                        expected = job.values.get("expected_stop_generation")
                        if (
                            type(expected) is not int
                            or observation.get("stop_generation") != expected
                        ):
                            raise ArmError(
                                "stale_stop",
                                "Operator approval no longer matches the stop generation",
                            )
                    if job.operation not in ADMIN_OPERATIONS:
                        checked = dict(observation)
                        if job.values.get("resume_after_pause") is True:
                            checked["resume_required"] = False
                        problem = observation_problem(
                            checked, self.station.config.max_observation_age_s
                        )
                        if problem:
                            raise ArmError(
                                problem, "Fresh enabled feedback is required before dispatch"
                            )
                    generations[side] = observation.get("stop_generation")
                if self.halted or (any(a in self.paused for a in job.arms) and not recovery):
                    raise ArmError("stopped", "Stop superseded dispatch")
                if job.operation == "gripper_pair":
                    job.values["expected_stop_generations"] = generations
                elif job.arm != "pair" and job.operation not in PREVIEW_OPERATIONS:
                    job.values.setdefault("expected_stop_generation", generations[job.arm])
                job.status = "dispatched"
                self.journal.write("job_dispatched", job_id=job.job_id, arm=job.arm)
                result = await self.station.call(
                    "left" if job.arm == "pair" else job.arm, job.operation, job.values, job.job_id
                )
                error = result.get("error")
                failed = (
                    error
                    or result.get("ok") is False
                    or result.get("planned") is False
                    or result.get("executed") is False
                    and job.operation not in PREVIEW_OPERATIONS
                    or result.get("completed") is False
                    or result.get("timed_out") is True
                    or result.get("reached") is False
                    and job.operation not in {"gripper", "gripper_pair"}
                    or job.operation == "gripper"
                    and result.get("reached") is False
                    and result.get("completed") is not True
                    or result.get("recovery_completed") is False
                )
                if failed:
                    error = error if isinstance(error, dict) else {}
                    raise ArmError(
                        error.get("code", "action_incomplete"),
                        error.get("message", "Station did not confirm completion"),
                        uncertain=result.get("outcome_unknown") is True
                        or error.get("outcome_unknown") is True,
                    )
                job.status = "completed"
                if recovery:
                    self.paused.difference_update(job.arms)
                self.emit(
                    {
                        "event": "action_completed",
                        "job_id": job.job_id,
                        "arm": job.arm,
                        "operation": job.operation,
                        "result": compact(result),
                    }
                )
        except ArmError as exc:
            job.status = "unknown" if exc.uncertain else "failed"
            self.unknown |= exc.uncertain
            self.emit(
                {
                    "event": "action_" + job.status,
                    "job_id": job.job_id,
                    "arm": job.arm,
                    "operation": job.operation,
                    "error": exc.as_dict(),
                    "result": compact(result) if result is not None else None,
                }
            )
            # Unknown outcomes or bad feedback end the trial. Planner refusals can be replanned.
            if exc.uncertain or exc.code in {
                "stale_or_missing_feedback",
                "operator_recovery_required",
                "motor_not_ready",
                "enabled_motor_feedback_missing",
                "arm_not_ready",
            }:
                self.halted = True
                self.fault.set()
        except asyncio.CancelledError:
            if job.status == "cancelled":
                raise
            if job.status == "dispatched":
                job.status, self.unknown = "unknown", True
            else:
                job.status = "cancelled"
            self.emit({"event": "action_" + job.status, "job_id": job.job_id, "arm": job.arm})
            raise
        except Exception as exc:
            job.status, self.unknown, self.halted = "unknown", True, True
            self.emit(
                {
                    "event": "action_unknown",
                    "job_id": job.job_id,
                    "arm": job.arm,
                    "error": {"code": "application_error", "type": type(exc).__name__},
                }
            )
            self.fault.set()
        finally:
            for side in job.arms:
                if self.active.get(side) == job.job_id:
                    self.active.pop(side, None)

    def drain(self):
        events = []
        while not self.events.empty():
            events.append(self.events.get_nowait())
        return events

    async def wait_events(self, timeout):
        events = self.drain()
        if events or not self.active or timeout == 0:
            return events
        try:
            first = await asyncio.wait_for(self.events.get(), timeout)
            return [first, *self.drain()]
        except TimeoutError:
            return []

    def cancel_queued(self, arm):
        self.paused.add(arm)
        for job in self.jobs.values():
            if arm in job.arms and job.status == "submitted":
                job.status = "cancelled"
                for side in job.arms:
                    if self.active.get(side) == job.job_id:
                        self.active.pop(side, None)
                self.emit({"event": "action_cancelled", "job_id": job.job_id, "arm": job.arm})
                job.task.cancel()
        # A cancelled tail must not hide its still-running predecessor from finish().
        for side in ("left", "right"):
            remaining = [
                j.job_id
                for j in self.jobs.values()
                if side in j.arms and j.status in {"submitted", "dispatched"}
            ]
            if remaining:
                self.active[side] = remaining[-1]

    async def stop(self, arm):
        self.cancel_queued(arm)
        try:
            result = await self.station.call(arm, "stop")
            self.emit({"event": "stop_result", "arm": arm, "result": compact(result)})
            return result
        except Exception as exc:
            self.unknown, self.halted = True, True
            self.fault.set()
            self.emit({"event": "stop_unknown", "arm": arm, "error": type(exc).__name__})
            raise

    async def stop_pair(self):
        for arm in ("left", "right"):
            self.cancel_queued(arm)
        try:
            result = await self.station.call("left", "stop_pair")
            self.emit({"event": "stop_result", "arm": "pair", "result": compact(result)})
            return result
        except Exception:
            self.unknown, self.halted = True, True
            self.fault.set()
            raise

    async def close(self):
        self.halted = True
        # Independent connections: Stop never queues behind a controller action.
        stops = await asyncio.gather(
            *(self.stop(arm) for arm in ("left", "right")), return_exceptions=True
        )
        tasks = [job.task for job in self.jobs.values() if job.task]
        if tasks:
            done, pending = await asyncio.wait(tasks, timeout=self.station.config.read_timeout_s)
            for task in pending:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
        observations = await asyncio.gather(
            *(self.station.call(arm, "observe") for arm in ("left", "right")),
            return_exceptions=True,
        )
        stationary = all(
            isinstance(o, dict)
            and o.get("fresh") is True
            and o.get("state") not in {"moving", "inactive", "faulted", "fault"}
            and type(o.get("age_seconds")) in (float, int)
            and 0 <= o["age_seconds"] <= self.station.config.max_observation_age_s
            and isinstance(o.get("motors"), list)
            and len(o["motors"]) == 7
            and all(
                m.get("connected") is True
                and not m.get("faults")
                and type(m.get("age_seconds")) in (int, float)
                and 0 <= m["age_seconds"] <= self.station.config.max_observation_age_s
                and type(m.get("velocity_rad_s")) in (int, float)
                and abs(m["velocity_rad_s"]) < 0.05
                for m in o["motors"]
            )
            for o in observations
        )
        clean = not self.unknown and not any(isinstance(s, Exception) for s in stops) and stationary
        self.journal.write(
            "closeout", clean=clean, stationary_feedback=stationary, unknown_outcome=self.unknown
        )
        return clean
