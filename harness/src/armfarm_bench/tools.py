import asyncio
import json
from uuid import uuid4

from inspect_ai.model import ContentImage, ContentText
from pydantic import ValidationError

from .protocol import ADMIN_OPERATIONS, GEOMETRY_TOOLS, READ_TOOLS, TOOLS, ResumeArgs
from .station import compact
from .transport import ArmError


class Toolbox:
    def __init__(self, station, executor, trial):
        self.station, self.executor, self.trial = station, executor, trial
        self.images = 0
        self.finished = None
        self.approvals = list(trial.operator_approvals)
        self.turn_ids = {}

    def validate(self, name, arguments):
        if name not in TOOLS or (name in GEOMETRY_TOOLS and not self.trial.require_projection):
            raise ArmError("unknown_tool", "Tool is not in this trial's fixed allowlist")
        cls = TOOLS[name][0]
        try:
            return cls.model_validate(arguments)
        except ValidationError as exc:
            raise ArmError(
                "invalid_arguments",
                json.dumps(
                    exc.errors(include_input=False, include_url=False, include_context=False)
                ),
            ) from exc

    def approval(self, arm, operation, generation):
        if self.station.config.backend != "operator":
            raise ArmError("operator_approval_required", "Explicit operator profile required")
        for approval in self.approvals:
            if (approval.arm, approval.operation, approval.expected_stop_generation) == (
                arm,
                operation,
                generation,
            ):
                return approval
        raise ArmError(
            "operator_approval_required",
            "No unused operator approval for this arm, operation and stop generation",
        )

    async def dispatch(self, name, arguments):
        args = self.validate(name, arguments)
        if self.finished is not None:
            raise ArmError("finished", "Trial already finished")
        if name in {"observe", "capabilities", "guide", "contract", "telemetry"}:
            values = args.model_dump(exclude={"arm"}, exclude_none=True)
            if name == "contract" and "operation" in values:
                values["contract_operation"] = values.pop("operation")
            result = await self.station.call(args.arm, name, values)
            if name == "capabilities":
                self.station.capabilities[args.arm] = result
            return compact(result)
        if name == "observe_pair":

            async def member(arm):
                try:
                    return {
                        "ok": True,
                        "observed": compact(await self.station.call(arm, "observe")),
                    }
                except ArmError as exc:
                    return {"ok": False, "error": exc.as_dict()}

            states = await asyncio.gather(*(member(arm) for arm in ("left", "right")))
            return {
                "atomic_snapshot": False,
                "complete": all(s["ok"] for s in states),
                "members": dict(zip(("left", "right"), states, strict=True)),
            }
        if name == "camera":
            if self.images >= self.trial.limits.max_images:
                raise ArmError("image_limit", "Image budget exhausted")
            # Count attempts as well as available frames to bound repeated unavailable reads.
            self.images += 1
            metadata, image = await self.station.camera(args.camera_id)
            if image:
                return [ContentText(text=json.dumps(metadata)), ContentImage(image=image)]
            return metadata
        if name.startswith("submit_"):
            operation = name.removeprefix("submit_")
            arm = getattr(args, "arm", "pair")
            self.check_operation(arm, operation)
            approval = None
            values = args.model_dump(exclude={"arm"}, exclude_none=True)
            if operation in {"move", "plan", "go", "leave_parking_spot"}:
                self.check_pose(args.arm, args)
                values = args.payload()
            elif operation in {"nudge", "nudge_plan"}:
                values = {"adjustment": values}
            elif operation == "plan_pair":
                for side in ("left", "right"):
                    self.check_pose(side, getattr(args, side))
                values = {
                    "targets": {side: getattr(args, side).target() for side in ("left", "right")}
                }
                if args.payloads:
                    values["payloads"] = args.payloads.model_dump()
            elif operation == "gripper_pair":
                if not all(
                    self.station.capabilities[a].get("synchronized_gripper_start") is True
                    for a in ("left", "right")
                ):
                    raise ArmError(
                        "unsupported", "Station does not advertise coordinated gripper start"
                    )
                values = {"openings": values}
            if operation in ADMIN_OPERATIONS:
                approval = self.approval(arm, operation, args.expected_stop_generation)
                values["operator_confirmed"] = True
            elif isinstance(args, ResumeArgs):
                values.pop("resume_after_pause", None)
                values.pop("expected_stop_generation", None)
                if args.resume_after_pause:
                    if operation not in {"move", "go", "leave_parking_spot", "gripper", "park"}:
                        raise ArmError("invalid_arguments", "Preview cannot resume a paused arm")
                    approval = self.approval(arm, "resume", args.expected_stop_generation)
                    values.update(
                        resume_after_pause=True,
                        expected_stop_generation=args.expected_stop_generation,
                    )
                elif args.expected_stop_generation is not None:
                    values["expected_stop_generation"] = args.expected_stop_generation
            receipt = self.executor.submit(arm, operation, values)
            if approval:
                self.approvals.remove(approval)
                self.executor.journal.write(
                    "operator_approval_consumed", job_id=receipt["job_id"], **approval.model_dump()
                )
            return receipt
        if name == "stop":
            return compact(await self.executor.stop(args.arm))
        if name == "stop_pair":
            self.check_operation("pair", "stop_pair")
            return compact(await self.executor.stop_pair())
        if name in {"turn_start", "turn_end"}:
            if name == "turn_start":
                if args.arm in self.turn_ids:
                    raise ArmError("turn_active", "End the current turn before starting another")
                turn_id = uuid4().hex
                result = await self.station.call(args.arm, name, {"turn_id": turn_id})
                self.turn_ids[args.arm] = turn_id
            else:
                if args.arm not in self.turn_ids:
                    raise ArmError("no_turn", "No turn was started through this trial")
                result = await self.station.call(
                    args.arm, name, {"turn_id": self.turn_ids[args.arm], "success": args.success}
                )
                self.turn_ids.pop(args.arm)
            return compact(result)
        if name == "wait_events":
            return {
                "events": await self.executor.wait_events(args.timeout_s),
                "pending_jobs": list(dict.fromkeys(self.executor.active.values())),
            }
        if name in GEOMETRY_TOOLS:
            if name == "project_point":
                values = {"wood_xyz_mm": [args.x_mm, args.y_mm, args.z_mm]}
            else:
                values = {"pixel": [args.x_pixel, args.y_pixel]}
                if name == "project_pixel":
                    values["height_mm"] = args.height_mm
            if name == "annotate":
                if self.images >= self.trial.limits.max_images:
                    raise ArmError("image_limit", "Image budget exhausted")
                self.images += 1
            result, image = await self.station.geometry(name, args.frame_id, values)
            return (
                [ContentText(text=json.dumps(result)), ContentImage(image=image)]
                if image
                else result
            )
        if name == "finish":
            if self.executor.active:
                raise ArmError("jobs_pending", "Wait for all submitted jobs before finishing")
            if not self.executor.events.empty():
                raise ArmError(
                    "events_pending", "Read outstanding completion events before finishing"
                )
            self.finished = args.summary
            return {"finished": True, "physical_success": "unscored"}
        raise AssertionError("Unimplemented allowlisted tool")

    def check_operation(self, arm, operation):
        if operation in {"rotate", "rotate_plan"}:
            key = "rotate-plan" if operation == "rotate_plan" else "rotate"
            if (
                self.station.config.backend != "operator"
                or key not in self.station.capabilities.get(arm, {}).get("client_expansions", {})
            ):
                raise ArmError(
                    "unsupported",
                    "Relative rotation requires the advertised commissioned operator helper",
                )
            return
        required = {
            "go": {"plan", "move"},
            "leave_parking_spot": {"plan", "move"},
            "nudge": {"nudge_plan", "nudge_move"},
        }.get(operation, {operation})
        for side in ("left", "right") if arm == "pair" else (arm,):
            if not required <= set(self.station.capabilities.get(side, {}).get("operations", [])):
                raise ArmError(
                    "unsupported", "Operation is not advertised by the bound station: " + operation
                )

    def check_pose(self, arm, args):
        caps = self.station.capabilities[arm]
        # The commissioned matrix target is used by ArmClient.rotate even on older
        # brokers whose short orientation list omits it. Its contract is explicit.
        matrix_contract = self.station.config.backend == "operator" and "rotate" in caps.get(
            "client_expansions", {}
        )
        if args.orientation not in caps.get("orientations", []) and not (
            args.orientation == "matrix" and matrix_contract
        ):
            raise ArmError("unsupported", "Orientation is not advertised by the bound station")
        if args.orientation == "maintain" and caps.get("maintain_orientation_protocol") != 1:
            raise ArmError("unsupported", "Measured maintain orientation is not advertised")

    async def dispatch_batch(self, calls):
        """Validate before effects; concurrent reads, ordered enqueue, correlated results."""
        invalid = {}
        for index, call in enumerate(calls):
            try:
                if call.parse_error:
                    raise ArmError("invalid_arguments", "Malformed tool arguments")
                self.validate(call.function, call.arguments)
                if call.function == "finish" and index != len(calls) - 1:
                    raise ArmError("invalid_batch", "finish must be the last call")
            except ArmError as exc:
                invalid[index] = exc.as_dict()
        if invalid:
            return [
                {
                    "ok": False,
                    "error": invalid.get(
                        index,
                        {
                            "code": "batch_rejected",
                            "message": "No calls executed: another call failed validation",
                            "outcome_unknown": False,
                        },
                    ),
                }
                for index in range(len(calls))
            ]

        async def execute(call):
            try:
                return await self.dispatch(call.function, call.arguments)
            except ArmError as exc:
                return {"ok": False, "error": exc.as_dict()}

        results, reads, failed_arms, submitted = [None] * len(calls), {}, set(), {}
        try:
            for index, call in enumerate(calls):
                if call.function in READ_TOOLS:
                    reads[index] = asyncio.create_task(execute(call))
                    continue
                if call.function in {"finish", "wait_events"}:
                    for key, task in reads.items():
                        results[key] = await task
                    reads.clear()
                if call.function.startswith("submit_"):
                    arms = {call.arguments["arm"]} if "arm" in call.arguments else {"left", "right"}
                    for side, job_ids in submitted.items():
                        if any(
                            self.executor.jobs[key].status in {"failed", "cancelled", "unknown"}
                            for key in job_ids
                        ):
                            failed_arms.add(side)
                    if arms & failed_arms:
                        results[index] = {
                            "ok": False,
                            "error": {
                                "code": "dependency_failed",
                                "message": "Earlier submission for this arm failed in this response",
                                "outcome_unknown": False,
                            },
                        }
                        continue
                results[index] = await execute(call)
                if call.function.startswith("submit_"):
                    if results[index].get("ok") is False:
                        failed_arms.update(arms)
                    else:
                        for side in arms:
                            submitted.setdefault(side, []).append(results[index]["job_id"])
            for index, task in reads.items():
                results[index] = await task
            return results
        finally:
            for task in reads.values():
                if not task.done():
                    task.cancel()
            await asyncio.gather(*reads.values(), return_exceptions=True)
