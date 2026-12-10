from __future__ import annotations

import asyncio
import importlib.metadata
import json
import time
from pathlib import Path

from inspect_ai.model import ChatMessageSystem, ChatMessageTool, ChatMessageUser

from . import __version__
from .config import StationConfig, TrialConfig, digest
from .jobs import Executor
from .journal import Journal
from .models import InspectModel, ScriptedDemo, reasoning_record
from .protocol import SYSTEM_PROMPT, tool_contract
from .station import Station, compact
from .tools import Toolbox
from .transport import ArmError


class BudgetExceeded(Exception):
    pass


async def await_or_fault(operation, executor, timeout=None):
    generation = asyncio.create_task(operation)
    fault = asyncio.create_task(executor.fault.wait())
    try:
        done, _ = await asyncio.wait(
            {generation, fault}, timeout=timeout, return_when=asyncio.FIRST_COMPLETED
        )
        if fault in done:
            raise ArmError(
                "station_fault", "Controller outcome requires reconciliation", uncertain=True
            )
        if generation not in done:
            raise BudgetExceeded("model_timeout")
        return generation.result()
    finally:
        for task in (generation, fault):
            if not task.done():
                task.cancel()
        await asyncio.gather(generation, fault, return_exceptions=True)


async def run_trial(
    station_config: StationConfig, trial: TrialConfig, output_root: Path, *, model=None, fake=None
):
    if trial.model == "scripted/demo" and station_config.backend != "fake":
        raise ValueError("Scripted demo is restricted to the fake backend")
    journal = Journal(output_root.resolve(), station_config.station_id)
    executor = None
    summary = {
        "run_id": journal.run_id,
        "station_id": station_config.station_id,
        "access_profile": station_config.backend,
        "task_id": trial.task_id,
        "model": trial.model,
        "simulation": station_config.backend == "fake",
        "status": "starting",
        "physical_success": "unscored",
        "model_calls": 0,
        "tool_calls": 0,
        "usage": {},
        "model_seconds": 0.0,
        "reasoning_capture": trial.reasoning_capture,
        "reasoning_responses": {"readable": 0, "opaque_only": 0, "not_returned": 0},
    }
    physical_open = False
    try:
        if trial.allocation_id:
            allocation = output_root.resolve() / (".allocation-" + trial.allocation_id + ".json")
            with allocation.open("x", encoding="utf-8") as stream:
                json.dump({"run_id": journal.run_id, "allocation_id": trial.allocation_id}, stream)
            summary["allocation_id"] = trial.allocation_id
        contract = tool_contract(trial.require_projection)
        manifest = {
            "application_version": __version__,
            "inspect_ai_version": importlib.metadata.version("inspect-ai"),
            "station": station_config.model_dump(),
            "trial": trial.model_dump(),
            "tool_contract": contract,
            "system_prompt": SYSTEM_PROMPT,
            "contract_sha256": digest(contract),
            "prompt_sha256": digest(SYSTEM_PROMPT),
            "execution_policy": "immediate-receipt-v2; station_serial+native_pair; multi-call; ordered-dependencies; no-replay; no-compaction",
        }
        journal.save("manifest.json", manifest)
        summary["condition_sha256"] = digest(
            {
                "trial": trial.model_dump(exclude={"allocation_id"}),
                "contract": contract,
                "system": SYSTEM_PROMPT,
                "motion_mode": station_config.motion_mode,
                "access_profile": station_config.backend,
                "controller_revision": station_config.expected_controller_revision,
            }
        )
        station = Station(station_config, journal, fake)
        report = await station.doctor(trial)
        journal.save("preflight.json", report)
        if not report["ready"]:
            summary["status"] = "preflight_failed"
            return journal.path, summary
        # Validate provider configuration before marking a physical run open.
        model = model or (ScriptedDemo() if trial.model == "scripted/demo" else InspectModel(trial))
        if station_config.backend != "fake":
            journal.mark_physical_open()
            physical_open = True
        executor = Executor(station, journal, trial.limits.max_actions)
        toolbox = Toolbox(station, executor, trial)
        journal.write(
            "model_configuration",
            config=(
                model.config.model_dump(exclude_none=True)
                if isinstance(model, InspectModel)
                else {"scripted": True}
            ),
            reasoning_policy=getattr(model, "reasoning_policy", {"scripted": True}),
        )
        messages = [
            ChatMessageSystem(content=SYSTEM_PROMPT),
            ChatMessageUser(content=trial.prompt),
            ChatMessageUser(
                content=json.dumps(
                    {
                        "source": "station_environment",
                        "limits": trial.limits.model_dump(),
                        "operator_approvals": [a.model_dump() for a in trial.operator_approvals],
                        "initial": {
                            arm: compact(value["observation"])
                            for arm, value in report["arms"].items()
                        },
                    }
                )
            ),
        ]
        started = time.monotonic()
        message_cursor = 0
        async with asyncio.timeout(trial.limits.wall_time_s):
            while toolbox.finished is None:
                if executor.halted:
                    raise ArmError(
                        "station_fault", "Trial halted pending reconciliation", uncertain=True
                    )
                if summary["model_calls"] >= trial.limits.max_model_calls:
                    raise BudgetExceeded("model_call_limit")
                events = executor.drain()
                if events:
                    messages.append(
                        ChatMessageUser(
                            content=json.dumps({"source": "station_environment", "events": events})
                        )
                    )
                    journal.write("events_delivered", event_sequences=[e["seq"] for e in events])
                # Reconstruct exact model inputs from append-only context records without
                # copying every earlier image into the journal on every generation.
                journal.write(
                    "context_append",
                    start_index=message_cursor,
                    messages=[
                        m.model_dump(mode="json", exclude_none=True)
                        for m in messages[message_cursor:]
                    ],
                )
                message_cursor = len(messages)
                journal.write("model_request", context_message_count=message_cursor)
                tick = time.monotonic()
                output = await await_or_fault(
                    model.generate(messages, contract), executor, trial.limits.model_timeout_s
                )
                summary["model_seconds"] += time.monotonic() - tick
                summary["model_calls"] += 1
                journal.write(
                    "model_response", response=output.model_dump(mode="json", exclude_none=True)
                )
                reasoning = reasoning_record(
                    output, summary["model_calls"], trial.reasoning_capture
                )
                journal.reasoning(reasoning)
                summary["reasoning_responses"][reasoning["status"]] += 1
                if output.error:
                    raise RuntimeError("Provider returned a model error")
                if output.fallback is not None:
                    raise RuntimeError("Provider fallback is outside this benchmark condition")
                if output.usage:
                    for key, value in output.usage.model_dump(exclude_none=True).items():
                        summary["usage"][key] = summary["usage"].get(key, 0) + value
                if (
                    trial.limits.max_total_tokens is not None
                    and summary["usage"].get("total_tokens", 0) >= trial.limits.max_total_tokens
                ):
                    raise BudgetExceeded("token_limit")
                if output.stop_reason in {"model_length", "max_tokens", "content_filter"}:
                    raise BudgetExceeded("model_stop:" + output.stop_reason)
                # Preserve provider reasoning/signatures/metadata unchanged for the next request.
                messages.append(output.message)
                calls = output.message.tool_calls or []
                if not calls:
                    if executor.active:
                        events = await executor.wait_events(30.0)
                        messages.append(
                            ChatMessageUser(
                                content=json.dumps(
                                    {"source": "station_environment", "events": events}
                                )
                            )
                        )
                        journal.write(
                            "events_delivered", event_sequences=[e["seq"] for e in events]
                        )
                    else:
                        messages.append(
                            ChatMessageUser(
                                content="Use an available tool, or finish to declare completion."
                            )
                        )
                    continue
                if summary["tool_calls"] + len(calls) > trial.limits.max_tool_calls:
                    raise BudgetExceeded("tool_call_limit")
                for call in calls:
                    summary["tool_calls"] += 1
                    journal.write(
                        "tool_request",
                        tool=call.function,
                        call_id=call.id,
                        arguments=call.arguments,
                    )
                results = await await_or_fault(toolbox.dispatch_batch(calls), executor)
                for call, result in zip(calls, results, strict=True):
                    content = (
                        result if isinstance(result, list) else json.dumps(result, allow_nan=False)
                    )
                    messages.append(
                        ChatMessageTool(
                            content=content, tool_call_id=call.id, function=call.function
                        )
                    )
                    journal.write(
                        "tool_response",
                        call_id=call.id,
                        tool=call.function,
                        content=[c.model_dump(mode="json") for c in content]
                        if isinstance(content, list)
                        else result,
                    )
                    if call.function == "wait_events" and isinstance(result, dict):
                        journal.write(
                            "events_delivered",
                            event_sequences=[e["seq"] for e in result.get("events", [])],
                        )
        summary.update(
            status="completed",
            agent_claim=toolbox.finished,
            trial_seconds=time.monotonic() - started,
            images=toolbox.images,
        )
    except (TimeoutError, BudgetExceeded) as exc:
        summary.update(status="budget_exhausted", reason=str(exc) or "wall_time_limit")
    except asyncio.CancelledError:
        summary.update(status="interrupted", reason="Run cancelled")
        raise
    except Exception as exc:
        summary.update(status="failed", error_type=type(exc).__name__)
        if isinstance(exc, ArmError):
            summary["error"] = exc.as_dict()
        journal.write("trial_error", error_type=type(exc).__name__)
    finally:
        if executor:
            try:
                clean = await executor.close()
            except Exception as exc:
                clean = False
                journal.write("closeout_error", error_type=type(exc).__name__)
            summary["closeout_clean"] = clean
            summary["actions"] = executor.action_count
            summary["jobs"] = {key: job.status for key, job in executor.jobs.items()}
            if physical_open and clean:
                journal.clear_physical_open()
            if not clean:
                summary["status"] = "reconciliation_required"
        summary["elapsed_s"] = time.monotonic() - journal.started
        journal.save("summary.json", summary)
        journal.write("trial_closed", summary=summary)
        journal.close()
    return journal.path, summary
