from __future__ import annotations

import argparse
import asyncio
import json
import signal
from pathlib import Path

from .config import StationConfig, TrialConfig, load
from .protocol import tool_contract
from .reporting import record_score, report, schedule
from .runner import run_trial
from .station import Station


async def controlled_run(*args, **kwargs):
    """SIGTERM enters the same closeout path as a deadline or Ctrl-C."""
    loop, task = asyncio.get_running_loop(), asyncio.current_task()
    old = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGTERM, lambda *_: loop.call_soon_threadsafe(task.cancel))
    try:
        return await run_trial(*args, **kwargs)
    finally:
        signal.signal(signal.SIGTERM, old)


def parser():
    root = argparse.ArgumentParser(description="Tool-only two-arm benchmark runner")
    commands = root.add_subparsers(dest="command", required=True)
    for name in ("run", "doctor"):
        sub = commands.add_parser(name)
        sub.add_argument("--station", required=True, type=Path)
        sub.add_argument("--trial", required=True, type=Path)
        if name == "run":
            sub.add_argument("--out", required=True, type=Path)
            sub.add_argument("--model")
            sub.add_argument("--allocation", type=Path)
            sub.add_argument("--trial-id")
    demo = commands.add_parser("demo", help="No network, credentials or hardware")
    demo.add_argument("--out", type=Path, required=True)
    demo.add_argument("--motion-seconds", type=float, default=0.25)
    tools = commands.add_parser("tools")
    tools.add_argument("--projection", action="store_true")
    allocation = commands.add_parser("schedule")
    for name in ("stations", "models", "tasks"):
        allocation.add_argument("--" + name, nargs="+", required=True)
    allocation.add_argument("--repetitions", type=int, default=5)
    allocation.add_argument("--seed", type=int, required=True)
    allocation.add_argument("--out", type=Path, required=True)
    scoring = commands.add_parser("score")
    scoring.add_argument("--run", type=Path, required=True)
    scoring.add_argument("--outcome", choices=["success", "failure", "invalid"], required=True)
    scoring.add_argument("--evidence", nargs="+", required=True)
    scoring.add_argument("--note", required=True)
    reporting = commands.add_parser("report")
    reporting.add_argument("--root", type=Path, required=True)
    recovery = commands.add_parser("resolve")
    recovery.add_argument("--station", type=Path, required=True)
    recovery.add_argument("--root", type=Path, required=True)
    recovery.add_argument("--note", required=True)
    recovery.add_argument("--operator-reconciled", action="store_true", required=True)
    return root


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        if args.command == "tools":
            result = tool_contract(args.projection)
        elif args.command == "demo":
            station = StationConfig(
                station_id="demo", backend="fake", fake_motion_s=args.motion_seconds
            )
            trial = TrialConfig(
                task_id="software-demo", prompt="Demonstrate two-arm job submission and completion."
            )
            path, summary = asyncio.run(controlled_run(station, trial, args.out))
            result = {"run_directory": str(path), **summary}
        elif args.command in {"run", "doctor"}:
            station, trial = load(args.station, StationConfig), load(args.trial, TrialConfig)
            if args.command == "doctor":
                result = asyncio.run(Station(station).doctor(trial))
            else:
                if bool(args.allocation) != bool(args.trial_id):
                    raise ValueError("Use --allocation and --trial-id together")
                if args.allocation:
                    if args.model:
                        raise ValueError("An allocated model cannot be overridden")
                    allocation = json.loads(args.allocation.read_text())
                    matches = [t for t in allocation["trials"] if t["trial_id"] == args.trial_id]
                    if len(matches) != 1:
                        raise ValueError("Allocation must name exactly one trial")
                    item = matches[0]
                    if item["station_id"] != station.station_id or item["task_id"] != trial.task_id:
                        raise ValueError("Station/task do not match the allocation")
                    trial = TrialConfig.model_validate(
                        dict(
                            trial.model_dump(), model=item["model"], allocation_id=item["trial_id"]
                        )
                    )
                elif args.model:
                    trial = TrialConfig.model_validate(dict(trial.model_dump(), model=args.model))
                path, summary = asyncio.run(controlled_run(station, trial, args.out))
                result = {"run_directory": str(path), **summary}
        elif args.command == "schedule":
            result = schedule(args.stations, args.models, args.tasks, args.repetitions, args.seed)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.open("x", encoding="utf-8") as stream:
                json.dump(result, stream, indent=2)
        elif args.command == "score":
            result = record_score(args.run, args.outcome, args.evidence, args.note)
        elif args.command == "report":
            result = report(args.root)
        elif args.command == "resolve":
            from filelock import FileLock

            station = load(args.station, StationConfig)
            if not args.note.strip():
                raise ValueError("Record the operator's reconciliation evidence")
            with FileLock(str(args.root / f".{station.station_id}.lock"), timeout=0):
                marker = args.root / f".{station.station_id}.unresolved.json"
                unresolved = json.loads(marker.read_text())
                run_id = unresolved["run_id"]
                if Path(run_id).name != run_id or not (args.root / run_id).is_dir():
                    raise ValueError("Invalid unresolved-run record")
                result = {
                    "resolved_by": "operator",
                    "run_id": run_id,
                    "note": args.note,
                    "application_verified_physical_state": False,
                }
                with (args.root / run_id / "operator-resolution.json").open(
                    "x", encoding="utf-8"
                ) as stream:
                    json.dump(result, stream, indent=2)
                marker.unlink()
        print(json.dumps(result, indent=2, allow_nan=False))
        if isinstance(result, dict) and (
            result.get("ready") is False
            or result.get("status")
            in {"failed", "preflight_failed", "budget_exhausted", "reconciliation_required"}
        ):
            return 1
        return 0
    except (KeyboardInterrupt, asyncio.CancelledError):
        print(json.dumps({"ok": False, "error": "Interrupted; inspect closeout and station state"}))
        return 130
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc), "type": type(exc).__name__}))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
