import json
import random
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4


def schedule(stations, models, tasks, repetitions, seed):
    if not stations or not models or not tasks or repetitions < 1:
        raise ValueError("Provide stations, models, tasks and positive repetitions")
    if (
        len(set(stations)) != len(stations)
        or len(set(models)) != len(models)
        or len(set(tasks)) != len(tasks)
    ):
        raise ValueError("Duplicate stations, models or tasks would confound allocation")
    rng = random.Random(seed)
    blocks = [
        (task, repeat, rotation)
        for repeat in range(repetitions)
        for task in tasks
        for rotation in range(len(models))
    ]
    rng.shuffle(blocks)
    schedule_id = uuid4().hex[:12]
    trials = []
    for block, (task, repeat, rotation) in enumerate(blocks):
        order = list(enumerate(stations))
        rng.shuffle(order)
        for index, station in order:
            trials.append(
                {
                    "trial_id": f"{schedule_id}-{len(trials) + 1}",
                    "station_id": station,
                    "model": models[(index + rotation + repeat) % len(models)],
                    "task_id": task,
                    "repeat": repeat,
                    "block": block,
                    "status": "allocated",
                }
            )
    return {
        "schema_version": 1,
        "seed": seed,
        "schedule_id": schedule_id,
        "trials": trials,
        "requires_physical_reset_between_trials": True,
    }


def record_score(run: Path, outcome: str, evidence: list[str], note: str):
    summary = json.loads((run / "summary.json").read_text())
    if not evidence or not note.strip():
        raise ValueError("Independent scoring requires evidence and a reviewer note")
    verified = []
    for filename in evidence:
        path = Path(filename).resolve()
        path.relative_to(run.resolve())
        if not path.is_file():
            raise ValueError("Evidence must be an existing file within this run bundle")
        verified.append(str(path.relative_to(run.resolve())))
    score = {
        "outcome": outcome,
        "evidence": verified,
        "note": note,
        "simulation": summary["simulation"],
        "source": "operator_review",
        "reviewed_utc": datetime.now(timezone.utc).isoformat(),
    }
    with (run / "score.json").open("x", encoding="utf-8") as stream:
        json.dump(score, stream, indent=2)
    return score


def report(root: Path):
    groups = defaultdict(list)
    for path in sorted(root.glob("*/summary.json")):
        summary = json.loads(path.read_text())
        score_path = path.with_name("score.json")
        score = json.loads(score_path.read_text()) if score_path.exists() else {}
        groups[
            (
                summary["model"],
                summary["task_id"],
                summary.get("condition_sha256"),
                summary["simulation"],
            )
        ].append((summary, score))
    rows = []
    for (model, task, condition, simulation), attempts in groups.items():
        outcomes = Counter(score.get("outcome", "unscored") for _, score in attempts)
        scored = outcomes["success"] + outcomes["failure"]
        rows.append(
            {
                "model": model,
                "task_id": task,
                "condition_sha256": condition,
                "simulation": simulation,
                "attempts": len(attempts),
                "run_statuses": dict(Counter(s["status"] for s, _ in attempts)),
                "review_outcomes": dict(outcomes),
                "success_rate_among_scored_valid_attempts": outcomes["success"] / scored
                if scored
                else None,
                "total_tokens": sum(s.get("usage", {}).get("total_tokens", 0) for s, _ in attempts),
                "mean_elapsed_s": sum(s["elapsed_s"] for s, _ in attempts) / len(attempts),
            }
        )
    return rows
