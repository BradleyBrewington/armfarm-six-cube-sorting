from collections import Counter

from armfarm_bench.reporting import schedule


def test_balanced_three_station_allocations():
    plan = schedule(
        ["p2", "p3", "p4"], ["openai/a", "anthropic/b", "google/c"], ["pick", "place"], 2, 42
    )
    assert len(plan["trials"]) == 36
    counts = Counter((t["station_id"], t["model"], t["task_id"]) for t in plan["trials"])
    assert set(counts.values()) == {2}
    blocks = {}
    for trial in plan["trials"]:
        blocks.setdefault(trial["block"], []).append(trial)
    assert all(len({t["station_id"] for t in block}) == 3 for block in blocks.values())
    assert all(len({t["model"] for t in block}) == 3 for block in blocks.values())
