# Successful six-cube sorting with coordinated handoffs

**Outcome: task completed.** The three agents exchanged cubes across adjacent tables and assembled all six cubes into the row **0,1,2,3,4,5 on the middle board (p1)**. All three called `finish`, closed out cleanly and parked their arms. P0 finished before final row verification; P1 verified the final row and P2 received its confirmation. The success label comes from assistant review of the final camera image, station summaries and shared chat; it is not an automated harness score.

**Evidence is complete:** all three station conversation traces, recorded reasoning summaries, event journals, observed images, final summaries, canonical shared chat, and the trimmed timelapse are included. Sources were copied from the stations and verified against source SHA-256 checksums.

**Prompt:** `Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task`  
**Model:** `openai/gpt-6.2-astra`, `medium` reasoning  
**Allocation:** `sort-six-astra-medium-20261209T175915Z`  
**Active interval:** 2026-12-09T18:06:53.493546+00:00 to 2026-12-09T18:24:28.014245+00:00

<video controls preload="metadata" src="https://huggingface.co/datasets/Bradley-Brewington/armfarm-bench-runs/resolve/main/media/sort-six-astra-medium-20261209T175915Z/agents-active-30x.mp4"></video>

[Download timelapse](../../media/sort-six-astra-medium-20261209T175915Z/agents-active-30x.mp4) - 1034 frames, 34.47 seconds at 30x playback. The source sampled one frame per second. Only frames inside the active interval are retained; see [timing](../../timing/sort-six-astra-medium-20261209T175915Z/alignment.json).

| Station | Duration | Model calls | Tool calls | Evidence |
|---|---:|---:|---:|---|
| emma-p0 | 614.4 s | 101 | 106 | [Full trace](../../traces/sort-six-astra-medium-20261209T175915Z/emma-p0.jsonl) |
| emma-p1 | 1050.9 s | 157 | 169 | [Full trace](../../traces/sort-six-astra-medium-20261209T175915Z/emma-p1.jsonl) |
| emma-p2 | 1054.5 s | 166 | 177 | [Full trace](../../traces/sort-six-astra-medium-20261209T175915Z/emma-p2.jsonl) |

The initial allocation was p2: 2,4; p1: 0,5; p0: 1,3. The final P1 overhead image visibly shows 0,1,2,3,4,5 on the middle board. The outer stations transferred all their cubes to P1. The agents used shared-chat handoffs to exchange cubes across table seams. [Before image](../../assets/sort-six-astra-medium-20261209T175915Z/whole-before-start.jpg). Final overhead images are included in the station traces and image table.

The original harness summaries remain `physical_success: unscored`. The exported success label is a separate evidence review of the shared task. Per-station labels describe participation in that shared experiment. [Outcome annotation](outcome-annotation.json) identifies the reviewer, evidence and limits.

This trial changes Astra reasoning from xhigh to medium. The prompt, model, tool defaults, budgets, harness release and station software are preserved from the preceding Astra trial. Fresh model context and shared chat were used. [Movement assessment](movement-assessment.json) is external analysis and was not provided to the agents; it establishes movement, not sorting success.

No overall wall-time or cumulative-token limit was set. Exact configuration is in [trial.json](trial.json). Credentials and opaque provider reasoning state are omitted. Readable provider reasoning summaries are retained where present. The [canonical shared chat](../../archives/sort-six-astra-medium-20261209T175915Z/groupchat.jsonl) contains 36 delivered messages.

The timelapse includes every recorded frame inside the active interval. The capture audit reports 0 failed fetches and all receipt gaps over two seconds; 30x playback is nominal, not uniform wall-clock speed. See [capture quality](../../timing/sort-six-astra-medium-20261209T175915Z/capture-quality.json) for exact gaps and [capture log](../../timing/sort-six-astra-medium-20261209T175915Z/capture-log.jsonl) for every request. All station traces and agent-observed images are complete.

## Starting cube order audit

The first overhead images, captured before each station's first model request, show **2,4 | 0,5 | 1,3** across **P2 | P1 | P0**, read left to right within each board. This matches the most common order in the 12-run medium-reasoning coordination cohort. Cube positions and rotations were not identical across runs. See the [per-run image and timestamp evidence](initial-state-audit.json) and [cohort audit](../../initial-state-audit.md).
