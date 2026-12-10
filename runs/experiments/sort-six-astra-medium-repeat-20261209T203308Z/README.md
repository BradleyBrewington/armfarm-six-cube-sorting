# Successful six-cube sorting with coordinated handoffs

**Outcome: task completed.** The three agents exchanged cubes across adjacent tables and produced the global order **0,1,2 | 3,4 | 5** on **p2 | p1 | p0**. All three called `finish`, closed out cleanly and parked their arms. P0 finished earlier; its claim explicitly left the global result pending. The final success label uses later P1/P2 images, shared chat and the final timelapse frame. The success label comes from assistant review of the final camera image, station summaries and shared chat; it is not an automated harness score.

**Evidence is complete:** all three station conversation traces, recorded reasoning summaries, event journals, observed images, final summaries, canonical shared chat, and the trimmed timelapse are included. Sources were copied from the stations and verified against source SHA-256 checksums.

**Prompt:** `Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task`  
**Model:** `openai/gpt-6.2-astra`, `medium` reasoning  
**Allocation:** `sort-six-astra-medium-repeat-20261209T203308Z`  
**Active interval:** 2026-12-09T21:18:48.738455+00:00 to 2026-12-09T21:39:37.365923+00:00

<video controls preload="metadata" src="https://huggingface.co/datasets/Bradley-Brewington/armfarm-bench-runs/resolve/main/media/sort-six-astra-medium-repeat-20261209T203308Z/agents-active-30x.mp4"></video>

[Download timelapse](../../media/sort-six-astra-medium-repeat-20261209T203308Z/agents-active-30x.mp4) - 1239 frames, 41.30 seconds at 30x playback. The source sampled one frame per second. Only frames inside the active interval are retained; see [timing](../../timing/sort-six-astra-medium-repeat-20261209T203308Z/alignment.json).

| Station | Duration | Model calls | Tool calls | Evidence |
|---|---:|---:|---:|---|
| emma-p0 | 703.8 s | 120 | 126 | [Full trace](../../traces/sort-six-astra-medium-repeat-20261209T203308Z/emma-p0.jsonl) |
| emma-p1 | 1208.3 s | 208 | 219 | [Full trace](../../traces/sort-six-astra-medium-repeat-20261209T203308Z/emma-p1.jsonl) |
| emma-p2 | 1248.5 s | 210 | 219 | [Full trace](../../traces/sort-six-astra-medium-repeat-20261209T203308Z/emma-p2.jsonl) |

The initial allocation was p2: 2,4; p1: 0,5; p0: 1,3. Final recorded overhead images show p2: 0,1,2; p1: 3,4; p0: 5. The agents used shared-chat handoffs to exchange cubes across table seams. [Before image](../../assets/sort-six-astra-medium-repeat-20261209T203308Z/whole-before-start.jpg). Final overhead images are included in the station traces and image table.

The original harness summaries remain `physical_success: unscored`. The exported success label is a separate evidence review of the shared task. Per-station labels describe participation in that shared experiment. [Outcome annotation](outcome-annotation.json) identifies the reviewer, evidence and limits.

This repeat preserves the prompt, model, reasoning setting, tool defaults, budgets, harness release and station software from the baseline. Fresh model context and shared chat were used. [Movement assessment](movement-assessment.json) is external analysis and was not provided to the agents; it establishes movement, not sorting success.

No overall wall-time or cumulative-token limit was set. Exact configuration is in [trial.json](trial.json). Credentials and opaque provider reasoning state are omitted. Readable provider reasoning summaries are retained where present. The [canonical shared chat](../../archives/sort-six-astra-medium-repeat-20261209T203308Z/groupchat.jsonl) contains 34 delivered messages.

The timelapse includes every recorded frame inside the active interval. The capture audit reports 0 failed fetches and all receipt gaps over two seconds; 30x playback is nominal, not uniform wall-clock speed. See [capture quality](../../timing/sort-six-astra-medium-repeat-20261209T203308Z/capture-quality.json) for exact gaps and [capture log](../../timing/sort-six-astra-medium-repeat-20261209T203308Z/capture-log.jsonl) for every request. All station traces and agent-observed images are complete.

## Starting cube order audit

The first overhead images, captured before each station's first model request, show **2,4 | 0,5 | 1,3** across **P2 | P1 | P0**, read left to right within each board. This matches the most common order in the 12-run medium-reasoning coordination cohort. Cube positions and rotations were not identical across runs. See the [per-run image and timestamp evidence](initial-state-audit.json) and [cohort audit](../../initial-state-audit.md).
