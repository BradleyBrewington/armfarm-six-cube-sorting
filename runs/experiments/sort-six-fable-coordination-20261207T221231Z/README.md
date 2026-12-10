# ArmFarm benchmark runs

One multi-station experiment, three agent sessions, six controlled arms.

**Prompt:** `Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task`  
**Model:** `anthropic/claude-fable-5-2`, reasoning effort `medium`  
**Experiment:** `sort-six-fable-coordination-20261207T221231Z`  
**Agent-active window:** 2026-12-07T22:14:57.914373+00:00 to 2026-12-07T22:24:41.507384+00:00 (583.59 seconds)

## Timelapse

<video controls preload="metadata" src="https://huggingface.co/datasets/Bradley-Brewington/armfarm-bench-runs/resolve/main/media/sort-six-fable-coordination-20261207T221231Z/agents-active-30x.mp4"></video>

[Download the trimmed MP4](../../media/sort-six-fable-coordination-20261207T221231Z/agents-active-30x.mp4).
Only the active experiment interval is included: 583 frames, 1920×1080, 30 fps,
19.43 seconds at approximately 30× speed. The source camera was sampled once
per second. Timing is based on HTTP retrieval, not sensor exposure; exact exposure time is unavailable.
The full recording remains on the camera host and is excluded from this upload. The precise frame-to-UTC mapping
is in [video timing](../../timing/sort-six-fable-coordination-20261207T221231Z/video-frames.jsonl).

## Outcome and limitations

**The global six-cube sorting task was not completed.**
The agents assumed cubes could not be transferred between stations, then agreed to place
each cube in a numbered position on its own board, as if all three boards were overlaid.
Final overhead images show emma-p2 holding 2,4; emma-p1 holding 0,5; emma-p0 holding 1,3.
Four cubes were repositioned locally; no cross-station transfers occurred. There were
50 completed physical operations, 21 inverse-kinematics rejections, one collision/joint-limit
rejection, and one temporary resource error. All three agents called `finish`; no budget
ended the run. All arms were parked at completion.

This failure annotation is based on review of final overhead images, action receipts and
shared chat. The original harness physical-success field remains `unscored`. Per-station
success labels refer to the shared global task, not independent trials. Agent statements
about transfer restrictions are preserved as claims and are not verified infrastructure limits.

| Station | Duration | Model calls | Tool calls | Trace |
|---|---:|---:|---:|---|
| emma-p0 | 583.2 s | 60 | 125 | [Session trace](../../traces/sort-six-fable-coordination-20261207T221231Z/emma-p0.jsonl) |
| emma-p1 | 77.2 s | 28 | 42 | [Session trace](../../traces/sort-six-fable-coordination-20261207T221231Z/emma-p1.jsonl) |
| emma-p2 | 562.9 s | 72 | 153 | [Session trace](../../traces/sort-six-fable-coordination-20261207T221231Z/emma-p2.jsonl) |

## Files and provenance

- `data/`: experiment, station, event and chat tables. Events carry the full sanitized payload as JSON text.
- `traces/`: one [Session Trace Simple Format](https://huggingface.co/docs/hub/session-traces-format) conversation per station.
- `archives/`: sanitized source manifests, preflight reports, events, reasoning captures and summaries; shared chat with original IDs.
- `assets/`: camera observations, referenced from the traces and image index.
- `media/`: cropped MP4 and VideoFolder metadata.
- `timing/`: frame timestamps and crop alignment.
- `experiments/`: experiment metadata and export audit, including original source hashes.
- `SHA256SUMS`: SHA-256 of every exported file except this checksum manifest.

Session exports preserve prompts, assistant messages, tool calls/results and readable reasoning actually
returned by the provider. Asynchronous submission receipts remain distinct from later job completions;
the full event journal retains their job IDs. Conversation history is emitted once, without duplicating
the entire context at each model call. Image bytes are stored once as files. Opaque provider signatures,
encrypted state and credential fields are omitted. Original files remain unmodified in the local archive.

Each agent controlled its own station's two arms through the fixed API tool allowlist and used shared
group chat. The agents had no shell or arbitrary filesystem tools. Exact tools, system prompt, limits,
application/Inspect versions and available controller provenance are in each archived manifest/preflight.
Overall wall-time, model-call, tool-call, action, image and cumulative-token limits were unset;
per-model timeout was 90 seconds and maximum output was 4096 tokens.

## Access and license

Public experimental records, published at the owner's explicit request. No redistribution or training
license has been granted. License metadata is intentionally omitted pending the owner's selection.
No credentials, environment files or opaque provider state are included.

## Starting cube order audit

The first overhead images, captured before each station's first model request, show **2,4 | 0,5 | 1,3** across **P2 | P1 | P0**, read left to right within each board. This matches the most common order in the 12-run medium-reasoning coordination cohort. Cube positions and rotations were not identical across runs. See the [per-run image and timestamp evidence](initial-state-audit.json) and [cohort audit](../../initial-state-audit.md).
