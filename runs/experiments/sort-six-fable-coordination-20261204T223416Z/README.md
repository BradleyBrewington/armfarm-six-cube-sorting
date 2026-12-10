# ArmFarm benchmark runs

One multi-station experiment, three agent sessions, six controlled arms.

**Prompt:** `Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task`  
**Model:** `anthropic/claude-fable-5-2`, reasoning effort `medium`  
**Experiment:** `sort-six-fable-coordination-20261204T223416Z`  
**Agent-active window:** 2026-12-04T22:35:40.023689+00:00 to 2026-12-04T23:00:06.280759+00:00 (1466.26 seconds)

## Timelapse

<video controls preload="metadata" src="https://huggingface.co/datasets/Bradley-Brewington/armfarm-bench-runs/resolve/main/media/sort-six-fable-coordination-20261204T223416Z/agents-active-30x.mp4"></video>

[Download the trimmed MP4](../../media/sort-six-fable-coordination-20261204T223416Z/agents-active-30x.mp4).
Only the active experiment interval is included: 1455 frames, 1920×1080, 30 fps,
48.50 seconds at approximately 30× speed. The source camera was sampled once
per second. Timing is based on HTTP retrieval, not sensor exposure; exact exposure time is unavailable.
The full recording remains on the camera host and is excluded from this upload. The precise frame-to-UTC mapping
is in [video timing](../../timing/sort-six-fable-coordination-20261204T223416Z/video-frames.jsonl).

## Outcome and limitations

**The six-cube sorting task succeeded, as confirmed by the user.**
The agents coordinated cross-station cube transfers and reported final ascending order
0,1 | 2,3 | 4,5. The exported success labels are based on the user's explicit confirmation
in conversation, not an automated physical scorer. The original harness physical-success
field remains `unscored` in the archived summaries. Per-station success labels describe
participation in this successful shared task; the three sessions are not independent trials.
Agent claims and tool outputs are preserved as recorded.

| Station | Duration | Model calls | Tool calls | Trace |
|---|---:|---:|---:|---|
| emma-p0 | 1430.0 s | 157 | 311 | [Session trace](../../traces/sort-six-fable-coordination-20261204T223416Z/emma-p0.jsonl) |
| emma-p1 | 1466.1 s | 141 | 299 | [Session trace](../../traces/sort-six-fable-coordination-20261204T223416Z/emma-p1.jsonl) |
| emma-p2 | 1215.1 s | 137 | 297 | [Session trace](../../traces/sort-six-fable-coordination-20261204T223416Z/emma-p2.jsonl) |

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

The first overhead images, captured before each station's first model request, show **2,0 | 4,5 | 1,3** across **P2 | P1 | P0**, read left to right within each board. **This differs from the common order 2,4 | 0,5 | 1,3.** Cubes 0 and 4 start on different stations. Cube positions and rotations were not identical across runs. See the [per-run image and timestamp evidence](initial-state-audit.json) and [cohort audit](../../initial-state-audit.md).
