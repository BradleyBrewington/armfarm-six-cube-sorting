---
language:
- en
tags:
- robotics
- agent-traces
- traces
- tool-use
- armfarm
pretty_name: ArmFarm benchmark runs
configs:
- config_name: episodes
  default: true
  data_files:
  - split: test
    path: data/episodes.jsonl
- config_name: experiments
  data_files:
  - split: test
    path: data/experiments.jsonl
- config_name: events
  data_files:
  - split: test
    path: data/events.jsonl
- config_name: chat
  data_files:
  - split: test
    path: data/chat.jsonl
- config_name: videos
  data_files:
  - split: test
    path: media/**
- config_name: initial_states
  data_files:
  - split: test
    path: data/initial_states.jsonl
---

# ArmFarm benchmark runs

**12 experiments and 36 station sessions**: six Fable 5.2 and six Astra experiments at **medium** reasoning. Each experiment contains three agents controlling six arms across P0, P1 and P2.

**Exact prompt for all 12 experiments:**

> Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task

**Starting layout differs in two runs.** Ten experiments start **2,4 | 0,5 | 1,3** across **P2 | P1 | P0**. The first Fable run starts **2,0 | 4,5 | 1,3**; the Astra run starting December 9 at 20:03:49 UTC starts **2,4 | 5,0 | 1,3**. All 36 first-overhead images were visually reviewed and precede the first model request at their station. See the [starting-state audit with image evidence](initial-state-audit.md). Cube order agreement does not establish identical coordinates, rotations, software or other conditions.

## Experiments

| Start (UTC) | Model | Reasoning | Active window | Recorded outcome | Model calls | Tool calls | Evidence |
|---|---|---|---:|---|---:|---:|---|
| 2026-12-04 22:35:40 | anthropic/claude-fable-5-2 | medium | 1466.26 s | Successful (user confirmed) | 435 | 907 | [Details](experiments/sort-six-fable-coordination-20261204T223416Z/README.md) / [MP4](media/sort-six-fable-coordination-20261204T223416Z/agents-active-30x.mp4) |
| 2026-12-04 23:42:42 | anthropic/claude-fable-5-2 | medium | 501.93 s | Not completed | 161 | 314 | [Details](experiments/sort-six-fable-coordination-repeat-20261204T234101Z/README.md) / [MP4](media/sort-six-fable-coordination-repeat-20261204T234101Z/agents-active-30x.mp4) |
| 2026-12-07 19:45:14 | anthropic/claude-fable-5-2 | medium | 109.96 s | Not completed | 76 | 176 | [Details](experiments/sort-six-fable-coordination-repeat-20261207T194347Z/README.md) / [MP4](media/sort-six-fable-coordination-repeat-20261207T194347Z/agents-active-30x.mp4) |
| 2026-12-07 21:28:26 | anthropic/claude-fable-5-2 | medium | 1417.25 s | Successful (images reviewed) | 539 | 1036 | [Details](experiments/sort-six-fable-coordination-repeat-20261207T212737Z/README.md) / [MP4](media/sort-six-fable-coordination-repeat-20261207T212737Z/agents-active-30x.mp4) |
| 2026-12-07 22:14:57 | anthropic/claude-fable-5-2 | medium | 583.59 s | Not completed | 160 | 320 | [Details](experiments/sort-six-fable-coordination-20261207T221231Z/README.md) / [MP4](media/sort-six-fable-coordination-20261207T221231Z/agents-active-30x.mp4) |
| 2026-12-07 23:05:13 | anthropic/claude-fable-5-2 | medium | 125.11 s | Not completed | 73 | 155 | [Details](experiments/sort-six-fable-coordination-20261207T230300Z/README.md) / [MP4](media/sort-six-fable-coordination-20261207T230300Z/agents-active-30x.mp4) |
| 2026-12-09 18:06:53 | openai/gpt-6.2-astra | medium | 1054.52 s | Successful (images reviewed) | 424 | 452 | [Details](experiments/sort-six-astra-medium-20261209T175915Z/README.md) / [MP4](media/sort-six-astra-medium-20261209T175915Z/agents-active-30x.mp4) |
| 2026-12-09 20:03:49 | openai/gpt-6.2-astra | medium | 1438.43 s | Successful (images reviewed) | 645 | 678 | [Details](experiments/sort-six-astra-medium-repeat-20261209T195611Z/README.md) / [MP4](media/sort-six-astra-medium-repeat-20261209T195611Z/agents-active-30x.mp4) |
| 2026-12-09 21:18:48 | openai/gpt-6.2-astra | medium | 1248.63 s | Successful (images reviewed) | 538 | 564 | [Details](experiments/sort-six-astra-medium-repeat-20261209T203308Z/README.md) / [MP4](media/sort-six-astra-medium-repeat-20261209T203308Z/agents-active-30x.mp4) |
| 2026-12-09 21:56:09 | openai/gpt-6.2-astra | medium | 1180.84 s | Successful (images reviewed) | 595 | 627 | [Details](experiments/sort-six-astra-medium-repeat-20261209T214937Z/README.md) / [MP4](media/sort-six-astra-medium-repeat-20261209T214937Z/agents-active-30x.mp4) |
| 2026-12-09 22:33:03 | openai/gpt-6.2-astra | medium | 1147.82 s | Successful (images reviewed) | 554 | 578 | [Details](experiments/sort-six-astra-medium-repeat-20261209T221828Z/README.md) / [MP4](media/sort-six-astra-medium-repeat-20261209T221828Z/agents-active-30x.mp4) |
| 2026-12-09 23:07:43 | openai/gpt-6.2-astra | medium | 1309.58 s | Successful (images reviewed) | 635 | 662 | [Details](experiments/sort-six-astra-medium-repeat-20261209T225421Z/README.md) / [MP4](media/sort-six-astra-medium-repeat-20261209T225421Z/agents-active-30x.mp4) |

Station sessions belong to shared experiments and are not independent trials. Existing outcome annotations are preserved: six Astra experiments and two Fable experiments are labeled successful. Original harness summaries remain `physical_success: unscored`; the per-experiment evidence explains each exported label. These counts alone do not isolate model capability from controller or environment effects.

The current dataset excludes the two Fable runs without the coordination instruction and the Astra xhigh run. The selection was based on model, reasoning setting and exact prompt, not outcome. Retained raw traces, images, video, chat and source archives are unchanged. [Selection and verification metadata](cohort.json).

## Harness overview

The [ArmFarm-Bench application](https://github.com/Earthship-Corporation/ArmFarm-Bench) runs one
agent conversation per station. That agent can control the station's left and right arms and
communicate with other station agents through shared group chat.

1. **Model interface:** Inspect AI provider adapters send the configured prompt, conversation and
   explicit tool schemas to the selected model. Model, reasoning settings and limits are recorded
   separately for each session.
2. **Tool boundary:** agents receive only the fixed station API and group-chat tools. They do not
   receive shell, arbitrary Python, filesystem browsing or arbitrary HTTP tools. Capabilities,
   documentation, observations, cameras, geometry, previews, actions and supported operator tools
   are exposed through that allowlist; exact schemas are archived in each session manifest.
3. **Asynchronous actions:** a submitted action returns a job ID immediately. The controller can
   continue working while the model makes another inference request. Completion events enter the
   conversation at a later model-request boundary or through `wait_events`; they do not interrupt
   an in-progress model generation. Multiple tool calls per response are supported.
4. **Motion ordering:** dependent actions are queued. Individual arm commands share the station's
   motion slot; coordinated paired operations are available only when the native controller
   advertises them. Separate stations have independent controllers. None of these facts alone
   proves simultaneous physical motion.
5. **Control and recovery:** the commissioned station controller retains its planning, collision,
   state and ownership checks. The harness does not automatically retry uncertain motion or
   clear faults. Operator recovery requires trusted authorization. Shutdown requests stop holds
   and records their receipts and fresh observations.
6. **Evidence:** the harness logs model requests/responses, tool calls/results, asynchronous jobs,
   images, readable provider reasoning and usage/timing metadata. The station controller's
   reported endpoint is distinct from visually verified task success.

The manifests preserve the actual system prompts and tool schemas. In these experiments the overall
time, cumulative-token and interaction-count limits were unset; model-call timeout was 90 seconds
and maximum output was 4096 tokens. Camera calibration/projection and robot control remain station
infrastructure, while this application supplies the agent loop and experiment logging.

## Browsing the evidence

- `data/experiments.jsonl`: one row per shared experiment.
- `data/episodes.jsonl`: one row per station session, with usage, outcomes and trace paths.
- `data/events.jsonl`, `data/chat.jsonl`, `data/images.jsonl`: events, canonical shared chat and observed images.
- `data/initial_states.jsonl`: reviewed starting order, source images, timestamps and hashes.
- `traces/`: readable agent conversations. `archives/`: sanitized original evidence, manifests and reasoning captures.
- `assets/`: observed camera images. `media/`: agent-active timelapses and metadata.
- `timing/`: frame-to-UTC mappings and crop provenance. Frame timestamps reflect HTTP request/receipt, not sensor exposure; playback timing is recorded per experiment.
- `experiments/`: descriptions, outcomes, source hashes, export audits and starting-state annotations.

Provider signatures, opaque state and credentials are excluded. Readable provider reasoning is retained where returned. Station sources and temporary local export data are deleted after verified upload under the current retention policy. `SHA256SUMS` covers every published file except itself.

## Access and license

Public experimental records published at the owner's explicit request. No redistribution or training license has been granted; license metadata remains omitted pending the owner's selection.
