# ArmFarm Six-Cube Multi-Agent Sorting

Private archive of the specialized benchmark harness, station API wrapper, and full experimental run data for the 6-cube, 3-station, 6-arm multi-agent sorting benchmark comparing **Claude Fable 5.2** (`anthropic/claude-fable-5-2`) and **GPT-6.2 Astra** (`openai/gpt-6.2-astra`) at medium reasoning.

- **Published Hugging Face dataset:** [`Bradley-Brewington/armfarm-bench-runs`](https://huggingface.co/datasets/Bradley-Brewington/armfarm-bench-runs)
- **Exact prompt (all 12 experiments, all 3 stations):**
  > *"Sort all six cubes in numbered order. Coordinate with the other agents to accomplish this task"*

## Repository Layout

| Path | Contents |
|---|---|
| [`harness/`](harness/) | Specialized multi-provider benchmark harness (`ArmFarm-Bench`, commit `fb896a1`): Inspect AI provider integration, fixed 36-tool contract, asynchronous job executor, event delivery, group chat client, and evidence logger. |
| [`api-wrapper/`](api-wrapper/) | Station API wrapper and adapter stack (`ArmFarm-Station` `station/metal_adapter` + `station/control_view`, commit `0ae67bc`): `metal_armfarm_bridge.py`, `metal_armfarm_worker.py`, collision/bounds guards, camera/pixel projection helpers, and arm control wrapper. |
| [`runs/`](runs/) | Complete snapshot of all 12 experiments and 36 station sessions from `Bradley-Brewington/armfarm-bench-runs` (`data/`, `traces/`, `archives/`, `experiments/`, `timing/`, `cohort.json`, `initial-state-audit.md`, `SHA256SUMS`, plus `media/` MP4s and `assets/` camera JPEGs via Git LFS). |
| [`viz/`](viz/armfarm-bench-viz.html) | Self-contained local HTML benchmark explorer visualizing success rate, completion times, group-chat behavior, token usage, normalized API cost (Dec 2026 standard rates), and token spend ratio by activity. |

## Summary Results (Medium Reasoning, 6 Runs Each)

| Model | Success Rate | Avg Time to Complete (Min–Max) | Avg Tokens / Success | Avg API Cost / Success (Dec 2026) | Avg Messages / Success | Avg Message Length |
|---|---:|---:|---:|---:|---:|---:|
| **Claude Fable 5.2** | 2 / 6 (33.3%) | 24.03 min (23.62–24.44) | 56.61M | $21.22 | 40.0 | 93.2 words |
| **GPT-6.2 Astra** | 6 / 6 (100.0%) | 20.50 min (17.58–23.97) | 26.07M | $13.61 | 38.3 | 31.4 words |

## Git LFS

Video timelapses (`*.mp4`) and camera frames (`*.jpg`, `*.jpeg`, `*.png`) in `runs/media/` and `runs/assets/` are tracked with Git LFS. To clone with all media:

```sh
git lfs install
git clone https://github.com/BradleyBrewington/armfarm-six-cube-sorting.git
```
