# ArmFarm Bench

One model conversation controls the two arms assigned to a station, using only
explicit API tools. Inspect AI supplies the OpenAI, Anthropic and Google adapters;
the application supplies the asynchronous job executor, event delivery, limits,
evidence and experiment controls.

**Version 0.3 supports multiple tool calls per model response.** Submission returns immediately;
the agent can keep working while a controller call runs. Physical actions and plans
execute one at a time across the station. A supported native coordinated pair job
reserves both arms and delegates coordinated movement to the station controller.
No station provisioning or controller changes are included.

The explicitly authorized p2 first-test profile can use the existing operator API
through the commissioned ArmClient. It runs as `bmbrewington4` and uses the existing
sudo access to `rbalakit`; it does not create protected leases or emulate them.
This is a separate `operator` access profile, recorded in the experiment condition.
Protected deployments retain their exclusive lease/watchdog prerequisites. The
operator profile relies on the station's existing guarded controller and operator
supervision, and still attempts stops on controlled shutdown. It does not attest an
independent watchdog. Model-facing administration requires explicit one-use operator
approvals in trusted configuration. No shell or arbitrary owner-API tool is exposed.

In the operator profile, the `camera` tool calls the commissioned `metal_camera`
helper against the selected arm's configured camera feed. It returns the same inline
JPEG tool result, labelled `source=operator_camera_helper`, with an application frame
ID, verified byte hash and receipt time. It does not claim a rental recording or an
exposure timestamp. Optional geometry tools use the commissioned `metal_pixel` helper
with retained original bytes, a fixed calibration binding, and original receipt time.
Pixel-to-plane projection, XYZ-to-pixel projection, and crosshair annotation are exposed.
Images expire after 120 seconds and only the latest 16 frames are retained for geometry.
Preflight verifies projection when requested. Wrist frames cannot be used for overhead geometry.
Protected deployments continue to use the rental `camera_frame` API and never fall
back to operator access when admission is refused.

## Run the software-only demonstration

Install Python 3.11–3.13 and uv 0.13.12. From the checkout:

```sh
uv sync --locked --group dev
uv run armfarm-bench demo --out /tmp/armfarm-bench-demo --motion-seconds 9
```

On Windows, supply an absolute Windows output path instead. This command uses a
scripted model and fake controller: no API keys, external inference, SSH or hardware.
It submits right and left jobs before the first nine-second action finishes.
Both physical simulations then execute serially. The transcript records the overlap.

## Connect a provisioned station

Use the protected customer API, with one endpoint for each arm (or a shared
multi-resource endpoint with a fixed `resource_id` on each configured binding).
Do not mount the native owner socket or provide an operator SSH key.
Copy the example station/trial configurations into `/etc/armfarm-bench/station.json`
and `/etc/armfarm-bench/trial.json`. Set the station identity and protected endpoints.
Set `external_watchdog_confirmed` only after the provisioner has established the
independent station lease/watchdog and its stop behavior. The application deadline
cannot protect against host power loss, SIGKILL, a frozen process, or a failed network.

The application does not renew or create leases. Provision credentials valid through
the trial and closeout, with renewal handled externally if necessary. Readiness and
exclusive authority over the assigned arms remain station responsibilities.

Select a model using its Inspect name: `openai/MODEL_ID`, `anthropic/MODEL_ID`, or
`google/MODEL_ID`. Provide the matching `OPENAI_API_KEY`, `ANTHROPIC_API_KEY`, or
`GOOGLE_API_KEY` in the trusted process environment. API keys never enter model
messages or manifests. The example model ID is deliberately a placeholder.

### Explicit reasoning capture

Trials default to `"reasoning_capture": "summary"`. Set `"reasoning_effort"` explicitly
to freeze the condition; the resolved default for summary capture is `"medium"`.
OpenAI uses the Responses API with `reasoning.summary="auto"`; Claude enables
thinking with `display="summarized"`; Gemini requests `include_thoughts=true`.
The pinned Inspect adapters translate the effort setting for each model. The same
effort label does not imply equal compute across providers. Unsupported reasoning
models fail instead of silently discarding the request. No explanation prompt is added.

Each model response produces an entry in the run directory's `reasoning.jsonl`, with
its call number, associated tool-call IDs, readable summary blocks, and reported
reasoning-token count. `readable`, `opaque_only`, and `not_returned` are distinct
statuses; an empty summary is not fabricated or retried. Opaque state and signatures
remain in the full original response and are preserved for provider replay. The
application requests all available reasoning history; provider rules still apply.
Capture occurs after the completed model response; streaming remains disabled.

`"reasoning_capture": "not_requested"` skips the explicit summary request (and
disables OpenAI's automatic capability-probe request). Metadata returned by the
provider is still retained. Use this setting for a deliberate non-reasoning baseline.

### Native p2 installation

The first deployment uses an isolated Python 3.11 runtime under `/opt/armfarm-bench`
because Docker is not installed on p2. The active release is `/opt/armfarm-bench/current`.
The trusted launcher is `/usr/local/bin/armfarm-bench-station`. Put provider keys in
`/etc/armfarm-bench/provider.env` (mode 0600, owner `bmbrewington4`). This file is
parsed as key/value data, never sourced as shell code. Run `armfarm-bench-station
check-keys` to inspect only presence booleans, `armfarm-bench-station doctor` for a
read-only readiness check, or `armfarm-bench-station run` for the configured trial.
Station and trial files are `/etc/armfarm-bench/station.json` and
`/etc/armfarm-bench/trial.json`; outputs go to `/var/lib/armfarm-bench/runs`.

For an already provisioned native installation, `deploy/update-native.py` installs a
reviewed Git source archive into an immutable commit directory, verifies its SHA-256,
syncs the locked dependencies, validates configuration and atomically switches the
active symlink. It takes the station run lock and never launches a trial. Supply
`--archive /absolute/path/source.tar.gz --sha256 ARCHIVE_HASH --revision FULL_COMMIT`;
`--disable-run-budgets` and `--enable-projection` apply the corresponding trial settings.
Provider keys, station bindings, recorded runs and unresolved markers are preserved.

```sh
uv run armfarm-bench doctor --station /etc/armfarm-bench/station.json --trial /etc/armfarm-bench/trial.json
uv run armfarm-bench run --station /etc/armfarm-bench/station.json --trial /etc/armfarm-bench/trial.json --out /var/lib/armfarm-bench
```

`doctor` performs read-only capability and feedback checks. It does not move, enable,
park, reset, grant access, or change station software. A successful doctor check is
not a commissioning certificate. The run refuses missing capabilities, simulation
credentials on a physical configuration, stale/disabled feedback and incompatible
units. Required cameras must also return a complete verified JPEG during preflight;
advertised support alone is insufficient. A camera authorization refusal blocks the
trial before model inference or any control/stop requests. Frame receipt time still
does not establish sensor exposure time or physical scene readiness.

A restricted SSH endpoint is also supported. Configure `transport: "ssh"`, fixed
`ssh_host`, `ssh_user`, absolute `identity_file` and `known_hosts_file` paths. The
station-issued key must enforce the server-side `protected-rental-client` command.
The transport does not send a remote shell command, uses strict host-key verification,
and does not expose SSH to the model. Provision these credentials yourself.

## Tool contract

`armfarm-bench tools` prints the exact JSON schemas. Add `--projection` to include
the three optional geometry tools. The task configuration freezes that choice.
All providers receive the same contract. Unadvertised operations return `unsupported`;
being listed as a tool does not grant station support or operator authority.

| Tool | Behavior |
| --- | --- |
| `guide`, `contract`, `capabilities` | Commissioned semantics, input/output contracts and live support |
| `observe_pair`, `telemetry` | Both observations concurrently, or station diagnostics |
| `submit_go`, `submit_leave_parking_spot` | Preview then guarded absolute movement in one job |
| `submit_nudge_plan`, `submit_nudge` | Preview or preview-and-move in measured link6 axes |
| `submit_rotate_plan`, `submit_rotate` | Commissioned relative rotation preview or preview-and-move |
| `submit_park` | Checked fold into parking; retains torque |
| `submit_plan_pair`, `submit_stage_pair`, `submit_execute_pair` | Native coordinated pair workflow, reserving both arms |
| `submit_gripper_pair`, `stop_pair` | Native coordinated jaw start or coupled stop, when advertised |
| `submit_enable`, `submit_disable`, `submit_reset_broker`, `submit_super_reset` | Operator actions with matching configured confirmation |
| `turn_start`, `turn_end` | Station audio bookkeeping; does not score task success |
| `project_point`, `annotate` | Optional reverse projection or selected-pixel crosshair image |
| `observe(arm)` | Fresh measured feedback and actionable state |
| `camera(camera_id)` | Verified JPEG bytes delivered inline, frame identity and receipt metadata |
| `submit_plan(arm, x_mm, y_mm, z_mm, orientation, spin_deg)` | Background Cartesian planning job; no motion |
| `submit_move(...)` | Background guarded Cartesian movement job |
| `submit_gripper(arm, opening)` | Background gripper job, normalized opening 0–1 |
| `stop(arm)` | Cancels that arm's queued work and independently requests guarded stop |
| `project_pixel(frame_id, x_pixel, y_pixel, height_mm)` | Optional projection of a frame obtained in this trial |
| `wait_events(timeout_s)` | Wait for completion without model polling; maximum 30 seconds |
| `finish(summary)` | Finish only after all outstanding jobs; claim remains unscored |

XYZ is the fingertip midpoint in the calibrated wood frame. Orientations are downward,
tilted (tilt, azimuth and spin), maintain, or an explicit proper rotation matrix.
Maintain requires advertised measured-orientation support and zero spin input.
`submit_move` already plans and checks its route. `submit_plan` is an optional preview;
`submit_go` combines that explicit preview with a checked move. Absolute targets have
no application-imposed nudge-distance cap; the station's workspace/route checks apply.
Unknown arguments, NaN/infinity, booleans masquerading as coordinates, authority
overrides and unregistered tools are rejected. No shell, file tools, browser,
model-generated code execution, auto-discovered MCP tools or native motor SDK exists
in the model-facing toolset. The model can output code as text; nothing executes it.

## Execution and failure semantics

The same multi-call policy applies across providers. The entire response is schema
validated before any effects; malformed calls reject the batch. Independent reads run
concurrently. Action submissions are enqueued in listed order and get stable job IDs.
Native operator state/capability/telemetry queries share a short read lock because
the station's ownership check rejects overlapping queries. Cameras and local helpers
still overlap. This read lock is separate from the long-running motion queue.
Jobs touching an arm depend on its pending predecessors. Failure or cancellation
cancels dependent queued work; unrelated-arm work may continue after a known refusal.
Pair jobs depend on both arm queues and block subsequent jobs for either arm.
Stops bypass the action queue and do not wait for slow camera reads. `finish` must be
the last call and still requires completed jobs and consumed events. A camera in the
same response as a move does not wait for that move. Do not batch a target that depends
on an unseen result; wait for evidence, then choose the target in a later response.
`submitted` means accepted by the application, not started by the controller.

Completion events enter context before the next inference request or in the result
of `wait_events`. A receipt answers the original tool call once; later completions
are separate job events. An in-progress model generation does not see events until
its next request. We preserve provider message/reasoning metadata, use no automatic
context compaction, disable inference retries and fallbacks, and do not replay tool
actions. Native asynchronous inference and mid-generation steering are not enabled.

`limits.wall_time_s` and `limits.max_total_tokens` default to `null` (disabled).
Cumulative token usage is still recorded; it is not a context-window limit. Optional
positive values restore those limits. Per-model-request and API timeouts, model/tool
call counts, actions and image counts remain enforced. Provider prompt caching is
unchanged; Inspect's response cache remains disabled to avoid replaying responses.

Operator actions and `resume_after_pause=true` require a matching entry in trusted
`operator_approvals`, for example `{"arm":"left","operation":"resume",
"expected_stop_generation":11}`. This is an operator attestation, not a model argument.
Approvals are consumed once on enqueue, recorded in evidence, and rechecked against
fresh stop generation before dispatch. A failed or cancelled job does not restore an
approval. Enable requires a supported folded pose; disable requires confirmed physical
support; native checks remain authoritative. The default approval list is empty.
Doctor may admit an explicitly approved initialization/recovery state, but does not
perform recovery. The unresolved-run marker still prevents restarting an ambiguous run.

Stops use independent connections, not the job queue. A deadline, cancellation,
fatal feedback error or unknown outcome closes the trial and attempts guarded stops
on both arms. Closeout checks fresh stationary motor feedback. Stop does not mean
torque removal. Ambiguous outcomes are never silently declared successful.

Every physical run creates a persistent unresolved-run marker before the loop starts.
A clean closeout removes it. A crash or ambiguous closeout keeps it and blocks another
run using that station's data root. Run one instance per station and reuse that data
root; API-side exclusive leases provide the cross-host authority boundary.

After the station operator has reconciled an unresolved run, record their attestation:

```sh
armfarm-bench resolve --station /etc/armfarm-bench/station.json --root /var/lib/armfarm-bench --operator-reconciled --note 'Operator reconciled both arms and the uncertain action; reference external receipt here.'
```

This only records the operator's decision and clears the application marker. It
does not inspect hardware, clear station faults, restart a controller or certify safety.

## Reproducible trials and independent scoring

Allocate balanced randomized blocks across stations, models and tasks:

```sh
armfarm-bench schedule --stations emma-p2 emma-p3 emma-p4 --models openai/MODEL_ID anthropic/MODEL_ID google/MODEL_ID --tasks pick-block --repetitions 5 --seed 42 --out /var/lib/armfarm-bench/allocation.json
armfarm-bench run --station /etc/armfarm-bench/station.json --trial /etc/armfarm-bench/trial.json --allocation /var/lib/armfarm-bench/allocation.json --trial-id ALLOCATED_ID --out /var/lib/armfarm-bench
```

The station, model and task must match the allocation. An allocated attempt is never
automatically retried, including after preflight failure. Each station needs its own
fresh conversation and externally reset physical scene for each trial. The launcher
does not automatically advance through physical trials or reset the arms.

Each run directory contains an immutable configuration/contract snapshot, preflight
report, JSONL events (exact model/tool requests and outputs), verified JPEGs, and a
summary. Logs include request IDs, queue/dispatch/completion/delivery times, usage,
budgets, failures and closeout. Usage costs are recorded when the provider adapter
supplies them; no hardcoded price table or subscription-credit assumptions are used.
Logs may contain sensitive experiment images and provider reasoning metadata; keep
them in the private run directory. They are excluded from Git and container images.

An agent saying "done" never becomes a success score. Review independently captured
evidence, place it in the run bundle, and record the outcome:

```sh
armfarm-bench score --run /var/lib/armfarm-bench/RUN_ID --outcome success --evidence /var/lib/armfarm-bench/RUN_ID/evidence.mp4 --note 'Reviewer observed lift and retention for the predefined duration.'
armfarm-bench report --root /var/lib/armfarm-bench
```

Reports include all attempt statuses, unscored/invalid counts, and success rate only
among scored valid attempts. Simulated trials and differing experiment conditions
are kept separate. Raw usage includes cached/reasoning fields when supplied.

## Deployment and verification

The Docker image uses a pinned Python base and a universal uv dependency lock. Build
one release and deploy its digest to every compatible station. The included Compose
definition defaults to a read-only doctor check, runs unprivileged with a read-only
root, drops capabilities, and mounts only protected access, operator configuration,
and the designated output directory. It never mounts the operator's home or repository.

The first image target is Linux amd64, matching p2/p3. Other CPU architectures require
their own build/CI qualification; protocol compatibility does not prove binary support.
For a new station: provision API access, supply configuration, run doctor, then use
the same application image. No application source edits are required.

The image workflow also retains a tested Linux amd64 image archive for 14 days,
with its SHA-256 checksum, Docker image ID and commit tag. If registry publishing is
unavailable, download that workflow artifact, verify `SHA256SUMS` in its directory,
and load the archive with `docker load -i /absolute/path/armfarm-bench-linux-amd64.tar.gz`.
Confirm the loaded image ID matches `image-id.txt`, and set `BENCH_IMAGE` to that
`sha256:...` image ID on each station. This uses the same built bytes without a registry.

See [provisioning handoff](docs/provisioning-handoff.md) for the infrastructure contract
and [application architecture](docs/architecture.md) for the implementation boundaries.

```sh
uv run ruff check src tests
uv run ruff format --check src tests
uv run pytest -q
uv build
docker build -t armfarm-bench:test .
docker run --rm --network none --read-only --cap-drop ALL --security-opt no-new-privileges --tmpfs /tmp:rw,mode=1777 --tmpfs /data:rw,mode=1777 armfarm-bench:test demo --out /data
```

Provider integration tests run the real Inspect/provider SDKs against loopback HTTP
fixtures and check tool/image serialization. They do not call paid model endpoints.
Physical task scoring and live model competence require separately provisioned trials.
