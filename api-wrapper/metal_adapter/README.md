# Emma Metal broker adapter

These files are the versioned broker entrypoints and motion-profile settings installed at
`/home/rbalakit/armfarm-metal` on Emma-X0. They import the station's commissioned
Metal SDK, current guards, calibration, gripper, and audio modules from that same
directory. The adapter is only updated while both motor sessions are disabled.

Shared-zero deployments use an immutable `metal-runtime` capsule under the selected
release instead of replacing that legacy directory. Its `adapter/` contains these
entrypoints and dependencies. The capsule also contains `shared-joint-profile.json`,
the reviewed SDK artifact, and that station's own frame and gravity-offset files.
Keep camera/world transforms, enrollment, USB configuration and measured joint
offsets local to each station; never copy another station's placement calibration.

The common profile admits the qualified J3/J4 corridor, symmetric J1 fold range,
J2/J5 zero tolerances, and the nominal zero pair. J6 and the gripper do not decide
fold admission. Every actual route still checks normal joint limits and collision
geometry. A normal park targets J1–J6 zero; an explicit zero-park request requires
operator confirmation, and protective current-care parking retains its prior
supported-start behavior. Mechanical zeroing and physical support qualification
are separate from software installation.

The native `unpack` operation follows the existing `fold_departure_waypoints`
corridor to its final departure waypoint. It requires an already enabled,
stationary `fold` session with fresh finite feedback within the same 0.5-degree
origin tolerance used by enable. It accepts no target, speed, route, gripper or
profile overrides and never enables motors. An ordinary holding pose cannot be
used as an alternative unpack start. The stored initialized corridor must match
the existing profile-derived corridor; otherwise unpack is rejected.

Unpack uses the fixed owner profile's `fold_deg_s`, the normal one-motion queue,
peer motion lease, full forward and reverse collision checks, and existing
streaming current and stop guards. Only a measured, settled endpoint with the
normal two-degree completion tolerance reports `unpacked: true`; its measured
pose becomes the confirmed recovery anchor. Completed waypoint history remains
available to the normal guarded park. A stop, current trip, invalid route or
incomplete endpoint retains the existing hold/fault/recovery behavior and never
reports successful unpack. Delegated clients require the exact canonical rental
context, stop generation and request receipt binding just as for move and park.
This operation adds no pair execution permission or new physical qualification;
commissioned geometry, fold support, frames and peer policy still determine
whether a particular station can use it. The candidate has only offline fake
feedback coverage until the operator completes supervised physical acceptance.

Cartesian targets use the configured base transform, calibrated model offsets and
shared local gripper midpoint exactly once. The retired Left-only empirical XYZ
interpolation is not applied. The broker exposes general-purpose operations only;
it has no task-specific pickup/place operation or object detector. The monitor uses
the same fold profile, and a verified enable retires historical recovery warnings.

The station dashboard also imports `metal_settings.py` from `/home/rbalakit`.
Install the same version there and restart that dashboard process when changing
motion profile fields. Its profile editor is operator-key protected; the agent's
gripper command only accepts a target opening.

The `orientation` of an XYZ goal can be:

- `{"mode":"downward","spin_deg":90}` for the existing tool-down pose.
- `{"mode":"tilted","tilt_deg":60,"tilt_azimuth_deg":0,"spin_deg":90}` to tilt
  the gripper approach direction toward wood-frame +X. Tilt 0 points down,
  90 points horizontally, and 180 points up. Azimuth 90 tilts toward +Y.

The link6 +X axis is the approach direction. Spin rotates the jaw orientation
around that axis. The broker's IK, joint bounds, collision guard, and return
route checks decide whether a selected pose can be executed. A successful
preview does not command motion; a move replans from fresh feedback.

Gripper closing sends one profile-speed SDK target through free air and samples inferred
phase current continuously inside the broker. When load reaches 0.5 A, it
holds the measured opening and switches to one-millimeter steps. At two-thirds
of the configured instant current limit, it
stops closing and eases open in bounded steps until current is stably below that soft
threshold. The receipt reports actual opening, current, peak sampled current,
`current_limited`, and `completed`. `current_limited` does not prove an object
was grasped; the agent must check images and subsequent motion. Opening commands
retain their direct position behavior. The independent hard current gate remains
active and can still trip on a fast spike between samples.

When J1–J6 remains above its profile's timed current threshold long enough
to emit an over-rated warning, the shared broker blocks new task moves and
queues a guarded park. The park uses the same one-arm-at-a-time motion queue.
With a gripper opening below 70 mm, a held object may be present; the broker
requests a stop instead and requires operator inspection. A completed park
keeps torque until an operator confirms support and disables the motor session.
This care response does not override a physical E-stop, a broker stop, collision
checks, or the hard current fault.

Peer CAN feedback may briefly contain a mix of disabled and enabled statuses
while the second arm enables. The peer watcher treats only that 0/1 transition
as temporary feedback loss within its existing five-second grace. Any other
unhealthy status still faults immediately.

`emma-status-heartbeat.service` is a separate user service. While either Emma
Fleet arm is active, it speaks one shared status through `emma-say.py` every
five minutes. It uses the personality-audio lock and remains silent when both
agents are paused. It does not command motion or restart either agent.
The shared updates speak fresh, completed agent observations from each arm's
current run, such as a missed grasp or a planned jaw adjustment. A spoken
observation is not repeated; short cube-focused thoughts and dry comments fill
minutes without a new observation. Successful `emma-say.py` speech is appended
verbatim to `~/.local/state/armfarm/emma-speech.jsonl` for operator review.

The station motion profile owns `gripper_slowdown_factor` (0..1, default .8),
`gripper_step_settle_s` (2..15 seconds, default 8),
`gripper_ambient_step_mm` (1..3 mm, default 2), and
`gripper_ambient_velocity_ratio` (1..10, default 5). The velocity setting
speeds the open-air approach; measured current switches contact steps back to
the slowest SDK speed. The step field sets the minimum
free-air travel for a direct SDK target. Shorter moves use one-millimeter steps.
A loaded one-millimeter close that makes no measured progress is retried once.
The broker then probes at most six millimeters beyond the measured stroke,
one millimeter at a time, while the independent current gate stays active.
If inferred current reaches the lower of 2 A or 80% of the soft limit, the
receipt reports `contact_hold: true` and retains the bounded inward target for
the agent's lift check. After all six probes, a stationary current plateau
within 10% below that target is also contact evidence if it lasts at least
0.5 seconds, varies by no more than 10% of target, stays below the soft limit,
and its measured opening varies by at most 1 mm. This path retains the bounded
inward target and reports `hold_target_met: false`, `contact_acceptance:
stable_near_target`, and `requires_lift_verification: true`. It never widens
the six-millimeter probe, raises a current limit, or declares a verified grasp.
Weak, transient, moving, or invalid feedback does not qualify. If
current does not build, the broker relaxes to the measured opening and returns
`completed: false` without latching a motion fault.
After a measured free-air move, the close receipt accepts a final opening up
to 2 mm above target, matching the installed SDK's opening tolerance.
The overall close deadline scales with requested travel, so a long slow close
does not expire at the former fixed 30-second deadline.
Opening accepts up to 2 mm of transient SDK feedback overshoot at the calibrated
endpoints, but rejects larger excursions; receipts report the bounded opening.
The broker waits longer between close steps as current approaches the soft limit;
the agent cannot set these factors per command. Existing saved profiles acquire
the defaults in memory and are not rewritten until the operator saves them.

`test_metal_armfarm_worker.py` and `test_metal_armfarm_bridge.py` run on Emma-X0
with `PYTHONPATH` including this directory before `/home/rbalakit/armfarm-metal`.
Keep the adapter and its runtime dependencies on the same reviewed revision
when making future changes.


## Reset an interrupted broker session from Fleet

Pause the affected arm and confirm it is physically supported. Use **Disable
motors** for a faulted worker that still responds. Use **Reset broker** when
the broker reports an interrupted session whose worker has exited. It rejects
a live process group, a busy controller, an unverifiable session marker, or
missing, enabled, or faulted motor feedback. It polls all seven motors on the
selected bus and archives the marker only after all seven report disabled.
The other arm, the broker service, and the agent's task are left alone. Enable
from the supported fold is a separate action. If the broker service is offline,
or an old worker is still alive after a disconnect, recover locally.

## Parked status and fold actions

Agent-facing `session_state` uses `parked` for the former `fold` state.
`capabilities()` and `observe()` also return `parked` as a JSON boolean.
Operation receipts with a `state` carry the same boolean at the top level.
`true` means the session confirmed its folded parking pose; `false` means
there is no current parked confirmation (including moving, holding, inactive,
or fault). This session status is not a fresh geometric pose measurement.
Use fresh motor feedback and the monitor's `folded_check` for physical pose
verification, including when motors are off.

Fold and unfold describe actions. The existing `park` action folds the arm
into its parking pose; guarded `move`/`nudge_move` depart (unfold) as needed.
Enabling at the supported starting pose also confirms `parked`.
Parking retains torque: `parked: true` does not mean disabled, and
`parked: false` does not mean enabled. Enable/disable remain separate actions.
The client normalizes legacy broker state `fold` during staged upgrades.
Historical recordings and cached receipts retain their original vocabulary.

The self-supporting rest has intentional link1/link5 contact. Commanded park
and departure routes retain the narrow fold-release rule: those two links
only, other joints within 0.5 degrees of the fold, and J3 opening at most
10.25 degrees. The route must include a collision-free approach sample.
After a park finishes stationary and within the existing 2 degree endpoint
tolerance, its measured endpoint is checked again with a 2 degree rest
envelope. This accounts for measured settling without marking normal rest
contact as a failed park. It does not enlarge the planned motion envelope,
accept other collision pairs, skip workspace/joint/current checks, or change
the separate gripper-sweep contact-depth limit. Endpoints outside 2 degrees
receive no settling exception. This modeled-contact rule does not establish
physical support; operators must still use the intended supported rest pose.


Agent-facing parking action names are `EnterParkingSpotAction` and
`LeaveParkingSpotAction`. ArmClient translates these to the existing guarded
`park` and `move` wire operations. Leave requires a complete explicit target;
there is no automatic destination or destination-free unfold command. Legacy
wire operation names stay supported for installed controllers and audit logs.

Run `python tools/arm_client.py contract` for all descriptive input/output
schemas, or add `--contract-operation park` (or another wire operation) to read
one operation without contacting the broker. `capabilities()` also includes
`interface_contract`, its version, action/query names, schemas and glossary.
Each field explains whether it is state, a target/measurement, permission,
identity, evidence or a verdict. Schemas describe conditional fields and allow
telemetry extensions; they do not replace the broker's validation or guards.
The launch instructions require this contract before acting.

Examples (documentation only; these action calls cause motion):

```python
client.capabilities()                 # query; does not enable motors
client.observe()['parked']            # boolean session pose status
client.enter_parking_spot()           # EnterParkingSpotAction; fold, retain torque
client.leave_parking_spot(            # LeaveParkingSpotAction; explicit goal
    [x_mm, y_mm, z_mm], orientation={'mode': 'downward', 'spin_deg': spin_deg})
```

`ok` is a broker receipt verdict. `planned` means a preview passed. `executed`
means execution returned a successful receipt. `reached` means the controller
verified its endpoint condition. None of these establish task success or a
successful grasp. `outcome_unknown` requires observation before another request;
`recoverable` never authorizes an automatic retry. Missing/null observations
are unavailable evidence and must not be interpreted as false or zero.

## Paired air-reach rehearsal

Use a saved pair preview containing both candidates and both scene receipts. The X0
development checkout runs this from the ROS environment with its adapter on
`PYTHONPATH`. The rehearsal starts two child processes with in-memory actuators.
It exercises the worker's trajectory stream and records simulated encoder samples.

```bash
python3 -m deployment.rehearse_metal_pair "$preview" normal --speed-deg-s 1.5 --trace "$trace"
python3 -m deployment.metal_pair_stop_sensitivity "$preview" "$trace" --runtime "$runtime"
bash "$runtime/adapter/run-metal-armfarm-worker.sh" left --offline-pair-trace "$trace"
bash "$runtime/adapter/run-metal-armfarm-worker.sh" right --offline-pair-trace "$trace"
```

The trace replay uses the isolated MoveIt domains and updates the peer geometry
at each synchronized sample. The braking grid screens independent progress with
extra joint uncertainty derived from the simulated velocities and assumed stopping
response. Hardware stopping travel requires a separate measured stop receipt.

The model-driven rehearsal uses the hub-selected pair model with an isolated
simulation socket. It supports the Cartesian targets in the saved preview.
The native model client receives observe, plan, stage, execute and stop tools.
The broker saves one receipt per request ID. The verifier compares both final
observations with the receipt, then retries the completed request through the
agent CLI and checks that the simulation ran once.

```bash
python3 -m deployment.run_pair_sim_agent "$pair_settings" "$preview" \
    --runtime "$runtime" --mcp-python "$release/database-venv/bin/python" --out "$receipt"
```

The simulator handles `execute-pair --stage-id ID --request-id ID`. Physical
commissioning still requires a measured stopping envelope and a live executor.
