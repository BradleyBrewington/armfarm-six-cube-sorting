# Metal station interfaces

This workspace uses the Metal station broker. Select your physical side through
the station settings; do not use SO101/Feetech tools or fixed-route benchmarks.

| File | Purpose |
|---|---|
| `tools/arm_client.py` | General-purpose observations, guarded previews/actions, relative translation/rotation, gripper commands and parking. Start with `guide`; request a particular `contract` when needed. |
| `tools/arm_contract.py` | Offline action/query definitions and input/output schemas; a library, not a hardware command. |
| `tools/metal_camera.py` | Capture the configured overhead or assigned wrist camera to an evidence file. |
| `tools/metal_pixel.py` | Read-only overhead pixel/height-plane projection or point annotation. It does not detect objects or select a grasp. |
| `tools/finish_task.py` | Record the current cycle outcome/evidence/strategy records and pause task bookkeeping. It does not park, stop, disable or recover hardware. |
| `tools/strategy_protocol.py` | Strategy-record identity and validation library; no motion or independent success verification. |
| `tools/metal_operator.py` | Operator-only session power/recovery interface requiring operator confirmations. Do not use it autonomously to clear a blocker. |

Pose targets use millimetres in the wood frame and refer to the configured
finger-tip midpoint. Image pixels, moving-tool axes and world axes are different
coordinate systems. Use the live guide/contracts rather than inventing offsets.
Relative rotations are available through `rotate-plan` and `rotate`.

A preview is a query and commands no motion. An accepted preview is not a grasp
or task success. An action receipt reports that operation's outcome; its sampled
measurements are not a later live observation. Motor contact/current alone is
not acquisition evidence. Check fresh images and feedback as the task requires.

`parked` is a state, separate from enabled motor torque. Parking and leaving the
parking spot are actions. Finish task reporting only after the required physical
closeout, or preserve the exact unresolved blocker without claiming recovery.
Keep fault, freshness, uncertainty and execution fields when using compact
summaries. Use only the installed general-purpose interfaces; new tools require
operator approval.

### Cooperative arm pair

Use `python3 tools/arm_client.py observe-pair` to read both arms. For an individual observation, preview, or action, select the member with `--arm left` or `--arm right`. Check `python3 tools/arm_client.py --arm left capabilities --summary` for the operations offered by the current broker.

1. Run `plan-pair --targets-json JSON` with one wood-frame pose for each of the `left` and `right` keys. Both sessions must be disabled and parked, or both enabled with fresh stationary parked/holding feedback. Holding starts retain their actual state and do not receive parked-pose contact exemptions. Inspect the clearance across independent path progress and the fixture-scene checks for each arm.
2. With both parked sessions enabled by the operator, run `stage-pair --preview-sha256 DIGEST`. Both workers must acknowledge the same stage ID.
3. When capabilities lists `execute_pair` and the physical test has operator clearance, run `execute-pair --stage-id ID --request-id TOKEN`. Use the same stage and token when retrieving a receipt after an interrupted connection. The isolated simulator accepts this command for its recorded task.
4. Use `observe-pair` after completion to verify the final state of each arm. For a simultaneous reach, inspect the overlapping motion evidence as well as the endpoints.

Use `stop-pair` to request a hold from both active controllers. Inspect the hold acknowledgment for each member.

### Concurrent grippers and loaded-pair qualification

When capabilities advertises `synchronized_gripper_start=true`, use
`gripper-pair --openings-json '{"left":0,"right":0}' --request-id UNIQUE_ID`.
The broker reserves both workers, prepares their checked jaw routines, then
releases the first SDK submissions after both are ready. Later progress and
contact responses remain independent. This is coordinated software start, not
synchronized path progress or proof of simultaneous physical motion.

Both members require healthy, enabled, idle feedback. The command cannot resume
a pause. Individual gripper commands remain available; per-arm commands and arm
motion cannot overlap this paired action. Endpoint no-ops participate in readiness
and explicitly report no first write. Keep both member receipts, boot identity,
ready/release/first-SDK timestamps and recorder evidence. Failed preparation or an
incomplete routine couples stop; a newer operator stop keeps its acknowledgements.
A transport failure can leave member outcomes unknown. Never blindly retry.
Reusing an ID with changed openings or stop generations is rejected, not a receipt
lookup. The receipt does not establish acquisition, retention, force, or measured
physical overlap; evaluate those from fresh images and recorded motion.

For a loaded `plan-pair`, pass `--payloads-json` with both `left` and `right`
registered boxes. Each box contains `kind: "registered_box"`,
`registration_id`, `center_link6_m` (three coordinates), `dimensions_m`
(three enclosing dimensions), and `uncertainty_m`. The registration ID must
reference actual grasp evidence; naming an ID does not validate the geometry.
Bounds must enclose the whole held cube in link6 axes, including its rotation
and grasp offset. Do not substitute a guessed fingertip-centered cube.
Payload-free previews do not check held objects and must not authorize loaded motion.

Loaded paired paths preserve the current gripper target; measured-stroke tolerance
is included in screened geometry. Check grasp retention independently using fresh
images and feedback. Payload bounds participate in inter-arm, own-arm and fixture
checks. There is no payload/table-contact exemption: establish a clear hover with
individual guarded proof lifts before this limited paired loaded test, and return
only to a clear hover. Direct simultaneous departure from, or placement onto, the
table is not qualified by this interface.

Qualify in stages under operator supervision: empty concurrent partial close/open,
verified cube acquisition, short paired loaded lift/return, an intermediate lift,
then the requested height if the full outward and return paths pass. A requested
400 mm lift means displacement from acquisition, not absolute TCP Z=400 mm.
Use measured motion/opening-change timestamps to verify overlap, not dispatch times.
