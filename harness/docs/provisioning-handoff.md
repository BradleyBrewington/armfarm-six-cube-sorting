# Provisioning contract for ArmFarm Bench 0.3

Application repository: Earthship-Corporation/ArmFarm-Bench.
Station infrastructure repository: Earthship-Corporation/ArmFarm-Station.

This contract describes the protected deployment. The user-authorized p2 operator
deployment is a separate profile documented in the repository README. It uses the
existing operator API as bmbrewington4 without changing controller software or
provisioning new leases. Do not substitute it silently for protected access.

## Required from the station operator

1. One authorized protected API binding for each arm. They may be separate Unix
   sockets, two fixed leaf `resource_id` bindings on a multi-resource socket, or
   separately issued forced-command SSH credentials. Native owner sockets and
   ordinary operator SSH credentials are not application interfaces.
2. An exclusive, live lease for both assigned resources, valid for the full trial
   and closeout. Arrange renewal externally when needed. Do not attach another
   controller to either resource during an attempt.
3. Independent station-side lease expiry/watchdog behavior. The app attempts Stop
   on controlled shutdown, but is not the real-time controller or power-loss guard.
4. Enabled arms with fresh measured feedback; cleared prior ownership/unknown-outcome
   conditions; consistent physical scene, calibrated frames and controller release.
   The application never automatically prepares or recovers hardware. Explicit
   operator-profile tools require one-use configured confirmations for admin/resume.
5. Protected protocol v1 operations: capabilities, observe, plan, move, gripper,
   stop and camera_frame. Add project_pixel when the trial requests that helper.
   Targets use the wood frame, millimetres and normalized gripper opening.
6. JPEG camera cache access for the trial's fixed camera IDs. Camera availability
   and receipt time do not establish sensor exposure time or scene readiness.
7. A persistent application output directory, accessible to the application UID,
   shared by successive runs for this station. Preserve unresolved-run markers.
8. A provider key in a private environment file. Keep credentials out of Git,
   task prompts, station configuration JSON and recorded model messages.

## Installation layout inside the container

| Path | Content | Access |
| --- | --- | --- |
| `/config/station.json` | Station identity and protected endpoint bindings | Read-only |
| `/config/trial.json` | Task, model selection and budgets | Read-only |
| `/run/armfarm-access/left/control.sock` | Left protected gateway | Socket connection only |
| `/run/armfarm-access/right/control.sock` | Right protected gateway | Socket connection only |
| `/data` | Run journals, images, summaries, lock and unresolved markers | Writable |
| `/tmp` | Bounded temporary runtime storage | Writable tmpfs |

Host examples use `/etc/armfarm-bench`, `/run/armfarm-bench-access` and
`/var/lib/armfarm-bench`. Bind directories containing sockets, so gateway socket
replacement does not leave the container mounted to an obsolete inode. Provision
the application UID/GID to access its protected sockets and output directory; do not
run it as the native hardware owner to work around permissions.

Set `BENCH_IMAGE` to an image digest, plus `BENCH_UID`, `BENCH_GID` and
`BENCH_PROVIDER_ENV` as needed. Start with the Compose doctor command. Override the
command with `run --station /config/station.json --trial /config/trial.json --out /data`
only when provisioning and the physical reset are complete. Do not enable automatic
container restart; restarting a process does not authorize replaying a physical trial.

## Checks and application boundaries

The app's doctor validates the actual public capabilities, fresh enabled feedback
on both endpoints, and verified image retrieval from each required camera. It does
not create credentials, switch ownership profiles or alter
hardware. Configuration is strict; unknown fields fail validation. A configured
expected controller revision must be attested by the API or doctor fails; do not
guess a revision from the station's hostname.

The shared `station_serial` policy serializes individual-arm jobs. Explicit native
pair jobs reserve both arms, allowing the controller to coordinate motion inside
that job. This does not permit unrelated independent trajectories to overlap.

## Separate infrastructure work for pair motion

Protected pair authority and public plan/stage/execute/stop-pair operations belong
in Station. They must define both-arm admission, collision/coordinator behavior,
lease expiry, interrupted execution and durable receipts. Enabling an existing
native pair path is an operator/controller qualification step, not an app permission.

Bench 0.3 exposes fixed, capability-gated plan/stage/execute/gripper/stop-pair tools.
They reject unadvertised operations before dispatch. Operator endpoints must bind
the same commissioned station broker. Protected deployments still need public pair
authority and advertised operations. Starting unrelated independent
trajectories at arbitrary times is a different controller capability and is not
implied by coordinated pair execution.

An application-level job wrapper is sufficient for this release. A general public
request-status API, if needed for automated crash reconciliation, belongs in Station;
Bench currently records uncertainty and requires an operator to resolve it.
