# Application boundary

This repository owns the benchmark application, provider adapters, job/event
protocol, experiment definitions, evidence, and application deployment.
Station provisioning, leases, calibration, native workers, safety guards, and
new public hardware capabilities belong to Earthship-Corporation/ArmFarm-Station.

Keep the model tool allowlist explicit. Never add shell, filesystem, arbitrary
HTTP, Python execution, arbitrary native-owner calls, or automatically discovered tools.
Do not automatically enable, reset, clear pauses, or prepare hardware. The approved
expanded API tools may perform explicit operator actions only with matching one-use
approvals in trusted trial configuration; the model cannot assert operator consent.
The user-authorized p2 first-test deployment may explicitly select the operator
backend, using bmbrewington4 and the existing commissioned ArmClient. Keep that
profile separate from protected access; never silently escalate a protected run.
Preserve unknown outcomes and do not replay interrupted physical jobs.

Run `uv sync --locked --group dev`, `uv run pytest -q`, and Ruff checks after
implementation changes. Tests and demos use fake hardware and loopback model
fixtures. Live station operation must be separately requested.

Keep generated validation outputs beneath the repository's artifacts directory.

## Run data retention (operator instruction, December 9, 2026)

Do not accumulate benchmark recordings or traces on stations or in local export
staging. After each run, upload complete evidence to Hugging Face and verify the
hashes and timelapse before deleting source copies, or explicitly discard that
run. Keep small configuration, summary and upload/deletion receipts. Never
publish incomplete evidence to satisfy cleanup.

Close native motor-recording sessions after the run, using the existing guarded
operator API only when the arms are verified folded, parked, unloaded and healthy.
Never unlink an active recording, kill a holding controller, fabricate physical
support, or clear a fault to enable deletion. If closeout is blocked, report it
and retain the live recording until supported recovery is complete. Leave idle
arms disabled; enable and obtain fresh preflight before the next authorized run.

The current P0/P1/P2 operational hooks are under
`C:/dev/ArmFarm/apps/ArmFarm-Bench/artifacts/run-data-retention/`.
The prepared run's recorder watcher invokes `close-native.py`; the current HF
export template invokes `post-upload.py --apply` after verified upload. Carry
both hooks into subsequent launchers/exporters. These are trusted maintenance
operations outside the model tool allowlist. Preserve calibration, credentials,
software, controller ownership history and unrelated system backups.
