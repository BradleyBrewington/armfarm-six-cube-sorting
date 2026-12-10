# Compact operator control client

`arm-control` wraps the installed native `arm_client.py` and prints compact JSON.
Routine observations omit source hashes, process metadata, raw CAN packets and
duplicate measurements. Feedback freshness, motor faults, stop/resume state,
execution outcomes and intermediate route excursions remain visible. Missing or
stale motor feedback produces `enabled_motors: null`, not an enabled verdict.

This is an optional owner/operator display client. It uses existing native-owner
authorization and forwards native arguments once. It does not change the broker
wire protocol, motor commands, controller guards, or rental authority. It does not
retry actions, enable motors, or restart services. A native compound command such
as `go` still performs its existing observe/preview/action sequence.

## Install and call

From a reviewed Station checkout on Linux:

```sh
sudo sh station/control_view/install.sh
arm-control --help
sudo -u rbalakit -H arm-control --operator --arm left observe
sudo -u rbalakit -H arm-control --operator --arm left --positions observe
sudo -u rbalakit -H arm-control --operator --arm left --full observe
sudo -u rbalakit -H arm-control --operator --arm left nudge-plan --up-mm 10
sudo -u rbalakit -H arm-control --operator --arm left --help
```

The installer only copies the launcher to `/usr/local/bin/arm-control` and its two
modules to `/opt/armfarm-control-view`; it does not alter a station release or
service. `DESTDIR` stages those files under another root for packaging. Installation
is opt-in; this PR does not change the station updater or install on live stations.

Run hardware commands as the configured native owner (`rbalakit` in these examples).
Bare `--help`, `-h`, no arguments, and `--view-help` work without station file access.
Native help, `guide` and `contract` retain their full output. `--positions` includes
joint angles and echoed motion targets; `--full` returns native streams and exit
status without projection. Unrecognized operations and non-JSON replies pass through.

The native client is resolved from `~/armfarm/updates/installed.json`. On
`emma-p2`/`emma-p3`, default settings are
`~/armfarm/stations/HOST-SIDE/settings.json`; explicit `--settings` and
`ARMFARM_SETTINGS` take precedence. There is no automatic privilege escalation.

## Receipts and failure behavior

Before dispatch, the wrapper creates a private JSONL journal under
`~/.cache/armfarm-control-view`. It records the exact child argv, full native
stdout/stderr and exit status before projecting the response. Journal files are
mode `0600`; they are operational evidence and must not be committed. No native
command starts if the initial journal cannot be created. Failure to save the
result reports an unknown outcome without retrying the child command.

Compact errors retain the reported failure/uncertainty and journal path and return
a nonzero status, including a native zero-exit compound failure. Success does not
establish a verified grasp or other task outcome. Route summaries report waypoint
count and maximum intermediate joint excursion; they are not executable paths.

## Software checks

```sh
python -m unittest discover -s station/control_view -p 'test_*.py'
```

Tests use synthetic responses and isolated child processes. They require no SDK,
station files, SSH, camera, or hardware. No private recordings or calibration are
included. To remove the optional installation, remove `/usr/local/bin/arm-control`
and `/opt/armfarm-control-view`; native tools and stored journals remain separate.
