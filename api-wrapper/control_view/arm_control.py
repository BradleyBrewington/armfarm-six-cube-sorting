#!/usr/bin/env python3
"""Compact display client for the installed native API; full replies are logged.

Usage: arm-control [--full] [--positions] NATIVE_ARGUMENTS

Examples on an Emma station (run as its native service owner):
  sudo -u rbalakit -H arm-control --operator --arm left observe
  sudo -u rbalakit -H arm-control --operator --arm left nudge-plan --up-mm 10
  sudo -u rbalakit -H arm-control --full --operator --arm left observe
  sudo -u rbalakit -H arm-control --operator --arm left --help
  sudo -u rbalakit -H arm-control --operator --arm left guide

All native CLI arguments are passed through. --positions includes measured joint
angles / echoed motion targets. --full returns the native stdout/stderr verbatim.
Bare --help/-h and --view-help show this help without reading station files.
Native operations: observe, capabilities, plan, move, go, nudge-plan, nudge,
rotate-plan, rotate, gripper, park, stop, contract and guide. Native --help lists
additional commands; capabilities reports their current availability.
Full replies are journaled in ~/.cache/armfarm-control-view before projection.
This client does not elevate privileges, retry commands or enable motors.
"""

import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

from control_view import compact_response

OPERATIONS = {
    "observe", "observe-pair", "capabilities", "plan", "move", "go", "nudge-plan", "nudge",
    "rotate-plan", "rotate", "gripper", "gripper-pair", "park", "stop", "plan-pair", "stage-pair",
    "execute-pair", "stop-pair", "EnterParkingSpotAction", "LeaveParkingSpotAction", "contract", "guide",
}


class JournalAfterExecutionError(RuntimeError):
    pass


def _option(args, name):
    for index, arg in enumerate(args):
        if arg.startswith(name + "="):
            return arg.split("=", 1)[1]
        if arg == name and index + 1 < len(args):
            return args[index + 1]
    return None


def _operation(args):
    counts = {name: 1 for name in ('--settings', '--arm', '--contract-operation', '--stage-id',
              '--preview-sha256', '--payloads-json', '--openings-json', '--targets-json', '--spin-deg',
              '--tilt-deg', '--tilt-azimuth-deg', '--opening', '--forward-mm', '--right-mm', '--up-mm',
              '--spin-delta-deg', '--axis', '--degrees', '--request-id')}
    counts['--xyz'] = 3
    index = 0
    while index < len(args):
        arg = args[index]
        if arg in OPERATIONS:
            return arg
        index += 1 + counts.get(arg, 0)
    return None


def prepare(args):
    full, positions = "--full" in args, "--positions" in args
    native = [arg for arg in args if arg not in ("--full", "--positions")]
    operation = _operation(native)
    receipt = json.loads((Path.home() / 'armfarm/updates/installed.json').read_text())
    release = Path(receipt['path'])
    client = release / 'station/workspace/tools/arm_client.py'
    if not client.is_file():
        raise ValueError('Installed native client is unavailable')
    side = _option(native, '--arm') or 'left'
    if side not in ('left', 'right'):
        raise ValueError('Select --arm left or --arm right')
    settings = _option(native, '--settings') or os.environ.get('ARMFARM_SETTINGS')
    if not settings and operation not in ('contract', 'guide') and not any(x in native for x in ('-h', '--help')):
        host = os.uname().nodename
        if host not in ('emma-p2', 'emma-p3'):
            raise ValueError('Supply explicit station settings on this host')
        settings = str(Path.home() / 'armfarm/stations' / f'{host}-{side}' / 'settings.json')
        native = ['--settings', settings, *native]
    if settings:
        config = json.loads(Path(settings).read_text())
        side = config.get('arm', {}).get('side', side)
    return [sys.executable, '-B', str(client), *native], operation, side, full, positions


def run(argv, operation, arm, *, full=False, positions=False, log_dir=None):
    """Run exactly once and journal native output before applying any projection."""
    directory = Path(log_dir or Path.home() / '.cache/armfarm-control-view')
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    identity = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ') + '-' + uuid.uuid4().hex[:8]
    path = directory / (identity + '.jsonl')
    with path.open('x', encoding='utf-8', newline='\n') as journal:
        os.chmod(path, 0o600)
        journal.write(json.dumps(dict(event='start', argv=argv, operation=operation, arm=arm)) + '\n')
        journal.flush()
        # No timeout/retry: the native client controls its own connection lifetime.
        completed = subprocess.run(argv, capture_output=True)
        stdout, stderr = completed.stdout.decode('utf-8'), completed.stderr.decode('utf-8')
        try:
            journal.write(json.dumps(dict(event='result', returncode=completed.returncode,
                                         stdout=stdout, stderr=stderr), ensure_ascii=False) + '\n')
            journal.flush()
        except OSError as exc:
            raise JournalAfterExecutionError(f'Native command returned, but its receipt could not be saved: {exc}') from exc
    if full or operation in ('contract', 'guide'):
        return stdout, stderr, completed.returncode
    stream = stdout if stdout.strip() else stderr
    try:
        parsed = json.loads(stream)
    except (ValueError, TypeError):
        # Keep unknown/native usage errors intact; never manufacture a success.
        return stdout, stderr, completed.returncode
    compact = compact_response(parsed, operation, arm, positions=positions)
    rendered = json.dumps(compact, ensure_ascii=False, separators=(',', ':'), allow_nan=False) + '\n'
    failed = (completed.returncode != 0 or isinstance(compact, dict) and (
        compact.get('ok') is False or compact.get('executed') is False
        or compact.get('outcome_unknown') is True or bool(compact.get('error'))))
    if failed:
        # A concrete receipt location is actionable when execution fails or is uncertain.
        if isinstance(compact, dict):
            compact['log'] = str(path.resolve())
            rendered = json.dumps(compact, ensure_ascii=False, separators=(',', ':'), allow_nan=False) + '\n'
        return '', rendered, completed.returncode or 1
    return rendered, stderr if stream is stdout else '', completed.returncode


def main():
    if '--view-help' in sys.argv[1:] or sys.argv[1:] in ([], ['--help'], ['-h']):
        print(__doc__)
        return 0
    try:
        argv, operation, arm, full, positions = prepare(sys.argv[1:])
        stdout, stderr, code = run(argv, operation, arm, full=full, positions=positions)
        sys.stdout.write(stdout)
        sys.stderr.write(stderr)
        return code
    except JournalAfterExecutionError as exc:
        print(json.dumps({'ok': False, 'outcome_unknown': True,
                          'error': {'code': 'receipt_unavailable', 'message': str(exc)}}), file=sys.stderr)
        return 1
    except (OSError, ValueError, KeyError) as exc:
        print(json.dumps({'ok': False, 'error': {'code': 'control_view_error', 'message': str(exc)}}), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
