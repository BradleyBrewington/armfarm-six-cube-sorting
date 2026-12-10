#!/usr/bin/python3
"""Trusted native launcher for p2's explicitly authorized operator deployment."""

import json
import os
import pwd
import sys
from pathlib import Path

KEY_NAMES = ("OPENAI_API_KEY", "ANTHROPIC_API_KEY", "GOOGLE_API_KEY")
KEY_FILE = Path("/etc/armfarm-bench/provider.env")
ROOT = Path("/opt/armfarm-bench/current")
DATA = Path("/var/lib/armfarm-bench")


def main():
    account = pwd.getpwnam("bmbrewington4")
    if os.geteuid() not in (0, account.pw_uid):
        raise SystemExit("Run as bmbrewington4 or through sudo")
    credentials = {}
    for line in KEY_FILE.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        name, separator, value = line.partition("=")
        name, value = name.strip(), value.strip()
        if not separator or name not in KEY_NAMES:
            raise SystemExit("provider.env accepts only the three documented API-key entries")
        if len(value) > 1 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        if value:
            credentials[name] = value
    args = sys.argv[1:] or ["doctor"]
    if args == ["check-keys"]:
        print(json.dumps({name: bool(credentials.get(name)) for name in KEY_NAMES}))
        return
    if args[0] in ("doctor", "run"):
        if "--station" not in args:
            args += ["--station", "/etc/armfarm-bench/station.json"]
        if "--trial" not in args:
            args += ["--trial", "/etc/armfarm-bench/trial.json"]
        if args[0] == "run" and "--out" not in args:
            args += ["--out", str(DATA / "runs")]
    environment = {
        "PATH": str(ROOT / ".venv/bin") + ":/usr/bin:/bin",
        "HOME": str(DATA / "runtime-home"),
        "XDG_CACHE_HOME": str(DATA / "runtime-home/.cache"),
        "PYTHONDONTWRITEBYTECODE": "1",
        "PYTHONUNBUFFERED": "1",
        "LANG": "C.UTF-8",
        **credentials,
    }
    if os.geteuid() == 0:
        os.initgroups(account.pw_name, account.pw_gid)
        os.setgid(account.pw_gid)
        os.setuid(account.pw_uid)
    os.chdir(DATA / "runtime-home")
    executable = ROOT / ".venv/bin/armfarm-bench"
    os.execve(executable, [str(executable), *args], environment)


if __name__ == "__main__":
    main()
