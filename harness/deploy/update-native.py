#!/usr/bin/python3
"""Install an immutable application release on an already provisioned native station.

Never starts a trial, reads provider keys, changes station software, or clears markers.
Run as root with a reviewed git archive, its SHA-256, and the full commit revision.
"""

import argparse
import fcntl
import hashlib
import json
import os
import re
import subprocess
import tarfile
from pathlib import Path, PurePosixPath


def atomic_json(path, value):
    stat = path.stat()
    temporary = path.with_name(path.name + ".update-" + str(os.getpid()))
    try:
        with temporary.open("x") as stream:
            json.dump(value, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.chown(temporary, stat.st_uid, stat.st_gid)
        os.chmod(temporary, stat.st_mode & 0o777)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--sha256", required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--disable-run-budgets", action="store_true")
    parser.add_argument("--enable-projection", action="store_true")
    args = parser.parse_args()
    if os.geteuid() != 0 or not re.fullmatch(r"[0-9a-f]{40}", args.revision):
        raise SystemExit("Root and a full git commit revision are required")
    if hashlib.sha256(args.archive.read_bytes()).hexdigest() != args.sha256:
        raise SystemExit("Archive checksum mismatch")
    root = Path("/opt/armfarm-bench")
    config = Path("/etc/armfarm-bench")
    station = json.loads((config / "station.json").read_text())
    station_id = station["station_id"]
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", station_id):
        raise SystemExit("Invalid configured station identity")
    lock = Path("/var/lib/armfarm-bench/runs") / ("." + station_id + ".lock")
    with lock.open("a") as locked:
        fcntl.flock(locked, fcntl.LOCK_EX | fcntl.LOCK_NB)
        release = root / "releases" / args.revision
        if release.exists():
            raise SystemExit("Release already exists; immutable releases are never overwritten")
        with tarfile.open(args.archive) as archive:
            members = archive.getmembers()
            if sum(m.size for m in members) > 100 * 1024 * 1024:
                raise SystemExit("Archive exceeds source-size bound")
            for member in members:
                path = PurePosixPath(member.name)
                if (
                    path.is_absolute()
                    or ".." in path.parts
                    or not (member.isfile() or member.isdir())
                ):
                    raise SystemExit("Archive contains unsafe member")
            release.mkdir()
            archive.extractall(release, members=members, filter="data")
        uv = root / "tools/uv"
        environment = dict(os.environ, UV_PYTHON_INSTALL_DIR=str(root / "python"))
        subprocess.run(
            [str(uv), "sync", "--locked", "--no-dev", "--no-editable", "--python", "3.11"],
            cwd=release,
            env=environment,
            check=True,
        )
        python = release / ".venv/bin/python"
        version = subprocess.check_output(
            [str(python), "-c", "from armfarm_bench import __version__; print(__version__)"],
            text=True,
        ).strip()
        trial_path = config / "trial.json"
        trial = json.loads(trial_path.read_text())
        if args.disable_run_budgets:
            trial.setdefault("limits", {}).update(wall_time_s=None, max_total_tokens=None)
        if args.enable_projection:
            trial["require_projection"] = True
        # Validate the candidate configuration using the installed release, without
        # reading hardware or starting the benchmark loop.
        subprocess.run(
            [
                str(python),
                "-c",
                "import json,sys; from armfarm_bench.config import TrialConfig; TrialConfig.model_validate(json.load(sys.stdin))",
            ],
            input=json.dumps(trial),
            text=True,
            check=True,
        )
        previous = str((root / "current").resolve())
        manifest_path = root / "DEPLOYMENT.json"
        manifest = json.loads(manifest_path.read_text())
        manifest.update(
            revision=args.revision,
            version=version,
            previous_release=previous,
            source_archive_sha256=args.sha256,
        )
        atomic_json(trial_path, trial)
        temporary = root / ("current.update-" + str(os.getpid()))
        temporary.symlink_to(release)
        os.replace(temporary, root / "current")
        atomic_json(manifest_path, manifest)
        print(
            json.dumps(
                {
                    "release": str(release),
                    "version": version,
                    "trial": str(trial_path),
                    "wall_time_s": trial.get("limits", {}).get("wall_time_s"),
                    "max_total_tokens": trial.get("limits", {}).get("max_total_tokens"),
                    "require_projection": trial["require_projection"],
                    "trial_started": False,
                }
            )
        )


if __name__ == "__main__":
    main()
