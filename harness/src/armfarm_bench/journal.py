from __future__ import annotations

import json
import os
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from filelock import FileLock


class Journal:
    def __init__(self, root: Path, station_id: str):
        root.mkdir(parents=True, exist_ok=True)
        self.lock = FileLock(str(root / f".{station_id}.lock"))
        self.lock.acquire(timeout=0)
        self.quarantine = root / f".{station_id}.unresolved.json"
        if self.quarantine.exists():
            self.lock.release()
            raise RuntimeError(
                f"Prior physical trial requires operator reconciliation: {self.quarantine}"
            )
        self.run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-") + uuid4().hex[:12]
        self.path = root / self.run_id
        self.path.mkdir(mode=0o700)
        self.started = time.monotonic()
        self.sequence = 0
        self.stream = (self.path / "events.jsonl").open("x", encoding="utf-8")
        try:
            os.chmod(self.path / "events.jsonl", 0o600)
        except OSError:
            pass

    def write(self, kind: str, **data):
        self.sequence += 1
        event = {
            "seq": self.sequence,
            "kind": kind,
            "elapsed_s": time.monotonic() - self.started,
            "utc": datetime.now(timezone.utc).isoformat(),
            **data,
        }
        self.stream.write(json.dumps(event, allow_nan=False, separators=(",", ":")) + "\n")
        self.stream.flush()
        os.fsync(self.stream.fileno())
        return event

    def save(self, name: str, value):
        # Only fixed application-owned names are passed here.
        path = self.path / name
        with path.open("w", encoding="utf-8") as stream:
            json.dump(value, stream, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())

    def reasoning(self, record):
        event = self.write("reasoning_capture", **record)
        path = self.path / "reasoning.jsonl"
        with path.open("a", encoding="utf-8") as stream:
            json.dump(event, stream, allow_nan=False, separators=(",", ":"))
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())

    def mark_physical_open(self):
        with self.quarantine.open("x", encoding="utf-8") as stream:
            json.dump(
                {"run_id": self.run_id, "reason": "Physical trial has not closed out"}, stream
            )
            stream.flush()
            os.fsync(stream.fileno())

    def clear_physical_open(self):
        self.quarantine.unlink(missing_ok=True)

    def close(self):
        self.stream.close()
        self.lock.release()
