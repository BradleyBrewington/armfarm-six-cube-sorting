"""Bounded owner-only diagnostic memory; no device, filesystem or network access."""
from collections import deque
import json
import threading
import time


class MotionTrace:
    MAX_ROWS = 1024

    def __init__(self, context, *, limit=MAX_ROWS):
        if type(limit) is not int or not 1 <= limit <= self.MAX_ROWS:
            raise ValueError('Invalid trace bound')
        self.rows = deque(maxlen=limit)
        self.context = context
        self.dropped = 0
        self.errors = 0
        self.first_failure = None
        self.lock = threading.Lock()

    def add(self, phase, **data):
        # Best-effort evidence must never change admission, SDK or Stop outcomes.
        try:
            row = dict(monotonic=time.monotonic(), phase=phase, **data)
            with self.lock:
                if len(self.rows) == self.rows.maxlen:
                    self.dropped += 1
                self.rows.append(row)
                if phase == 'prewrite_capture_failed':
                    self.errors += 1
                if phase == 'guard_failure' and self.first_failure is None:
                    self.first_failure = row
        except Exception:
            self.errors += 1

    def document(self, result):
        with self.lock:
            return dict(protocol=1, owner_only=True, context=self.context,
                        scope='move execution and initial existing hold handling through response; excludes later watch retries',
                        rows=list(self.rows), dropped_rows=self.dropped,
                        capture_errors=self.errors, complete=not (self.dropped or self.errors),
                        first_guard_failure=self.first_failure, result=result)

    def persist(self, recording, result):
        # Caller invokes only after the normal execute/hold path, never in target().
        try:
            return recording.diagnostic_event('armfarm_motion_trace ' + json.dumps(
                self.document(result), separators=(',', ':'), allow_nan=False)) is True
        except Exception:
            return False
