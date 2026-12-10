"""Admission of Metal requests by the calling systemd service on Linux."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path, PurePosixPath
import re
import socket
import stat
import struct
import tempfile
import time

if __package__:
    from .metal_rental import RentalGuard
else:
    from metal_rental import RentalGuard


def caller_group(connection):
    size = struct.calcsize("3i")
    pid, uid, _ = struct.unpack("3i", connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, size))
    if uid != os.getuid() or pid <= 0:
        raise ValueError("Station request has no local service identity")
    groups = Path(f"/proc/{pid}/cgroup").read_text().splitlines()
    unified = [line[3:] for line in groups if line.startswith("0::")]
    if len(unified) != 1:
        raise ValueError("Station request has no unified control group")
    return PurePosixPath(unified[0])


def flock_with_retry(file_or_fd, operation, *, timeout_s=10.0, interval_s=0.05):
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            fcntl.flock(file_or_fd, operation | fcntl.LOCK_NB)
            return
        except BlockingIOError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(interval_s)


class StationOwnership:
    def __init__(self, path):
        self.path = Path(path)
        self.rental = RentalGuard(self.path, self.selection)

    @contextmanager
    def lock(self, exclusive):
        with self.path.with_suffix(".lock").open("a") as lock:
            operation = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
            flock_with_retry(lock, operation)
            yield

    def selection(self):
        value = json.loads(self.path.read_text())
        if (not isinstance(value, dict) or value.get("mode") not in
                ("quiesced", "dual", "single-left", "single-right", "pair")
                or not isinstance(value.get("station"), str)
                or not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,55}", value["station"])
                or type(value.get("generation")) is not int or value["generation"] < 1):
            raise ValueError("Invalid station ownership record")
        return value

    def transition(self, station, mode, expected):
        """Compare-and-switch for a supervisor which independently checks hardware readiness."""
        if mode not in ("quiesced", "dual", "single-left", "single-right", "pair"):
            raise ValueError("Unknown profile mode")
        if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,55}", station):
            raise ValueError("Invalid station identity")
        with self.lock(True):
            old = self.selection() if self.path.exists() else dict(mode="quiesced", generation=0, station=station)
            if old["station"] != station or old["generation"] != expected:
                raise ValueError("Station ownership changed")
            self.rental.transition()
            if old["mode"] != "quiesced" and mode != "quiesced":
                raise ValueError("Quiesce the active profile before assigning ownership")
            record = dict(station=station, mode=mode, generation=expected + 1)
            with tempfile.NamedTemporaryFile("w", dir=self.path.parent, delete=False) as output:
                try:
                    json.dump(record, output)
                    output.flush()
                    os.fsync(output.fileno())
                except BaseException:
                    Path(output.name).unlink(missing_ok=True)
                    raise
            os.replace(output.name, self.path)
            fd = os.open(self.path.parent, os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
            return record

    @contextmanager
    def reset_update_lock(self):
        """Exclude canonical lease claims before taking profile admission."""
        path = self.path.parent.parent / 'updates/lock'
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            info = os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                    or info.st_nlink != 1 or info.st_mode & 0o022):
                raise ValueError('Existing owner-controlled updater lock required')
            flock_with_retry(fd, fcntl.LOCK_EX)
            yield
        finally:
            os.close(fd)

    @contextmanager
    def admit(self, connection, request):
        if 'operator_access' in request:
            # Explicit opt-in only; ordinary service/cgroup rules below are intact.
            if caller_group(connection) == self.rental.group():
                raise ValueError('Protected service cannot assume owner operator access')
            if __package__:
                from .metal_operator_access import admission
            else:
                from metal_operator_access import admission
            with admission(connection, request, self):
                yield
            return
        if '_rental' in request:
            if caller_group(connection) != self.rental.group():
                raise ValueError('Rental context requires the fixed protected service identity')
            with self.lock(False):
                yield self.rental.admission(request['arm'], request['_rental'], request['operation'])
            return
        if request['operation'] in ('stop', 'stop_pair'):
            # Revoking/removing a delegation must never turn the protected
            # service into an unbound owner stop caller.
            try: protected = caller_group(connection) == self.rental.group()
            except (ValueError, OSError, AttributeError): protected = False
            if protected: raise ValueError('Protected stop requires its canonical rental context')
        if request["operation"] in ("stop", "observe", "capabilities"):
            yield
            return
        if request['operation'] == 'super_reset':
            # Reuse the ordinary service identity checks below while locking in
            # the same updater-before-profile order as canonical lease claims.
            with self.reset_update_lock():
                yield from self._admit_profile(connection, request)
            return
        yield from self._admit_profile(connection, request)

    def _admit_profile(self, connection, request):
        with self.lock(False):
            record = self.selection()
            mode, side = record["mode"], request["arm"]
            if request["operation"] in ("plan_pair", "stop_pair"):
                if mode != "pair":
                    raise ValueError("Pair operation requires the active pair profile")
                if request['operation'] == 'plan_pair': self.rental.legacy(side, request['operation'])
                yield
                return
            if request["operation"] in ("stage_pair", "execute_pair", "gripper_pair") and mode != "pair":
                raise ValueError("Paired motion requires the active pair profile")
            if mode == "quiesced" or (mode.startswith("single-") and mode != "single-" + side):
                raise ValueError("Arm is outside the active profile")
            slot = side if mode == "dual" else mode
            identity = record["station"] + "-" + slot
            uid = os.getuid()
            parent = PurePosixPath(f"/user.slice/user-{uid}.slice/user@{uid}.service/app.slice")
            group = caller_group(connection)
            roles = ("monitor",) if request["operation"] in ("enable", "disable", "reset_broker", "super_reset") else ("agent", "monitor")
            if not any(group.is_relative_to(parent / f"armfarm-{role}-{identity}.service") for role in roles):
                raise ValueError("Calling service does not own this arm")
            if request['operation'] not in ('enable', 'disable', 'reset_broker', 'super_reset'):
                self.rental.legacy(side, request['operation'])
            yield

    def completed(self, request, response):
        """Called only inside an authenticated admit() context by the broker."""
        if '_rental' in request:
            if request['operation'] == 'stop':
                self.rental.note_stop(request['arm'], request['_rental'], response)
        elif request['operation'] in ('disable', 'reset_broker', 'super_reset'):
            self.rental.owner_recovered(request['arm'], request, response)
