"""Coordinate two prepared trajectory workers over private Unix packet sockets."""
import contextlib
import json
import math
import os
import select
import socket
import struct
import threading
from uuid import uuid4
import time

SIDES = ("left", "right")


def verify_process(channel, expected_pid):
    cred = struct.Struct("3i")
    pid, uid, _ = cred.unpack(channel.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, cred.size))
    if pid != expected_pid or uid != os.geteuid():
        raise ValueError("Pair channel belongs to an unexpected process")


@contextlib.contextmanager
def listen_for_worker():
    """Publish a unique Linux packet socket for one known worker process."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as listener:
        name = "armfarm-pair-" + uuid4().hex
        listener.bind("\0" + name)
        listener.listen(1)
        yield listener, name


def accept_worker(listener, worker_pid, timeout):
    listener.settimeout(timeout)
    channel, _ = listener.accept()
    try:
        verify_process(channel, worker_pid)
        channel.setblocking(True)
        return channel
    except BaseException:
        channel.close()
        raise


def connect_to_broker(name, broker_pid, timeout):
    channel = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        channel.settimeout(timeout)
        channel.connect("\0" + name)
        verify_process(channel, broker_pid)
        channel.setblocking(True)
        return channel
    except BaseException:
        channel.close()
        raise


def transmit(channel, message):
    payload = json.dumps(message, allow_nan=False, separators=(",", ":")).encode()
    if len(payload) > 8192 or channel.send(payload, socket.MSG_DONTWAIT) != len(payload):
        raise RuntimeError("Incomplete pair packet")


def receive(channel):
    try:
        payload = channel.recv(8193)
    except ConnectionResetError as exc:
        raise RuntimeError("Pair worker disconnected") from exc
    if not payload or len(payload) > 8192:
        raise RuntimeError("Pair worker disconnected or sent an oversized packet")
    message = json.loads(payload)
    if not isinstance(message, dict):
        raise ValueError("Malformed pair worker packet")
    return message


class WorkerLease:
    """Monotonic start/renew sequence. An expired worker can never be revived."""
    def __init__(self, watchdog):
        if not math.isfinite(watchdog) or watchdog <= 0:
            raise ValueError("Invalid worker watchdog")
        self.watchdog = watchdog
        self.revoked = False
        self.sequence = -1
        self.expires = 0.
        self.lock = threading.Lock()

    def accept(self, sequence, expires, now):
        with self.lock:
            if (self.revoked or type(sequence) is not int or sequence != self.sequence + 1
                    or not all(math.isfinite(t) for t in (expires,now))
                    or not now < expires <= now + self.watchdog
                    or (self.sequence >= 0 and (now >= self.expires or expires < self.expires))):
                raise RuntimeError("Expired or invalid coordinator lease")
            self.sequence = sequence
            self.expires = expires

    def check(self, now):
        with self.lock:
            if self.revoked or self.sequence < 0 or not math.isfinite(now) or now >= self.expires:
                raise RuntimeError("Coordinator lease expired")

    def send(self, write, target):
        with self.lock:
            if self.revoked or self.sequence < 0 or time.monotonic() >= self.expires:
                raise RuntimeError("Coordinator lease expired before setpoint")
            return write(target)

    def revoke(self):
        with self.lock:
            self.revoked = True


def receive_worker_command(channel, identity, lease, *allowed):
    """Accept only commands for this worker and stage before changing its lease."""
    try:
        packet = receive(channel)
        command = packet.pop("command", None)
        if command not in allowed:
            raise ValueError("Unexpected worker phase")
        if command in ("start", "renew"):
            sequence = packet.pop("lease_sequence", None)
            expires = packet.pop("expires_monotonic_s", None)
            if type(expires) not in (int, float):
                raise ValueError("Invalid coordinator lease deadline")
        if packet != identity:
            raise ValueError("Unexpected worker command identity or fields")
        if command in ("start", "renew"):
            lease.accept(sequence, expires, time.monotonic())
        return command
    except (OSError, RuntimeError, ValueError, OverflowError):
        lease.revoke()
        raise


class CheckedPath:
    """Membership in the union of error-bounded segments of one screened joint path."""

    def __init__(self, points, margin, stroke, stroke_bounds_mm=None):
        if (len(points) < 2 or any(len(q) != 6 or not all(math.isfinite(v) for v in q) for q in points)
                or len(margin) != 6 or not all(math.isfinite(v) and v >= 0 for v in margin)
                or not math.isfinite(stroke) or not 0 <= stroke <= 80):
            raise ValueError("Invalid screened joint path")
        self.points = tuple(tuple(q) for q in points)
        self.margin = tuple(margin)
        self.stroke = stroke
        bounds = (stroke, stroke) if stroke_bounds_mm is None else stroke_bounds_mm
        if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in bounds)
                or not 0 <= bounds[0] <= stroke <= bounds[1] <= 80
                or max(stroke - bounds[0], bounds[1] - stroke) > 1.0):
            raise ValueError("Invalid screened gripper stroke envelope")
        self.stroke_bounds = tuple(bounds)

    def check(self, q, stroke):
        if (len(q) != 6 or not all(math.isfinite(v) for v in q)
                or not math.isfinite(stroke) or not self.stroke_bounds[0] <= stroke <= self.stroke_bounds[1]):
            raise ValueError("Joint feedback or gripper opening leaves the screened plan")
        for a,b in zip(self.points,self.points[1:]):
            lo,hi = 0.,1.
            for value,x,y,margin in zip(q,a,b,self.margin):
                if x == y:
                    if abs(value-x) > margin:
                        break
                else:
                    t0,t1 = (value-x-margin)/(y-x), (value-x+margin)/(y-x)
                    lo,hi = max(lo,min(t0,t1)),min(hi,max(t0,t1))
                    if lo > hi:
                        break
            else:
                return
        raise ValueError("Encoder pose is outside the screened path")


def coordinate(channels, stage, digest, paths, abort, *, ready_timeout, watchdog, run_timeout,
               endpoint_tolerance_rad, on_sample, cancelled=lambda: False, on_status=None):
    """Authorize one start after two ready replies. Every error trips the shared stop."""
    try:
        if set(channels) != set(SIDES) or set(paths) != set(SIDES):
            raise ValueError("A channel and target are required for each arm")
        if not all(math.isfinite(v) and v > 0 for v in (
                ready_timeout, watchdog, run_timeout, endpoint_tolerance_rad)):
            raise ValueError("Invalid pair timing or endpoint limits")
        ready, settled, finished = set(), set(), {}
        closing = False
        started = None
        renewal = 0
        next_renewal = None
        last = {}
        sequence = {side: 0 for side in SIDES}
        deadline = time.monotonic() + ready_timeout
        identity = dict(stage_id=stage, preview_sha256=digest)
        def check_cancelled():
            if cancelled():
                raise RuntimeError("Pair operation cancelled")
        check_cancelled()
        for side, channel in channels.items():
            transmit(channel, dict(command="prepare", arm=side, **identity))
        while len(finished) != len(SIDES):
            check_cancelled()
            now = time.monotonic()
            until = min(deadline, min(last.values()) + watchdog) if started is not None else deadline
            if now >= until:
                raise TimeoutError("Pair preparation, heartbeat or run exceeded its deadline")
            if next_renewal is not None and now >= next_renewal:
                renewal += 1
                for side, channel in channels.items():
                    transmit(channel, dict(command="renew", arm=side, lease_sequence=renewal,
                                           expires_monotonic_s=min(last.values())+watchdog, **identity))
                next_renewal = now + watchdog/3
            listening = [channel for side,channel in channels.items() if side not in finished]
            readable = select.select(listening, [], [], min(.05, until-now))[0]
            for side, channel in channels.items():
                if channel not in readable:
                    continue
                message = receive(channel)
                if (message.get("arm") != side or any(message.get(k) != v for k,v in identity.items())
                        or type(message.get("sequence")) is not int or message["sequence"] != sequence[side]):
                    raise ValueError(f"{side} worker identity or sequence mismatch")
                sequence[side] += 1
                if on_status is not None:
                    on_status(side, message)
                kind = message.get("event")
                if kind == "fault":
                    raise RuntimeError(f"{side} worker: {message.get('reason')}")
                if started is None:
                    if kind != "ready" or side in ready:
                        raise ValueError(f"Unexpected {side} preparation reply")
                    ready.add(side)
                else:
                    if kind not in ("feedback", "settled", "finished") or (kind == "finished" and not closing):
                        raise ValueError(f"Unexpected {side} motion reply")
                    q, v = message["q"], message["velocity"]
                    stamp = message["monotonic_s"]
                    now = time.monotonic()
                    if (not math.isfinite(stamp) or not started <= stamp <= now
                            or stamp <= last[side] or now-stamp >= watchdog
                            or len(q) != 6 or len(v) != 6 or not all(math.isfinite(x) for x in (*q,*v))):
                        raise ValueError(f"Stale or invalid {side} feedback")
                    paths[side].check(q, message["stroke_mm"])
                    on_sample(side, message)
                    last[side] = stamp
                    if kind == "settled" or side in settled:
                        if max(abs(a-b) for a,b in zip(q,paths[side].points[-1])) > endpoint_tolerance_rad or max(map(abs,v)) >= .02:
                            raise ValueError(f"{side} missed or departed its endpoint")
                        settled.add(side)
                    if kind == "finished":
                        finished[side] = stamp
            if started is None and len(ready) == 2:
                check_cancelled()
                started = time.monotonic()
                last = {side: started for side in SIDES}
                deadline = started + run_timeout
                next_renewal = started + watchdog/3
                for side, channel in channels.items():
                    check_cancelled()
                    transmit(channel, dict(command="start", arm=side, lease_sequence=0,
                                           expires_monotonic_s=started+watchdog, **identity))
            if not closing and len(settled) == len(SIDES):
                check_cancelled()
                closing = True
                next_renewal = None
                deadline = min(deadline,time.monotonic()+watchdog)
                for side, channel in channels.items():
                    transmit(channel, dict(command="finish", arm=side, **identity))
        return dict(stage_id=stage, preview_sha256=digest, started_monotonic_s=started,
                    finished_monotonic_s=time.monotonic(), last_feedback_monotonic_s=last, worker_closeout_monotonic_s=finished)
    except BaseException:
        abort()
        raise
