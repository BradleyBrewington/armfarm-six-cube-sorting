"""Prepared gripper start using the existing authenticated pair lease protocol.

Only the first SDK jaw submission is coordinated. Contact response and progress
remain independent; receipts describe software timing, never physical simultaneity.
"""
import contextlib
import math
import select
import threading
import time

from metal_pair_coordinator import WorkerLease, receive_worker_command, transmit


class GripperPath:
    """Stationary arm envelope with independently changing jaws."""
    def __init__(self, joints):
        if len(joints) != 6 or not all(math.isfinite(q) for q in joints):
            raise ValueError("Invalid stationary gripper arm")
        self.points = (tuple(joints), tuple(joints))

    def check(self, joints, stroke):
        if (len(joints) != 6 or not all(math.isfinite(q) for q in joints)
                or type(stroke) not in (int, float) or not math.isfinite(stroke)
                or not 0 <= stroke <= 80
                or any(abs(a-b) > math.radians(.5) for a,b in zip(joints,self.points[0]))):
            raise ValueError("Gripper pair left its stationary screened envelope")


class FirstWriteBarrier:
    """One-shot prepared write gate; every later write still needs its live lease."""
    def __init__(self, permission, validate, timeout=30):
        self.permission, self.validate = permission, validate
        self.ready = threading.Event()
        self.release = threading.Event()
        self.timeout = timeout
        self.ready_at = None
        self.first_write_at = None
        self.first = True

    def prepare(self):
        if self.first:
            self.validate()
            self.ready_at = time.monotonic()
            self.ready.set()
            if not self.release.wait(self.timeout):
                raise RuntimeError("Gripper first-write barrier expired")
        self.permission.check(time.monotonic())
        self.validate()

    def submit(self, write, target):
        def guarded(value):
            if self.first:
                self.first_write_at = time.monotonic()
                self.first = False
            return write(value)
        return self.permission.send(guarded, target)

    def revoke(self):
        self.permission.revoke()
        self.release.set()


def run_gripper_worker(session, channel, identity, generations, opening, *,
                       acknowledged_hold=RuntimeError):
    """Run the jaw routine; the owning worker supplies its acknowledged-hold type.

    A worker launched as a script has different exception classes from an import
    of that same file. Never import its exception here. Standalone callers use
    RuntimeError unless they explicitly supply their own hold classification.
    """
    from metal_armfarm_bridge import stop_generation, completed_gripper
    sequence = 0
    permission = WorkerLease(.5)
    outcome = {}
    thread = None
    ready_at = None
    no_op = False
    initial = None
    gate = None

    def report(event, **values):
        nonlocal sequence
        transmit(channel, dict(identity,event=event,sequence=sequence,**values))
        sequence += 1

    def validate():
        session.check_stop()
        if any(stop_generation(session.stop_path.parent,s) != v for s,v in generations.items()):
            raise RuntimeError("Stop superseded gripper pair")
        q,velocity = session.sample()
        GripperPath(initial[:6]).check(q[:6],q[6])
        if (len(q)!=7 or len(velocity)!=7 or not all(math.isfinite(v) for v in velocity)
                or max(map(abs,velocity[:6])) >= .02):
            raise ValueError("Gripper pair needs fresh stationary arm feedback")
        # Before the first submission the screened jaw start must still match.
        if gate is not None and gate.first and abs(q[6]-initial[6]) > 1:
            raise ValueError("Gripper changed while waiting at first-write barrier")

    def feedback(event):
        validate()
        stamp = time.monotonic()
        q,v = session.sample()
        report(event,q=list(q[:6]),velocity=list(v[:6]),stroke_mm=q[6],monotonic_s=stamp,
               ready_monotonic_s=ready_at,first_write_monotonic_s=gate.first_write_at,no_op=no_op)

    def routine():
        try:
            outcome.update(session._execute(dict(operation='gripper',opening=opening,
                           expected_stop_generation=generations[session.side],_concurrent_gripper=True)))
        except Exception as exc:
            outcome['error'] = str(exc)

    try:
        channel.settimeout(30)
        receive_worker_command(channel,identity,permission,'prepare')
        if not session.enabled or session.paused or session.state not in ('fold','holding'):
            raise ValueError("Gripper pair requires enabled stationary workers")
        initial,velocity = session.sample()
        initial = tuple(initial)
        if (len(initial)!=7 or len(velocity)!=7 or not all(math.isfinite(v) for v in (*initial,*velocity))
                or not 0<=initial[6]<=80 or max(map(abs,velocity))>=.02):
            raise ValueError("Invalid gripper pair starting feedback")
        target = session.gripper.stroke_for_opening(opening)
        gate = FirstWriteBarrier(permission,validate)
        session.gripper_pair_gate = gate
        session.lease.begin_gripper_motion()
        session.guard.refresh_peer()
        validate()
        # A measured endpoint is an explicit no-op, not a fictitious first write.
        no_op = session.gripper.at_opening(initial[6],opening)
        if no_op:
            outcome.update(completed=True,reached=True,opening=initial[6]/80,
                           stroke_mm=initial[6],no_op=True)
            ready_at = time.monotonic()
        else:
            thread = threading.Thread(target=routine)
            thread.start()
            deadline = time.monotonic()+30
            while not gate.ready.wait(.02):
                validate()
                if not thread.is_alive() or time.monotonic()>=deadline:
                    raise RuntimeError(outcome.get('error') or "Routine did not prepare a jaw write")
            ready_at = gate.ready_at
        validate()
        report('ready',ready_monotonic_s=ready_at,no_op=no_op)
        receive_worker_command(channel,identity,permission,'start')
        validate()
        gate.release.set()
        while True:
            if select.select([channel],[],[],.025)[0]:
                command=receive_worker_command(channel,identity,permission,'renew','finish')
                if command=='finish':
                    permission.check(time.monotonic())
                    if (thread is not None and thread.is_alive()) or not completed_gripper(dict(ok=True,result=outcome)):
                        raise ValueError("Gripper routine not complete at closeout")
                    feedback('finished')
                    return dict(outcome,ready_monotonic_s=ready_at,
                                first_write_monotonic_s=gate.first_write_at,no_op=no_op)
            permission.check(time.monotonic())
            if thread is not None and thread.is_alive():
                feedback('feedback')
            elif completed_gripper(dict(ok=True,result=outcome)):
                feedback('settled')
            else:
                raise RuntimeError(outcome.get('error') or "Gripper routine incomplete")
    except Exception as exc:
        permission.revoke()
        if gate is not None:gate.revoke()
        with contextlib.suppress(OSError,RuntimeError):
            report('fault',reason=str(exc),ready_monotonic_s=ready_at,
                   first_write_monotonic_s=gate.first_write_at if gate is not None else None)
        session.paused=True
        held=session.hold_and_acknowledge()
        if held and session.stop_acknowledged():
            raise acknowledged_hold('Gripper pair stopped at measured hold') from exc
        raise RuntimeError('Gripper pair interrupted: '+str(exc)) from exc
    finally:
        permission.revoke()
        if gate is not None:gate.revoke()
        if thread is not None:thread.join()
        session.gripper_pair_gate=None
        session.lease.end_motion()
