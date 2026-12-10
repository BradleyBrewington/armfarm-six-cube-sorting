import os
import socket
import time
import unittest
from unittest.mock import patch
from metal_pair_coordinator import (CheckedPath, WorkerLease, accept_worker, connect_to_broker,
                                    listen_for_worker, receive_worker_command, transmit)


class WorkerChannelTests(unittest.TestCase):
    def test_wrong_broker_or_worker_identity_is_rejected(self):
        with listen_for_worker() as (listener, name):
            with self.assertRaisesRegex(ValueError, "unexpected process"):
                connect_to_broker(name, os.getpid() + 1, timeout=1)
        with listen_for_worker() as (listener, name):
            with connect_to_broker(name, os.getpid(), timeout=1):
                with self.assertRaisesRegex(ValueError, "unexpected process"):
                    accept_worker(listener, os.getpid() + 1, timeout=1)


class PathTests(unittest.TestCase):
    def setUp(self):
        self.path = CheckedPath([[0.]*6,[1.,-1.,0.,0.,0.,0.]], [.05]*6, 70.)

    def test_all_axes_must_share_a_progress_fraction(self):
        self.path.check([.5,-.55,0.,0.,0.,0.], 70.)
        with self.assertRaisesRegex(ValueError,"outside"):
            self.path.check([.8,-.2,0.,0.,0.,0.], 70.)

    def test_stationary_axes_and_gripper_checked(self):
        for q,stroke in (([0.,0.,.08,0.,0.,0.],70.), ([0.]*6,68.), ([float("nan")]*6,70.)):
            with self.assertRaises(ValueError):
                self.path.check(q,stroke)

    def test_degenerate_segment_and_invalid_plan(self):
        same = CheckedPath([[0.]*6,[0.]*6], [0.]*6, 0.)
        same.check([0.]*6,0.)
        with self.assertRaises(ValueError):
            same.check([.00001]*6,0.)
        with self.assertRaises(ValueError):
            CheckedPath([[0.]*6,[1.]*6], [-.01]*6,0.)

class LeaseTests(unittest.TestCase):
    def test_delayed_renewal_cannot_revive_expired_lease(self):
        lease = WorkerLease(.5)
        lease.accept(0, 1.5, 1.)
        lease.accept(1, 1.7, 1.2)
        lease.check(1.6)
        with self.assertRaises(RuntimeError):
            lease.check(1.7)
        with self.assertRaises(RuntimeError):
            lease.accept(2, 2., 1.7)

    def test_closed_stage_never_accepts_renewal_or_write(self):
        lease = WorkerLease(.5)
        lease.accept(0,1.5,1.)
        lease.revoke()
        with self.assertRaises(RuntimeError):
            lease.check(1.2)
        with self.assertRaises(RuntimeError):
            lease.accept(1,1.6,1.2)

    def test_reordered_and_excessive_lease_rejected(self):
        lease = WorkerLease(.5)
        lease.accept(0, 1.5, 1.)
        for seq, expires in ((0,1.6), (2,1.6), (1,1.4), (1,9.), (1,float("nan"))):
            with self.assertRaises(RuntimeError):
                lease.accept(seq,expires,1.2)

    def test_foreign_or_malformed_worker_renewal_never_extends_permission(self):
        identity = dict(arm="left", stage_id="one", preview_sha256="stage-digest")
        for change in ({"arm": "right"}, {"stage_id": "two"}, {"preview_sha256": "old"},
                       {"extra": 1}, {"expires_monotonic_s": None}, {"command": "start"}):
            with self.subTest(change=change):
                lease = WorkerLease(.5)
                sender, receiver = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                with sender, receiver:
                    lease.accept(0, time.monotonic() + .4, time.monotonic())
                    packet = dict(identity, command="renew", lease_sequence=1,
                                  expires_monotonic_s=time.monotonic() + .45)
                    packet.update(change)
                    transmit(sender, packet)
                    with patch.object(lease, "accept", wraps=lease.accept) as accept:
                        with self.assertRaises(ValueError):
                            receive_worker_command(receiver, identity, lease, "renew", "finish")
                        accept.assert_not_called()
                    with self.assertRaisesRegex(RuntimeError, "expired"):
                        lease.send(lambda _: self.fail("unexpected setpoint"), [0.] * 6)
