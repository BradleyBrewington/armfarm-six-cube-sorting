"""Independent adversarial checks for the software first-jaw-write barrier.

These fake SDK writes do not qualify physical start skew, stopping distance,
object acquisition or retention.
"""
import math
import socket
import threading
import tempfile
from pathlib import Path
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch, Mock

from metal_gripper_pair import FirstWriteBarrier, GripperPath
from metal_pair_coordinator import WorkerLease


class GripperBarrierAdversarialTests(unittest.TestCase):
    def waiting_writer(self, gate, writes, errors):
        def run():
            try:
                gate.prepare()
                gate.submit(writes.append, 60.)
            except Exception as exc:
                errors.append(exc)
        thread = threading.Thread(target=run)
        thread.start()
        self.addCleanup(lambda: thread.join(2))
        self.addCleanup(gate.revoke)
        self.assertTrue(gate.ready.wait(1), 'Worker never reached pre-write readiness')
        return thread

    def test_preparation_failure_never_reports_ready_or_submits(self):
        permission = WorkerLease(.5)
        def invalid():
            raise ValueError('collision screen rejected')
        gate = FirstWriteBarrier(permission, invalid, timeout=.1)
        with self.assertRaisesRegex(ValueError, 'collision'):
            gate.prepare()
        self.assertFalse(gate.ready.is_set())
        self.assertIsNone(gate.first_write_at)

    def test_prepared_member_stays_unwritten_when_peer_preparation_fails(self):
        writes, errors = [], []
        gate = FirstWriteBarrier(WorkerLease(.5), lambda: None, timeout=1)
        thread = self.waiting_writer(gate, writes, errors)
        self.assertEqual(writes, [])
        self.assertIsNone(gate.first_write_at)
        # A peer fault causes coordinator abort/revocation, never start permission.
        gate.revoke()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(writes, [])
        self.assertEqual(len(errors), 1)
        self.assertIsNone(gate.first_write_at)

    def test_stop_after_ready_is_rechecked_before_any_sdk_write(self):
        permission = WorkerLease(.5)
        stopped = threading.Event()
        def validate():
            if stopped.is_set():
                raise RuntimeError('new stop generation')
        gate = FirstWriteBarrier(permission, validate, timeout=1)
        writes, errors = [], []
        thread = self.waiting_writer(gate, writes, errors)
        now = time.monotonic()
        permission.accept(0, now+.5, now)
        stopped.set()
        gate.release.set()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(writes, [])
        self.assertRegex(str(errors[0]), 'stop generation')
        self.assertIsNone(gate.first_write_at)

    def test_release_event_without_live_coordinator_lease_cannot_write(self):
        gate = FirstWriteBarrier(WorkerLease(.5), lambda: None, timeout=1)
        writes, errors = [], []
        thread = self.waiting_writer(gate, writes, errors)
        gate.release.set()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(writes, [])
        self.assertEqual(len(errors), 1)

    def test_lease_expiring_between_validation_and_sdk_submit_blocks_write(self):
        clock = [10.]
        permission = WorkerLease(.5)
        permission.accept(0, 10.5, 10.)
        gate = FirstWriteBarrier(permission, lambda: None)
        gate.release.set()
        writes = []
        with patch('metal_gripper_pair.time.monotonic', side_effect=lambda: clock[0]):
            gate.prepare()
            clock[0] = 10.5
            with self.assertRaisesRegex(RuntimeError, 'expired'):
                gate.submit(writes.append, 60.)
        self.assertEqual(writes, [])
        self.assertIsNone(gate.first_write_at)

    def test_later_sdk_write_also_requires_live_permission_and_preserves_first_time(self):
        clock = [10.]
        permission = WorkerLease(.5)
        permission.accept(0, 10.5, 10.)
        gate = FirstWriteBarrier(permission, lambda: None)
        gate.release.set()
        writes = []
        with patch('metal_gripper_pair.time.monotonic', side_effect=lambda: clock[0]):
            gate.prepare()
            gate.submit(writes.append, 60.)
            self.assertEqual(gate.first_write_at, 10.)
            clock[0] = 10.1
            gate.prepare()
            gate.submit(writes.append, 59.)
            self.assertEqual(gate.first_write_at, 10.)
            permission.revoke()
            with self.assertRaisesRegex(RuntimeError, 'expired'):
                gate.submit(writes.append, 58.)
        self.assertEqual(writes, [60., 59.])

    def test_stop_after_both_ready_prevents_release_and_preserves_ack_generations(self):
        from metal_armfarm_bridge import Broker
        from metal_gripper_pair import run_gripper_worker
        from metal_pair_coordinator import coordinate
        import test_synchronized_grippers as fixtures
        writes, outcomes, threads, channels, ready = [], {}, [], {}, set()
        cancelled = threading.Event()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch('metal_armfarm_bridge.source_hashes', return_value={}):
                broker = Broker(root)
            for side in ('left', 'right'):
                channels[side], worker_channel = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
                session = fixtures.PreparedJawProtocol().session(side, root, writes)
                def run(side=side, channel=worker_channel, session=session):
                    try:
                        with channel:
                            outcomes[side] = run_gripper_worker(session, channel,
                                dict(arm=side, stage_id='cancel-ready', preview_sha256='digest'),
                                {'left': 0, 'right': 0}, .5)
                    except Exception as exc:
                        outcomes[side] = exc
                thread = threading.Thread(target=run)
                threads.append(thread)
                thread.start()
            def status(side, message):
                if message['event'] == 'ready':
                    ready.add(side)
                    if len(ready) == 2:
                        broker._stop_members(('left', 'right'))
                        for path in broker.stop_paths.values():
                            path.with_suffix('.ack').write_text('original stop acknowledgment')
                        cancelled.set()
            abort = Mock(side_effect=lambda: broker._stop_members(
                ('left', 'right'), {'left': 0, 'right': 0}))
            try:
                with self.assertRaisesRegex(RuntimeError, 'cancelled'):
                    coordinate(channels, 'cancel-ready', 'digest',
                        {side: GripperPath([0.] * 6) for side in channels},
                        abort, ready_timeout=2, watchdog=.5, run_timeout=2,
                        endpoint_tolerance_rad=.01, on_sample=lambda *_: None,
                        cancelled=cancelled.is_set, on_status=status)
            finally:
                for channel in channels.values():
                    channel.close()
                for thread in threads:
                    thread.join(2)
                    self.assertFalse(thread.is_alive())
            self.assertEqual(ready, {'left', 'right'})
            self.assertEqual(writes, [])
            abort.assert_called_once()
            for side in ('left', 'right'):
                self.assertIsInstance(outcomes[side], Exception)
                self.assertEqual((root / ('stop-generation-' + side + '.json')).read_text(), '1')
                self.assertEqual(broker.stop_paths[side].with_suffix('.ack').read_text(),
                                 'original stop acknowledgment')

    def test_cancel_at_final_admission_preserves_existing_grasp_target(self):
        from metal_armfarm_worker import Session
        with tempfile.TemporaryDirectory() as tmp:
            session = Session.__new__(Session)
            session.side, session.stop_path = 'left', Path(tmp) / 'stop-left'
            session.enabled = True
            session.command_lock, session.feedback_lock = threading.RLock(), threading.Lock()
            session.motor = Mock()
            session.motor.sample.return_value = ([0.] * 6 + [60.], [0.] * 7, [0.] * 7)
            session.gripper = Mock(MAX_STROKE_MM=80., velocity_ratio=1)
            session.current_monitor = SimpleNamespace(fault=None, command=lambda call, *args: call(*args))
            session.lease = SimpleNamespace(command=lambda call, *args: call(*args))
            session.gripper_target_active, session.gripper_stop_stroke = False, None
            permission = WorkerLease(.5)
            now = time.monotonic()
            permission.accept(0, now+.5, now)
            validations = []
            def validate():
                validations.append(True)
                if len(validations) == 3:
                    raise ValueError('stop generation changed at final admission')
            gate = FirstWriteBarrier(permission, validate)
            gate.release.set()
            session.gripper_pair_gate = gate
            with self.assertRaisesRegex(ValueError, 'final admission'):
                session.command_gripper_stroke(55.)
            self.assertFalse(session.gripper_target_active,
                             'A rejected first write must not replace an existing completed grasp hold')
            self.assertIsNone(gate.first_write_at)
            session.gripper.set_opening.assert_not_called()
            # Fault cleanup must preserve the established inward contact target too.
            clock = [0.]
            with patch('metal_armfarm_worker.time.monotonic', side_effect=lambda: clock[0]), patch(
                    'metal_armfarm_worker.time.sleep', side_effect=lambda dt: clock.__setitem__(0, clock[0]+dt)):
                self.assertTrue(session.hold())
            session.gripper.set_opening.assert_not_called()

    def test_stationary_envelope_allows_jaws_but_rejects_arm_drift_or_invalid_stroke(self):
        path = GripperPath([0.] * 6)
        for stroke in (0., 20., 60., 80.):
            path.check([0.] * 6, stroke)
        for stroke in (-.01, 80.01, float('nan'), float('inf'), True):
            with self.subTest(stroke=stroke), self.assertRaises(ValueError):
                path.check([0.] * 6, stroke)
        for q in ([0.] * 5, [float('nan')] + [0.] * 5,
                  [math.radians(.51)] + [0.] * 5):
            with self.subTest(q=q), self.assertRaises(ValueError):
                path.check(q, 60.)


if __name__ == '__main__':
    unittest.main()
