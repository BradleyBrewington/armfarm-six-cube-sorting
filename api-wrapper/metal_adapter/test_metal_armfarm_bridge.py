import json
import io
import contextlib
import math
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_bridge import (Broker, actuator_limits, latest_snapshot,
                                  recent_rated_current_warning, validate_request)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        # Controller assets live in the commissioned runtime, outside this checkout.
        sources = patch('metal_armfarm_bridge.source_hashes', return_value={'test-runtime': 'fixed'})
        sources.start()
        self.addCleanup(sources.stop)
        # A temporary broker root must never inherit or change the station's
        # real startup fault latch, including between parameterized subtests.
        initialize = Broker.__init__
        def isolated_startup(broker, root, **kwargs):
            initialize(broker, root, **kwargs)
            broker.startup_directory = Path(root) / 'motor-startup'
        startup = patch.object(Broker, '__init__', isolated_startup)
        startup.start()
        self.addCleanup(startup.stop)

    def test_native_worker_readiness_over_private_packet_channel(self):
        from metal_pair_coordinator import accept_worker, listen_for_worker, receive, transmit
        # The subprocess uses the ordinary broker pipe and Session.execute,
        # replacing only the local state, scene and feedback with software.
        program = """
import json, sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from metal_armfarm_worker import Session
worker = SimpleNamespace(enabled=True, paused=False, state='fold', side=sys.argv[2],
                         stop_path=Path(sys.argv[1]), check_stop=Mock(), lease=Mock(),
                         guard=Mock(check_route=Mock(return_value=2)),
                         sample=lambda: ([0.] * 6 + [79.], [0.] * 7))
from metal_pair_coordinator import receive, transmit
def run(channel, identity, own, peer, permission, speed, start_state="parked", payload=None, member=None):
    transmit(channel, identity)
    if speed == 1.:
        assert receive(channel) == {"finish_test": True}
    return dict(own=own.points[-1], peer=peer.points[-1], speed=speed)
worker.run_pair_stage = run
for line in sys.stdin:
    try:
        result = Session.execute(worker, json.loads(line))
        response = dict(ok=True, state='fold', result=result)
    except ValueError as exc:
        response = dict(ok=False, state='fold', error=str(exc))
    print(json.dumps(response), flush=True)
"""
        with tempfile.TemporaryDirectory() as root:
            broker = Broker(root)
            with subprocess.Popen([sys.executable, "-c", program, str(broker.stop_paths["left"]), "left"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  start_new_session=True) as proc:
                try:
                    broker.workers["left"] = proc
                    prepare = dict(arm="left", operation="_prepare_pair_member",
                        stage_id="test", preview_sha256="a"*64, expected_stop_generation=0,
                        member=dict(start_rad=[0.]*6, joint_margin_rad=[.01]*6, fixed_stroke_mm=79., start_state="parked"),
                        peer_member=dict(start_rad=[0.]*6, joint_margin_rad=[.01]*6, fixed_stroke_mm=79.),
                        peer_route=[[.02]*6], peer_stop_generation=0, route=[[.01]*6])
                    response = broker._send(prepare)
                    self.assertTrue(response["result"]["ready"])
                    self.assertEqual(response["result"]["worker_pid"], proc.pid)
                    with listen_for_worker() as (listener, name):
                        execute = dict(operation="_run_pair_member", arm="left", pair_channel=name,
                                       broker_pid=os.getpid(), stage_id="test", preview_sha256="a"*64,
                                       speed_deg_s=1.5)
                        self.assertFalse(broker._send_worker(dict(execute, route=[[.5]*6]))["ok"])
                        self.assertFalse(broker._send_worker(execute)["ok"])
                        self.assertTrue(broker._send(prepare)["ok"])
                        started = broker._send_worker(execute)
                        self.assertEqual(started["result"], dict(own=[.01]*6, peer=[.02]*6, speed=1.5))
                        with accept_worker(listener, proc.pid, timeout=2) as channel:
                            self.assertEqual(receive(channel)["stage_id"], "test")
                        self.assertFalse(broker._send_worker(execute)["ok"])
                        self.assertTrue(broker._send(prepare)["ok"])
                        broker.save_receipt(broker.root / "stop-generation-right.json", 1)
                        self.assertFalse(broker._send_worker(execute)["ok"])
                    with subprocess.Popen([sys.executable, "-c", program, str(broker.stop_paths["right"]), "right"],
                                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                          start_new_session=True) as right:
                        try:
                            broker.workers["right"] = right
                            members = {}
                            for side in ("left", "right"):
                                record = broker._send(dict(prepare, arm=side, expected_stop_generation=int(side == "right"),
                                                           peer_stop_generation=int(side == "left")))
                                members[side] = record["result"]
                            plan = dict(stage=dict(members=members, stage_id="test", preview_sha256="a"*64))
                            broker.motion_owner = "pair"
                            with broker.paired_worker_channels(plan, 1.) as channels:
                                for side, channel in channels.items():
                                    self.assertEqual(receive(channel)["arm"], side)
                                    transmit(channel, {"finish_test": True})
                            self.assertFalse(broker.pending_preparations)
                        finally:
                            right.stdin.close()
                finally:
                    proc.stdin.close()

    def test_stop_evidence_is_durable_and_never_replays_a_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            for side, op in (("left", "stop"), ("right", "stop_pair")):
                worker = Mock()
                broker.workers[side] = worker
                def acknowledge():
                    broker.stop_paths[side].with_suffix(".ack").touch()
                with patch("metal_armfarm_bridge.time.sleep", side_effect=lambda _: acknowledge()):
                    first, second = [broker.handle(dict(arm=side, operation=op)) for _ in range(2)]
                for reply in (first, second):
                    result = reply["result"]
                    self.assertEqual(json.loads((broker.receipts / (result["evidence_id"] + ".json")).read_text()), reply)
                    member = result.get("members", {}).get(side, result)
                    self.assertTrue(member["hold_confirmed"])
                self.assertNotEqual(first["result"]["evidence_id"], second["result"]["evidence_id"])
                broker.workers[side] = None
            save = broker.save_receipt
            def full_archive(path, value):
                if path.parent == broker.receipts:
                    raise OSError("disk full")
                save(path, value)
            with patch.object(broker, "save_receipt", side_effect=full_archive):
                reply = broker.handle(dict(arm="left", operation="stop_pair"))
                self.assertTrue(reply["result"]["confirmed"])
                self.assertNotIn("evidence_id", reply["result"])
                self.assertIn("disk full", reply["warnings"][0])

    def test_physical_pair_retains_both_closeouts_and_stops_on_incomplete_result(self):
        with tempfile.TemporaryDirectory() as root:
            broker = Broker(root)
            plan = {'stop_generations': {'left': 0, 'right': 0}}
            result = {'endpoints': {'left': {'joint_rad': [0.] * 6}, 'right': {'joint_rad': [0.] * 6}}}
            with patch.object(broker, 'drive_prepared_pair', return_value=result), patch.object(broker, '_stop_members') as stop:
                receipt = broker.run_physical_pair(plan, lambda: False, 1.5)
                self.assertTrue(receipt['physical_execution'])
                self.assertTrue(receipt['completed'])
                self.assertEqual(receipt['endpoints'], result['endpoints'])
                stop.assert_not_called()
                with self.assertRaises(ValueError):
                    broker.run_physical_pair(plan, lambda: True, 1.5)
                stop.assert_called_once_with(('left', 'right'), plan['stop_generations'])

    def test_uncommissioned_execution_preserves_stage_and_creates_no_journal(self):
        with tempfile.TemporaryDirectory() as root:
            broker = Broker(root)
            plan = dict(stage={"stage_id": "s"}, profile_generation=1,
                        stop_generations={"left": 0, "right": 0})
            broker.pair_plan = plan
            request = dict(arm="left", operation="execute_pair", stage_id="s", request_id="r")
            self.assertEqual(broker.handle(request)["error"]["code"], "ownership_unavailable")
            self.assertEqual(broker.handle_pair_stage(request, 1)["error"]["code"], "pair_execution_unavailable")
            broker.pair_executor = Mock(return_value=dict(completed=True))
            for extra in (dict(route=[]), dict(speed_deg_s=1.), dict(request_id=" ")):
                self.assertEqual(broker.handle_pair_stage(dict(request, **extra), 1)["error"]["code"], "invalid_request")
            self.assertIs(broker.pair_plan, plan)
            self.assertEqual(list(broker.receipts.iterdir()), [])
            self.assertTrue(broker.handle_pair_stage(request, 1)["ok"])
            broker.pair_executor.assert_called_once()

    def test_verified_enable_retires_only_that_arms_historical_warning(self):
        for success in (True, False):
            with self.subTest(success=success), tempfile.TemporaryDirectory() as temporary:
                broker = Broker(temporary)
                broker.save_receipt(broker.interrupted_paths['left'],
                                    {'recovered_on_boot': broker.boot_id, 'session': {}})
                broker.recovery_warnings['left'] = 'Historical enable warning'
                broker.recovery_warnings['right'] = 'Peer warning'
                response = {'ok': success, 'state': 'fold' if success else 'fault'}
                worker = Mock()
                worker.poll.return_value = None
                worker.stdin = io.StringIO()
                worker.stdout = io.StringIO(json.dumps(response)+'\n')
                broker.workers['left'] = worker
                result = broker._send(dict(arm='left', operation='enable', operator_confirmed=True))
                self.assertEqual(result, response)
                self.assertEqual(broker.recovery_warnings['right'], 'Peer warning')
                self.assertEqual(broker.recovery_warnings['left'], None if success else 'Historical enable warning')
                archive = json.loads(broker.interrupted_paths['left'].read_text())
                self.assertEqual('enable_verified_on_boot' in archive, success)
                if success:
                    self.assertIsNone(Broker(temporary).recovery_warnings['left'])

    def test_task_specific_operations_are_not_exposed(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            for side in ('left', 'right'):
                operations = broker.handle(dict(arm=side, operation='capabilities'))['result']['operations']
                self.assertTrue({'observe', 'plan', 'move', 'gripper', 'park'} <= set(operations))
                for operation in ('cube_pickup', 'cube_place'):
                    self.assertNotIn(operation, operations)
                    with self.assertRaisesRegex(ValueError, 'Unknown Metal operation'):
                        validate_request(dict(arm=side, operation=operation))

    def test_historical_boot_warning_clears_only_after_successful_parked_enable(self):
        for operation, response, clears in (
                ('enable', dict(ok=True, state='fold'), True),
                ('enable', dict(ok=False, state='fault'), False),
                ('enable', dict(ok=True, state='holding'), False),
                ('gripper', dict(ok=True, state='holding'), False)):
            with self.subTest(operation=operation, response=response), tempfile.TemporaryDirectory() as temporary:
                broker = Broker(temporary)
                worker = Mock()
                worker.poll.return_value = None
                worker.stdout.readline.return_value = json.dumps(response) + '\n'
                broker.workers['left'] = worker
                broker.recovery_warnings['left'] = 'Previous boot interrupted a motor session.'
                archived = broker.interrupted_paths['left']
                archived.write_text('{"historical_receipt": true}')
                broker._send(dict(arm='left', operation=operation))
                self.assertEqual(broker.recovery_warnings['left'] is None, clears)
                history = json.loads(archived.read_text())
                self.assertIs(history['historical_receipt'], True)
                self.assertEqual('enable_verified_on_boot' in history, clears)
                self.assertFalse(broker.recovery_required['left'])

    def test_current_warning_remains_visible_after_telemetry_stage_changes(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'recording.sqlite3'
            with contextlib.closing(sqlite3.connect(path)) as db:
                db.execute('CREATE TABLE events (unix_s REAL, description TEXT)')
                db.execute('INSERT INTO events VALUES (?, ?)',
                           (time.time(), 'J5 current above timed threshold for ten seconds.'))
                db.commit()
            self.assertTrue(recent_rated_current_warning(dict(
                state='armfarm_holding', recording_path=str(path))))

    def test_rated_joint_warning_queues_guarded_park_and_blocks_new_motion(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.workers['left'] = Mock()
            broker.states['left'] = 'holding'
            limits = actuator_limits('can0')
            motors = [dict(name=limit.name, current_a=0., status=1) for limit in limits]
            motors[4]['current_a'] = limits[4].timed_a + .2
            snapshot = dict(fresh=True, state='armfarm_current_over_rated',
                            motors=motors, gripper={'stroke_mm': 71.})
            with patch('metal_armfarm_bridge.latest_snapshot', return_value=snapshot), \
                    patch('metal_armfarm_bridge.threading.Thread') as thread:
                broker.check_current_care()
            thread.return_value.start.assert_called_once_with()
            self.assertIn('J5', broker.current_care['left'])
            self.assertEqual(broker.handle(dict(arm='left', operation='move',
                                                request_id='blocked-by-current'))['error']['code'],
                             'current_care')
            with patch.object(broker, '_send', return_value=dict(
                    ok=True, state='fold', result={'reached': True})) as send:
                broker._current_care_action('left', snapshot)
            self.assertEqual(send.call_args.args[0]['operation'], 'park')
            self.assertIn('parked', broker.current_care['left'])

    def test_rated_joint_warning_stops_if_gripper_may_hold_a_load(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.workers['left'] = Mock()
            with patch.object(broker, 'handle', return_value=dict(ok=True)) as handle:
                broker._current_care_action('left', {'gripper': {'stroke_mm': 57.}})
            self.assertEqual(handle.call_args.args[0]['operation'], 'stop')
            self.assertIn('operator must inspect', broker.current_care['left'])

    def test_two_arm_commands_queue_without_overlapping_motion(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            left_entered = threading.Event()
            release_left = threading.Event()
            sent = []

            def send(request):
                sent.append(request['arm'])
                if request['arm'] == 'left':
                    left_entered.set()
                    self.assertTrue(release_left.wait(2))
                return dict(ok=True, state='holding')

            with patch.object(broker, '_send', side_effect=send):
                left = threading.Thread(target=lambda: broker.handle(dict(
                    arm='left', operation='move', request_id='left-move')))
                right = threading.Thread(target=lambda: broker.handle(dict(
                    arm='right', operation='move', request_id='right-move')))
                left.start();self.assertTrue(left_entered.wait(2));right.start()
                for _ in range(100):
                    if broker.handle(dict(arm='right', operation='observe'))['result']['queue_position'] == 1:
                        break
                    time.sleep(.01)
                self.assertEqual(sent, ['left'])
                release_left.set();left.join(2);right.join(2)
                self.assertEqual(sent, ['left', 'right'])
                self.assertIsNone(broker.motion_owner)

    def test_both_enabled_sessions_persist_independently(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            processes = []
            for side in ('left', 'right'):
                process = Mock(pid=100 if side == 'left' else 101)
                process.poll.return_value = None
                process.stdout.readline.side_effect = [json.dumps(dict(ok=True, state='fold'))+'\n',
                                                       json.dumps(dict(ok=True, state='disabled'))+'\n']
                processes.append(process)
            with patch('metal_armfarm_bridge.subprocess.Popen', side_effect=processes):
                for side in ('left', 'right'):
                    result = broker.handle(dict(arm=side, operation='enable',
                                                operator_confirmed=True, request_id='enable-'+side))
                    self.assertTrue(result['ok'], result)
                self.assertEqual(broker.states, {'left': 'fold', 'right': 'fold'})
                self.assertTrue(all(broker.workers.values()))
                self.assertTrue(all(path.exists() for path in broker.active_paths.values()))
                result = broker.handle(dict(arm='left', operation='disable',
                                            operator_confirmed=True, request_id='disable-left'))
                self.assertTrue(result['ok'], result)
                self.assertIsNone(broker.workers['left'])
                self.assertIsNotNone(broker.workers['right'])

    def test_queued_operation_has_explicit_wait_timeout(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.motion_owner = 'left'
            with patch('metal_armfarm_bridge.MAX_MOTION_QUEUE_WAIT_S', .01):
                outcome = broker.handle(dict(arm='right', operation='plan',
                                             request_id='timed-out-plan'))
            self.assertEqual(outcome['error']['code'], 'queue_timeout')
            self.assertEqual(len(broker.motion_queue), 0)

    def test_unconfirmed_peer_stop_blocks_next_motion(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.workers['left'] = Mock()
            broker.states['left'] = 'stopping'
            with patch.object(broker, '_send') as send:
                result = broker.handle(dict(arm='right', operation='move',
                                            request_id='blocked-by-left-stop'))
            self.assertEqual(result['error']['code'], 'peer_recovery_required')
            send.assert_not_called()

    @unittest.skipUnless(os.name == 'posix', 'Stop generation uses POSIX admission')
    def test_stop_cancels_queued_arm_without_stopping_peer(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            left_entered = threading.Event();release_left = threading.Event()
            sent = []
            outcomes = {}
            def send(request):
                sent.append(request['arm'])
                if request['arm'] == 'left':
                    left_entered.set();release_left.wait(2)
                return dict(ok=True, state='holding')
            with patch.object(broker, '_send', side_effect=send):
                left = threading.Thread(target=lambda: broker.handle(dict(
                    arm='left', operation='move', request_id='active-left')))
                right = threading.Thread(target=lambda: outcomes.update(right=broker.handle(dict(
                    arm='right', operation='move', request_id='queued-right'))))
                left.start();self.assertTrue(left_entered.wait(2));right.start()
                for _ in range(100):
                    if broker.handle(dict(arm='right', operation='observe'))['result']['queue_position']:
                        break
                    time.sleep(.01)
                stop = broker.handle(dict(arm='right', operation='stop'))
                self.assertTrue(stop['result']['queued_cancelled'])
                release_left.set();left.join(2);right.join(2)
                self.assertEqual(sent, ['left'])
                self.assertEqual(outcomes['right']['error']['code'], 'stale_stop_generation')

    def test_overlapping_turns_announce_independently(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.audio = {side: Mock() for side in ('left', 'right')}
            for side in ('right', 'left'):
                request = dict(arm=side, operation='turn_start', turn_id=side,
                               request_id=f'start-{side}')
                self.assertTrue(broker.handle(request)['ok'])
                self.assertTrue(broker.handle(request)['ok'])
            broker.audio['left'].begin.assert_called_once_with()
            broker.audio['right'].begin.assert_called_once_with()
            broker.handle(dict(arm='left', operation='turn_end', turn_id='left',
                               request_id='end-left', success=True))
            broker.audio['left'].finish.assert_called_once_with(True)
            broker.audio['right'].finish.assert_not_called()
            broker.handle(dict(arm='right', operation='turn_end', turn_id='right',
                               request_id='end-right', success=True))
            broker.audio['right'].finish.assert_called_once_with(True)

    @unittest.skipUnless(os.name == 'posix', 'Cross-process admission uses flock')
    def test_inactive_stop_invalidates_previously_observed_generation(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            response = broker.handle(dict(arm='left', operation='stop'))
            self.assertEqual(response['error']['code'], 'inactive')
            with patch('metal_armfarm_bridge.subprocess.Popen') as launch:
                response = broker.handle(dict(arm='left', operation='enable', operator_confirmed=True,
                                              request_id='queued-enable', expected_stop_generation=0))
                self.assertEqual(response['error']['code'], 'stale_stop_generation')
                launch.assert_not_called()

    def test_restart_with_active_session_requires_recovery(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'active-session-left.json').write_text(json.dumps(dict(arm='left', worker_pid=123)))
            broker = Broker(root)
            capabilities = broker.handle(dict(arm='left', operation='capabilities'))['result']
            self.assertIn('tilted', capabilities['orientations'])
            self.assertTrue(capabilities['recovery_required'])
            self.assertEqual(capabilities['session_state'], 'recovery_required')
            with patch('metal_armfarm_bridge.subprocess.Popen') as launch:
                response = broker.handle(dict(arm='left', operation='enable',
                                              operator_confirmed=True, request_id='restart'))
                self.assertEqual(response['error']['code'], 'recovery_required')
                launch.assert_not_called()

    def test_enable_and_disable_require_operator_confirmation(self):
        for operation in ('enable', 'disable', 'reset_broker'):
            with self.assertRaisesRegex(ValueError, 'Operator confirmation'):
                validate_request(dict(arm='left', operation=operation))
        with self.assertRaisesRegex(ValueError, 'arm must'):
            validate_request(dict(arm='both', operation='observe'))

    @unittest.skipUnless(os.name == 'posix', 'Recovery checks Linux process groups and leases')
    def test_reset_preserves_marker_until_group_is_gone_and_motors_are_disabled(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            marker = root / 'active-session-left.json'
            boot = '3ae20868-a5c0-4bd1-8336-f701cb90a7a8'
            record = dict(arm='left', worker_pid=123, boot_id=boot)
            marker.write_text(json.dumps(record))
            with patch('metal_armfarm_bridge.read_boot_id', return_value=boot):
                broker = Broker(root)
            peer = broker.workers['right'] = Mock()
            req = dict(arm='left', operation='reset_broker', operator_confirmed=True,
                       expected_stop_generation=0)
            with patch('metal_armfarm_bridge.os.killpg') as group, \
                    patch('metal_armfarm_bridge.Path.home', return_value=root), \
                    patch('metal_armfarm_bridge.verify_disabled_motors') as verify, \
                    patch('metal_armfarm_bridge.subprocess.Popen') as launch:
                self.assertEqual(broker.handle(dict(req, request_id='live'))['error']['code'],
                                 'worker_active')
                verify.assert_not_called()
                group.assert_called_once_with(123, 0)
                group.side_effect = ProcessLookupError
                verify.side_effect = ValueError('No fresh disabled feedback')
                self.assertEqual(broker.handle(dict(req, request_id='missing'))['error']['code'],
                                 'disabled_feedback_required')
                self.assertEqual(json.loads(marker.read_text()), record)
                self.assertTrue(broker.recovery_required['left'])
                verify.side_effect = None
                reset = dict(req, request_id='reset')
                result = broker.handle(reset)
                self.assertEqual(result['result'], {'reset': True, 'disabled': True})
                self.assertEqual(broker.handle(reset), result)
                self.assertFalse(marker.exists())
                self.assertEqual(json.loads(broker.interrupted_paths['left'].read_text())['session'], record)
                self.assertFalse(broker.recovery_required['left'])
                self.assertIs(broker.workers['right'], peer)
                self.assertEqual(verify.call_count, 2)
                launch.assert_not_called()

    def test_duplicate_requests_do_not_repeat_motion_and_conflicts_reject(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            request = dict(arm='left', operation='move', request_id='move-1')
            with patch.object(broker, '_send', return_value=dict(ok=True, state='holding')) as send:
                first = broker.handle(request)
                broker.workers['right'] = Mock()
                self.assertEqual(broker.handle(request), first)
                self.assertEqual(send.call_count, 1)
                conflict = broker.handle({**request, 'operation': 'park'})
                self.assertEqual(conflict['error']['code'], 'request_conflict')

    def test_interrupted_pending_request_fails_without_replay(self):
        import hashlib
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            request = dict(arm='left', operation='move', request_id='lost-reply')
            path = broker.receipts / (hashlib.sha256(b'lost-reply').hexdigest() + '.json')
            broker.save_receipt(path, {'fingerprint': hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest()})
            with patch.object(broker, '_send') as send:
                response = broker.handle(request)
                self.assertEqual(response['error']['code'], 'outcome_unknown')
                send.assert_not_called()

    @unittest.skipUnless(os.name == 'posix', 'Cross-process admission uses flock')
    def test_stop_bypasses_the_active_operation_lock(self):
        with tempfile.TemporaryDirectory() as temporary:
            broker = Broker(temporary)
            broker.workers['left'] = Mock()
            broker.locks['left'].acquire()

            def acknowledge():
                while not broker.stop_paths['left'].exists():
                    time.sleep(.005)
                broker.stop_paths['left'].with_suffix('.ack').touch()

            worker = threading.Thread(target=acknowledge)
            worker.start()
            try:
                response = broker.handle(dict(arm='left', operation='stop'))
                self.assertTrue(response['result']['hold_confirmed'])
                self.assertEqual(broker.states['left'], 'holding')
            finally:
                broker.locks['left'].release()
                worker.join(timeout=1)

    def test_pair_plan_reserves_both_members_and_stop_invalidates_pending_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            request = dict(operation='plan_pair', arm='left', targets=dict(left={}, right={}))
            entered, resume = threading.Event(), threading.Event()
            def preview(targets):
                entered.set()
                if not resume.wait(2):
                    raise ValueError('test deadline')
                return dict(planned=True, candidates={}, executed=False)
            with patch.object(broker, '_pair_preview', side_effect=preview):
                results = []
                thread = threading.Thread(target=lambda: results.append(broker.plan_pair(request, 7)))
                thread.start()
                try:
                    self.assertTrue(entered.wait(2))
                    self.assertEqual(broker.motion_owner, 'pair')
                    self.assertEqual(broker.plan_pair(request, 7)['error']['code'], 'busy')
                    broker.handle(dict(operation='stop', arm='right'))
                finally:
                    resume.set()
                    thread.join(2)
                self.assertEqual(results[0]['error']['code'], 'stale_stop_generation')
                self.assertIsNone(broker.pair_plan)
                self.assertIsNone(broker.motion_owner)
                done = broker.plan_pair(request, 7)
                self.assertTrue(done['result']['planned'])
                self.assertNotIn('candidates', done['result'])
                self.assertEqual(broker.pair_plan['profile_generation'], 7)
                self.assertEqual(broker.pair_plan['stop_generations'], dict(left=0, right=1))

    def test_stage_uses_only_cached_routes_and_requires_two_parked_workers(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            sides = ('left','right')
            plan = dict(profile_generation=3, stop_generations=dict(left=0,right=0),
                        preview=dict(preview_sha256='d'*64, inputs={s:{} for s in sides},
                                     candidates={s:dict(route=[[.1]*6]) for s in sides}))
            broker.pair_plan = plan
            request = dict(operation='stage_pair', arm='left', preview_sha256='d'*64, route='ignored')
            self.assertEqual(broker.stage_pair(request,3)['error']['code'], 'session_inactive')
            broker.workers = {s:Mock() for s in sides}
            broker.states = {s:'fold' for s in sides}
            def prepare(msg):
                self.assertEqual(msg['operation'], '_prepare_pair_member')
                self.assertEqual(msg['route'], [[.1]*6])
                return dict(ok=True,result=dict(ready=True,arm=msg['arm'],stage_id=msg['stage_id'],
                                                preview_sha256=msg['preview_sha256']))
            with patch.object(broker, '_send', side_effect=prepare):
                self.assertEqual(broker.stage_pair(request,4)['error']['code'], 'stale_plan')
                self.assertTrue(broker.stage_pair(request,3)['result']['ready'])
                self.assertFalse(plan['stage']['executed'])
            with patch.object(broker, '_send', return_value=dict(ok=False)):
                self.assertEqual(broker.stage_pair(request,3)['error']['code'], 'preparation_failed')
                self.assertNotIn('stage',plan)
                self.assertIsNone(broker.motion_owner)

    def test_pair_retry_after_socket_loss_and_restart_returns_same_receipt(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            broker.pair_plan = dict(stage={"stage_id":"stage-a"},profile_generation=3,
                                    stop_generations=dict(left=0,right=0))
            run = Mock(return_value=dict(completed=True, physical_execution=False))
            request = dict(arm="left",operation="execute_pair",request_id="action-a",stage_id="stage-a")
            first = broker.execute_pair(request,3,run)
            self.assertTrue(first["ok"])
            self.assertIsNone(broker.pair_plan)
            self.assertEqual(first,Broker(tmp).execute_pair(request,3,run))
            self.assertEqual(broker.execute_pair(dict(request,stage_id="another"),3,run)["error"]["code"],
                             "request_conflict")
            self.assertEqual(broker.execute_pair(dict(request,request_id="other-action"),3,run)["error"]["code"],
                             "stale_stage")
            run.assert_called_once()

    def test_pending_pair_journal_and_stop_never_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            broker.pair_plan = dict(stage={"stage_id":"s"},profile_generation=2,
                                    stop_generations=dict(left=0,right=0))
            request = dict(arm="left",operation="execute_pair",request_id="a",stage_id="s")
            def run(plan,cancelled):
                self.assertFalse(cancelled())
                with patch.object(broker, "_send", side_effect=AssertionError("Unexpected dispatch")):
                    duplicate = broker.execute_pair(request,2,lambda *_: self.fail("duplicate dispatch"))
                    self.assertEqual(duplicate["error"]["code"],"outcome_unknown")
                    broker.handle(dict(arm="left",operation="stop"))
                self.assertTrue(cancelled())
                return dict(completed=False,fault="simulated stop")
            result = broker.execute_pair(request,2,run)
            self.assertEqual(result["error"]["code"],"pair_incomplete")
            self.assertEqual(result,broker.execute_pair(request,2,lambda *_: self.fail("fault replay")))
            self.assertIsNone(broker.motion_owner)

    def test_pair_stop_one_worker_never_acknowledges(self):
        with tempfile.TemporaryDirectory() as tmp, patch('metal_armfarm_bridge.STOP_ACK_TIMEOUT_S', .15):
            broker = Broker(tmp)
            broker.workers = {side: Mock() for side in ('left', 'right')}
            def right_worker():
                # Only ack when both sides have been signalled.
                until = time.monotonic() + 1
                while not all(path.exists() for path in broker.stop_paths.values()):
                    if time.monotonic() >= until:
                        return
                    time.sleep(.001)
                broker.stop_paths['right'].with_suffix('.ack').touch()
            thread = threading.Thread(target=right_worker)
            thread.start()
            result = broker.handle(dict(arm='left', operation='stop_pair'))['result']
            thread.join(1)
            self.assertFalse(result['confirmed'])
            self.assertEqual(broker.states, {'left': 'stopping', 'right': 'holding'})
            self.assertTrue(result['members']['right']['hold_confirmed'])
            self.assertFalse(result['members']['left']['hold_confirmed'])
            for member in result['members'].values():
                self.assertEqual(member['stop_generation'], 1)

    def test_pair_stop_with_lost_session_requires_recovery(self):
        with tempfile.TemporaryDirectory() as tmp:
            broker = Broker(tmp)
            broker.recovery_required['right'] = True
            result = broker.handle(dict(arm='left', operation='stop_pair'))['result']
            self.assertFalse(result['confirmed'])
            self.assertTrue(result['members']['left']['no_active_session'])
            self.assertFalse(result['members']['right']['confirmed'])

    def test_cached_telemetry_keeps_gripper_separate_and_exposes_staleness(self):
        with tempfile.TemporaryDirectory() as temporary:
            row = dict(bus='can0', sample_unix_time_second=time.time() - 30,
                       can_fresh_boolean=True, joint_position_radian=[.1] * 6 + [79],
                       joint_velocity_radian_per_second=[0] * 6,
                       motor_current_sdk=[0] * 7, rotor_temperature_celsius=[30] * 7,
                       motor_status=[0] * 7, gripper_stroke_mm=79)
            with contextlib.closing(sqlite3.connect(Path(temporary) / '20261105.sqlite3')) as db:
                with db:
                    db.execute('CREATE TABLE telemetry (monotonic_s REAL, data_json TEXT)')
                    db.execute('INSERT INTO telemetry VALUES (?,?)', (1, json.dumps(row)))
            snapshot = latest_snapshot('left', temporary)
            self.assertEqual(len(snapshot['joints_deg']), 6)
            self.assertFalse(snapshot['fresh'])
            self.assertEqual(snapshot['gripper']['opening'], 79 / 80)
            self.assertEqual(len(snapshot['motors']), 7)


if __name__ == '__main__':
    unittest.main()
