"""Rental delegation/watchdog qualification with files, clocks and fake workers only."""
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from metal_ownership import StationOwnership
from metal_rental import RentalDenied, SERVICE
from metal_armfarm_bridge import Broker


BOOT = '11111111-1111-4111-8111-111111111111'
OTHER_BOOT = '22222222-2222-4222-8222-222222222222'
TARGET = dict(position_mm=[100, 200, 300], frame='wood', orientation=dict(mode='downward', spin_deg=0))


class RentalTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='metal-rental-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.owner = StationOwnership(self.root / 'ownership.json')
        self.owner.transition('emma', 'dual', 0)
        self.now = [1000.]
        self.owner.rental.clock = lambda: self.now[0]
        self.owner.rental.boot = lambda: BOOT
        self.paths = {}
        for side in ('left', 'right'):
            parent = self.root / 'canonical' / side
            parent.mkdir(parents=True, mode=0o700)
            (parent / 'owners').mkdir(mode=0o700)
            self.paths[side] = str(parent / 'lease.json')
        self.config = dict(version=1, station='emma', station_id='emma-x0', boot_id=BOOT, profile_generation=1,
                           service=SERVICE, leases=dict(self.paths))
        self.write(self.owner.rental.path, self.config)
        self.context = dict(session_id='alice', generation='alice-generation', profile_generation=1, boot_id=BOOT)
        self.claim()
        self.parent = PurePosixPath(f'/user.slice/user-{os.getuid()}.slice/user@{os.getuid()}.service/app.slice')

    def write(self, path, value):
        path = Path(path); path.write_text(json.dumps(value)); path.chmod(0o600)

    def claim(self, side='left', context=None, status='active', expires=1100):
        context = context or self.context
        self.write(self.paths[side], dict(station_id='emma-x0', arm=side,
            session_id=context['session_id'], generation=context['generation'], expires_at=expires,
            status=status, expiry_attempted=False))

    def request(self, operation='move', **changes):
        request = dict(arm='left', operation=operation, request_id='action-one', _rental=deepcopy(self.context))
        if operation in ('plan', 'move'): request['target'] = deepcopy(TARGET)
        if operation in ('move', 'gripper', 'park', 'unpack'): request['expected_stop_generation'] = 0
        if operation == 'gripper': request['opening'] = .5
        request.update(changes)
        return request

    def admission(self, request=None):
        request = request or self.request()
        return self.owner.rental.admission(request['arm'], request['_rental'], request['operation'])

    def broker(self):
        with patch('metal_armfarm_bridge.source_hashes', return_value={'software-fixture': 'fixed'}), \
             patch('metal_armfarm_bridge.read_boot_id', return_value=BOOT):
            return Broker(self.root / 'broker')

    def arm(self, context=None, generation=0):
        context = context or self.context
        self.owner.rental.arm('left', context, 'move', generation)

    def held(self, context=None, generation=1):
        self.owner.rental.note_stop('left', context or self.context,
            dict(ok=True, result=dict(hold_confirmed=True, stop_generation=generation)))

    def test_opt_in_fixed_service_exact_context_and_no_monitor_role(self):
        with patch('metal_ownership.caller_group', return_value=self.parent / SERVICE):
            with self.owner.admit(None, self.request()) as admitted:
                self.assertEqual(admitted.context, self.context)
            for operation in ('enable', 'disable', 'reset_broker', 'execute_pair', 'turn_start', 'nudge_move'):
                with self.subTest(operation=operation), self.assertRaises(ValueError):
                    with self.owner.admit(None, self.request(operation)): pass
            with self.assertRaises(ValueError):
                with self.owner.admit(None, dict(arm='left', operation='stop')): pass
        for group in (self.parent / 'armfarm-agent-emma-left.service', self.parent / SERVICE / 'child.scope'):
            with patch('metal_ownership.caller_group', return_value=group), self.assertRaises(ValueError):
                with self.owner.admit(None, self.request()): pass

    def test_idle_delegation_still_blocks_old_agent_and_preserves_monitor_power(self):
        self.claim(status='ended')
        for role in ('agent', 'monitor'):
            group = self.parent / f'armfarm-{role}-emma-left.service'
            with patch('metal_ownership.caller_group', return_value=group), self.assertRaises(ValueError):
                with self.owner.admit(None, dict(arm='left', operation='move')): pass
        with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-monitor-emma-left.service'):
            for operation in ('enable', 'disable', 'reset_broker'):
                with self.owner.admit(None, dict(arm='left', operation=operation, operator_confirmed=True)): pass
        # Native validate_request still enforces the confirmation flags.
        from metal_armfarm_bridge import validate_request
        with self.assertRaises(ValueError): validate_request(dict(arm='left', operation='enable'))

    def test_recorded_reads_are_bound_and_available_during_quarantine_without_actuation(self):
        self.arm()
        self.owner.rental.uncertain('left', self.context)
        for operation in ('telemetry', 'camera_frame'):
            request = self.request(operation)
            if operation == 'camera_frame': request['camera_id'] = 'overhead'
            admission = self.admission(request)
            broker = self.broker()
            with patch.object(broker, '_recorded_read', return_value=dict(available=False)) as read, \
                 patch.object(broker, '_send', side_effect=AssertionError('No worker commands')), \
                 patch.object(broker, '_stop_members', side_effect=AssertionError('No stop')):
                response = broker.handle(request, rental_admission=admission)
                self.assertTrue(response['ok'])
                read.assert_called_once_with(request, admission)
                bare = dict(request); bare.pop('_rental')
                self.assertFalse(broker.handle(bare)['ok'])
        with self.assertRaises(ValueError): self.admission(self.request('move'))
        self.now[0] = 1200
        with self.assertRaises(ValueError): self.admission(self.request('telemetry'))

    def test_read_request_unknown_maintenance_fields_never_reach_native_read_handler(self):
        broker = self.broker()
        request = self.request('telemetry', view='full', driver='/dev/can0')
        admission = self.admission(request)
        with patch.object(broker, '_recorded_read', side_effect=AssertionError('No driver selectors')):
            self.assertFalse(broker.handle(request, rental_admission=admission)['ok'])

    def test_reserved_and_expired_states_block_every_profile_selector(self):
        for status in ('starting', 'active', 'ending', 'blocked'):
            self.claim(status=status, expires=999)
            other = StationOwnership(self.owner.path)
            with self.subTest(status=status), self.assertRaises(ValueError):
                other.transition('emma', 'quiesced', 1)
        self.claim(status='ended')
        self.assertEqual(StationOwnership(self.owner.path).transition('emma', 'quiesced', 1)['generation'], 2)

    def test_long_lived_profile_selector_sees_new_broker_receipts(self):
        reader = StationOwnership(self.owner.path)
        with self.assertRaises(ValueError): reader.transition('emma', 'quiesced', 1)
        self.arm(); self.held(); self.claim(status='ended')
        self.assertEqual(reader.transition('emma', 'quiesced', 1)['generation'], 2)

    def test_unused_absence_is_safe_but_missing_used_or_corrupt_lease_is_not(self):
        Path(self.paths['left']).unlink()
        self.assertEqual(StationOwnership(self.owner.path).transition('emma', 'quiesced', 1)['generation'], 2)
        self.write(self.owner.path, dict(station='emma', mode='dual', generation=1))
        (Path(self.paths['left']).parent / 'owners' / 'prior.json').write_text('{}')
        with self.assertRaises(ValueError): self.owner.transition('emma', 'quiesced', 1)
        self.claim(); Path(self.paths['left']).write_text('not JSON')
        with self.assertRaises(ValueError): self.owner.transition('emma', 'quiesced', 1)

    def test_native_receipt_history_blocks_missing_canonical_state_even_without_owner_directory(self):
        self.arm(); self.held(); self.claim(status='ended')
        Path(self.paths['left']).unlink()
        shutil.rmtree(Path(self.paths['left']).parent / 'owners')
        self.owner.rental.path.unlink()
        with self.assertRaises(ValueError): StationOwnership(self.owner.path).transition('emma', 'quiesced', 1)
        with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-agent-emma-left.service'):
            with self.assertRaises(ValueError):
                with StationOwnership(self.owner.path).admit(None, dict(arm='left', operation='move')): pass

    def test_wrong_lease_profile_boot_fields_and_pair_mode_fail_closed(self):
        for field, value in (('session_id', 'other'), ('generation', 'other'), ('profile_generation', 2), ('boot_id', OTHER_BOOT)):
            context = dict(self.context, **{field: value})
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.owner.rental.admission('left', context, 'move')
        with self.assertRaises(ValueError): self.owner.rental.admission('left', dict(self.context, override=True), 'move')
        self.owner.rental.boot = lambda: OTHER_BOOT
        with self.assertRaises(ValueError): self.admission()
        self.owner.rental.boot = lambda: BOOT
        self.write(self.owner.path, dict(station='emma', mode='pair', generation=1))
        with self.assertRaises(ValueError): self.admission()
        with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-agent-emma-pair.service'):
            for operation in ('plan_pair', 'stage_pair', 'execute_pair'):
                with self.assertRaises(ValueError):
                    with self.owner.admit(None, dict(arm='left', operation=operation)): pass
            # Existing owner emergency pair stop remains available.
            with self.owner.admit(None, dict(arm='left', operation='stop_pair')): pass

    def test_stop_can_close_same_owner_after_expiry_block_and_stale_profile(self):
        self.claim(status='blocked', expires=900)
        self.write(self.owner.path, dict(station='emma', mode='quiesced', generation=2))
        self.owner.rental.boot = lambda: OTHER_BOOT
        with patch('metal_ownership.caller_group', return_value=self.parent / SERVICE):
            with self.owner.admit(None, self.request('stop')): pass
            with self.assertRaises(ValueError):
                with self.owner.admit(None, self.request('stop', _rental=dict(self.context, generation='wrong'))): pass

    def test_capability_profile_is_sanitized_and_omitted_when_authority_stale(self):
        self.assertEqual(self.owner.rental.profile(), dict(protocol_version=1, profile_generation=1,
            boot_id=BOOT, arms=['left', 'right'], blocked_arms=[]))
        self.assertNotIn('lease', json.dumps(self.owner.rental.profile()))
        self.owner.rental.boot = lambda: OTHER_BOOT
        self.assertIsNone(self.owner.rental.profile())
        self.owner.rental.boot = lambda: BOOT
        self.write(self.owner.path, dict(station='emma', mode='pair', generation=1))
        self.assertIsNone(self.owner.rental.profile())
        self.write(self.owner.path, dict(station='emma', mode='dual', generation=2))
        self.assertIsNone(self.owner.rental.profile())

    def test_profile_identity_and_canonical_station_identity_are_distinct(self):
        self.assertEqual(self.owner.selection()['station'], 'emma')
        self.assertEqual(json.loads(Path(self.paths['left']).read_text())['station_id'], 'emma-x0')
        self.admission().check(); self.arm()
        self.assertEqual(self.owner.rental.state['known']['left']['station_id'], 'emma-x0')
        self.write(self.owner.rental.path, dict(self.config, station_id='emma-p0'))
        with self.assertRaises(ValueError): self.admission()
        self.write(self.owner.rental.path, dict(self.config, station='other-profile'))
        with self.assertRaises(ValueError): self.admission()

    def test_profile_reports_quarantine_and_unknown_journal_without_mutation(self):
        self.arm()
        guard = self.owner.rental
        guard.state['entries']['left']['quarantined'] = True
        guard._save()
        before = guard.journal.read_bytes()
        self.assertEqual(guard.profile()['blocked_arms'], ['left'])
        self.assertEqual(guard.journal.read_bytes(), before)
        guard.journal.write_text('corrupt')
        state = json.dumps(guard.state, sort_keys=True)
        self.assertEqual(guard.profile()['blocked_arms'], ['left', 'right'])
        self.assertFalse(guard.invalid)
        self.assertEqual(json.dumps(guard.state, sort_keys=True), state)
        self.assertEqual(guard.journal.read_text(), 'corrupt')
        self.assertEqual(guard.profile()['arms'], ['left', 'right'])

    def test_absent_delegation_does_not_write_watch_state_or_stop_anything(self):
        self.owner.rental.path.unlink()
        stop = Mock()
        self.owner.rental.step(stop)
        stop.assert_not_called(); self.assertFalse(self.owner.rental.journal.exists())
        with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-agent-emma-left.service'):
            with self.owner.admit(None, dict(arm='left', operation='move')): pass

    def test_legacy_relative_owner_path_keeps_working_without_delegation(self):
        directory = self.root / 'relative'; directory.mkdir()
        previous = Path.cwd()
        try:
            os.chdir(directory)
            owner = StationOwnership(Path('owner.json'))
            owner.transition('emma', 'dual', 0)
            with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-agent-emma-left.service'):
                with owner.admit(None, dict(arm='left', operation='move')): pass
            self.assertFalse(owner.rental.journal.exists())
        finally:
            os.chdir(previous)

    def test_broker_watchdog_survives_missing_bridge_and_stops_once_at_expiry(self):
        # There is deliberately no StationService/bridge expiry object in this test.
        self.arm(); unchanged = Path(self.paths['left']).read_bytes()
        self.now[0] = 1101
        stop = Mock(return_value={'confirmed': True, 'hold_confirmed': True})
        self.owner.rental.step(stop); self.owner.rental.step(stop)
        stop.assert_called_once_with('left', 0)
        self.assertEqual(Path(self.paths['left']).read_bytes(), unchanged)
        entry = self.owner.rental.state['entries']['left']
        self.assertTrue(entry['quarantined']); self.assertTrue(entry['stop_attempted'])
        with self.assertRaises(ValueError): StationOwnership(self.owner.path).transition('emma', 'quiesced', 1)

    def test_unknown_or_revoked_authority_triggers_only_known_side_stop(self):
        for change in ('corrupt-lease', 'remove-grant', 'corrupt-watch'):
            with self.subTest(change=change):
                self.setUp()
                self.arm()
                if change == 'corrupt-lease': Path(self.paths['left']).write_text('invalid')
                elif change == 'remove-grant': self.owner.rental.path.unlink()
                else: self.owner.rental.journal.write_text('invalid')
                stop = Mock(return_value={'confirmed': False})
                self.owner.rental.step(stop); self.owner.rental.step(stop)
                stop.assert_called_once_with('left', 0)
                self.assertTrue(self.owner.rental.state['entries']['left']['quarantined'])

    def test_journal_failure_does_not_suppress_watchdog_stop_or_release_ownership(self):
        self.arm(); self.now[0] = 1101
        stop = Mock(return_value={'confirmed': True})
        with patch('metal_rental.atomic', side_effect=OSError('disk unavailable')):
            self.owner.rental.step(stop)
        stop.assert_called_once_with('left', 0)
        self.assertTrue(self.owner.rental.state['entries']['left']['quarantined'])

    def test_old_timer_and_stop_ack_cannot_cancel_new_registered_lease(self):
        self.arm(); self.held(); self.claim(status='ended')
        new = dict(self.context, session_id='bob', generation='bob-generation')
        self.claim(context=new, expires=2000)
        self.arm(context=new, generation=1)
        self.now[0] = 1101
        stop = Mock()
        self.owner.rental.step(stop); self.held(context=self.context, generation=99)
        stop.assert_not_called()
        entry = self.owner.rental.state['entries']['left']
        self.assertEqual(entry['context'], new); self.assertEqual(entry['stop_generation'], 1)

    def test_same_owner_cleanup_and_native_owner_recovery_preserve_canonical_lease(self):
        self.arm(); self.now[0] = 1101
        self.owner.rental.step(Mock(return_value={'confirmed': False}))
        self.held(); self.claim(status='ended')
        self.assertEqual(StationOwnership(self.owner.path).transition('emma', 'quiesced', 1)['generation'], 2)
        self.assertEqual(json.loads(Path(self.paths['left']).read_text())['session_id'], 'alice')

    def test_worker_payload_strips_context_but_receipts_retain_lease_and_stop_generation(self):
        broker = self.broker(); request = self.request(); admission = self.admission(request)
        with patch.object(broker, '_send', return_value=dict(ok=True, result={'reached': True})) as worker:
            first = broker.handle(request, rental_admission=admission)
            self.assertTrue(first['ok'], first)
            self.assertEqual(first['request_id'], request['request_id'])
            self.assertEqual(worker.call_args.args[0]['expected_stop_generation'], 0)
            self.assertNotIn('_rental', worker.call_args.args[0])
            replay = broker.handle(request, rental_admission=admission)
            self.assertTrue(replay['ok']); self.assertEqual(replay['request_id'], request['request_id'])
            self.assertEqual(worker.call_count, 1)
            self.claim(status='ended')
            self.assertFalse(broker.handle(request, rental_admission=admission)['ok'])
            self.assertEqual(worker.call_count, 1)
        # Passing JSON context directly to the broker is never authentication.
        self.assertFalse(broker.handle(request)['ok'])

    def test_bound_worker_pause_has_exact_durable_request_receipt(self):
        broker = self.broker(); request = self.request()
        paused = dict(ok=False, state='holding',
                      error=dict(code='paused', message='Operator requested hold', recoverable=True))
        with patch.object(broker, '_send', return_value=paused) as worker:
            first = broker.handle(request, rental_admission=self.admission(request))
            self.assertFalse(first['ok'])
            self.assertEqual(first['error']['code'], 'paused')
            self.assertEqual(first['request_id'], request['request_id'])
            self.assertEqual(first['state'], 'holding')
            self.assertEqual(broker.handle(request, rental_admission=self.admission(request)), first)
            self.assertEqual(worker.call_count, 1)
        receipt = broker.receipts / (hashlib.sha256(request['request_id'].encode()).hexdigest() + '.json')
        saved = json.loads(receipt.read_text())['response']
        self.assertEqual(saved['request_id'], request['request_id'])
        self.assertEqual(saved['error']['code'], 'paused')
        self.assertFalse(self.owner.rental.state['entries']['left']['quarantined'])

    def test_delegated_stop_echoes_request_id_and_legacy_response_stays_unchanged(self):
        broker = self.broker(); request = self.request('stop', request_id='stop-one')
        result = dict(confirmed=True, hold_confirmed=True, no_active_session=False,
                      queued_cancelled=False, state='holding', stop_generation=1)
        with patch.object(broker, '_stop_members', return_value={'left': result}) as stop:
            response = broker.handle(request, rental_admission=self.admission(request))
        self.assertTrue(response['ok']); self.assertEqual(response['request_id'], 'stop-one')
        stop.assert_called_once_with(('left',), {'left': 0})
        with patch.object(broker, '_stop_members', return_value={'left': result}):
            legacy = broker.handle(dict(arm='left', operation='stop', request_id='legacy-stop'))
        self.assertTrue(legacy['ok']); self.assertNotIn('request_id', legacy)

    def successor_before_motion(self, status='ending'):
        self.arm();self.held();self.claim(status='ended')
        successor=dict(self.context,session_id='bob',generation='bob-generation')
        self.claim(context=successor,status=status,expires=2000)
        return successor

    def test_successor_can_stop_and_end_before_first_motion_after_held_predecessor(self):
        successor=self.successor_before_motion()
        callback=Mock()
        def stop(generation):
            durable=json.loads(self.owner.rental.journal.read_text())['entries']['left']
            self.assertEqual(durable['context'],successor)
            self.assertEqual(durable['state'],'active')
            callback(generation)
            return dict(hold_confirmed=True,confirmed=True,stop_generation=2)
        result=self.owner.rental.stop('left',successor,lambda:1,stop)
        self.assertTrue(result['hold_confirmed']);callback.assert_called_once_with(1)
        entry=json.loads(self.owner.rental.journal.read_text())['entries']['left']
        self.assertEqual(entry['context'],successor);self.assertEqual(entry['state'],'held')
        self.assertFalse(entry['quarantined'])
        # Canonical End may now finish; the normal profile/next-lease gates
        # observe the newly held current owner rather than the old watchdog.
        self.claim(context=successor,status='ended',expires=2000)
        self.owner.rental.transition()

    def test_successor_stop_refuses_active_quarantined_unconfirmed_or_invalid_predecessor(self):
        successor=self.successor_before_motion()
        original=deepcopy(self.owner.rental.state)
        for change in (dict(state='active'),dict(state='blocked'),dict(quarantined=True),dict(stop_attempted=False)):
            with self.subTest(change=change):
                self.owner.rental.state=deepcopy(original)
                self.owner.rental.state['entries']['left'].update(change);self.owner.rental._save()
                stop=Mock()
                with self.assertRaises(ValueError):self.owner.rental.stop('left',successor,lambda:1,stop)
                stop.assert_not_called()
        self.owner.rental.state=deepcopy(original);self.owner.rental._save()
        self.owner.rental.journal.write_text('{broken')
        stop=Mock()
        with self.assertRaises(ValueError):self.owner.rental.stop('left',successor,lambda:1,stop)
        stop.assert_not_called()

    def test_successor_journal_failure_still_stops_known_owner_but_never_reports_clean(self):
        successor=self.successor_before_motion()
        stop=Mock(return_value=dict(hold_confirmed=True,stop_generation=2))
        with patch.object(self.owner.rental,'_save',side_effect=OSError('disk full')):
            with self.assertRaisesRegex(ValueError,'journal requires reconciliation'):
                self.owner.rental.stop('left',successor,lambda:1,stop)
        stop.assert_called_once_with(1)
        entry=self.owner.rental.state['entries']['left']
        self.assertEqual(entry['context'],successor);self.assertEqual(entry['state'],'blocked')
        self.assertTrue(entry['quarantined'])

    def test_unconfirmed_successor_stop_quarantines_current_owner(self):
        successor=self.successor_before_motion()
        result=self.owner.rental.stop('left',successor,lambda:1,
            Mock(return_value=dict(hold_confirmed=False,confirmed=False,stop_generation=2)))
        self.assertFalse(result['hold_confirmed'])
        entry=self.owner.rental.state['entries']['left']
        self.assertEqual(entry['context'],successor);self.assertTrue(entry['quarantined'])

    def test_successor_stop_requires_current_profile_boot_and_monotonic_native_generation(self):
        successor=self.successor_before_motion();stop=Mock()
        with self.assertRaisesRegex(ValueError,'regressed'):
            self.owner.rental.stop('left',successor,lambda:0,stop)
        with patch.object(self.owner.rental,'boot',return_value=OTHER_BOOT),self.assertRaises(ValueError):
            self.owner.rental.stop('left',successor,lambda:1,stop)
        self.write(self.owner.path,dict(station='emma',mode='dual',generation=2))
        with self.assertRaises(ValueError):self.owner.rental.stop('left',successor,lambda:1,stop)
        stop.assert_not_called()

    def test_successor_stop_callback_failure_retains_quarantined_owner(self):
        successor=self.successor_before_motion()
        with self.assertRaises(TimeoutError):
            self.owner.rental.stop('left',successor,lambda:1,Mock(side_effect=TimeoutError('unknown')))
        entry=json.loads(self.owner.rental.journal.read_text())['entries']['left']
        self.assertEqual(entry['context'],successor);self.assertTrue(entry['quarantined'])
        self.assertEqual(entry['state'],'blocked')

    def test_delayed_predecessor_stop_cannot_touch_unarmed_successor(self):
        broker=self.broker();self.arm();self.held()
        request=self.request('stop',request_id='old-held-stop');admission=self.admission(request)
        entered,resume=threading.Event(),threading.Event();responses=[]
        original=admission.stop
        def delayed(*args):entered.set();resume.wait(2);return original(*args)
        with patch.object(admission,'stop',side_effect=delayed),patch.object(broker,'_stop_members') as stop:
            worker=Mock();broker.workers['left']=worker
            task=threading.Thread(target=lambda:responses.append(broker.handle(request,rental_admission=admission)))
            task.start();self.assertTrue(entered.wait(1))
            self.claim(status='ended')
            successor=dict(self.context,session_id='bob',generation='bob-generation')
            self.claim(context=successor,status='active',expires=2000)
            resume.set();task.join(2);self.assertFalse(task.is_alive())
        self.assertFalse(responses[0]['ok']);stop.assert_not_called()
        self.assertIs(broker.workers['left'],worker)

    def test_delayed_old_stop_cannot_change_new_owner_worker_or_stop_generation(self):
        broker = self.broker(); self.arm()
        request = self.request('stop', request_id='late-stop'); admission = self.admission(request)
        entered, resume = threading.Event(), threading.Event()
        original = admission.stop; replies = []
        def delayed_stop(*args):
            entered.set(); resume.wait(2); return original(*args)
        with patch.object(admission, 'stop', side_effect=delayed_stop), patch.object(broker, '_stop_members') as stop:
            thread = threading.Thread(target=lambda: replies.append(broker.handle(request, rental_admission=admission)))
            thread.start(); self.assertTrue(entered.wait(1))
            # A different trusted closeout completed while the old handler was
            # paused, and a new canonical/native lease has since been admitted.
            self.held(); self.claim(status='ended')
            new = dict(self.context, session_id='bob', generation='bob-generation')
            self.claim(context=new, expires=2000); self.arm(context=new, generation=1)
            broker.save_receipt(broker.root / 'stop-generation-left.json', 1)
            new_worker = Mock(); broker.workers['left'] = new_worker
            resume.set(); thread.join(2); self.assertFalse(thread.is_alive())
        self.assertFalse(replies[0]['ok']); stop.assert_not_called()
        self.assertEqual(json.loads((broker.root / 'stop-generation-left.json').read_text()), 1)
        self.assertIs(broker.workers['left'], new_worker)
        self.assertEqual(self.owner.rental.state['entries']['left']['context'], new)

    def test_revoked_or_absent_delegation_never_allows_protected_unbound_stop(self):
        self.owner.rental.path.unlink()
        self.write(self.owner.path, dict(station='emma', mode='pair', generation=1))
        with patch('metal_ownership.caller_group', return_value=self.parent / SERVICE):
            for operation in ('stop', 'stop_pair'):
                with self.assertRaises(ValueError):
                    with self.owner.admit(None, dict(arm='left', operation=operation)): pass
        with patch('metal_ownership.caller_group', return_value=self.parent / 'armfarm-monitor-emma-pair.service'):
            for operation in ('stop', 'stop_pair'):
                with self.owner.admit(None, dict(arm='left', operation=operation)): pass

    def test_lease_is_rechecked_after_queue_without_faulting_native_worker(self):
        broker = self.broker(); request = self.request()
        def queue(*_args, **_kwargs):
            broker.motion_owner = 'left'; self.claim(status='ended'); return 'acquired'
        with patch.object(broker, '_motion_turn', side_effect=queue), patch.object(broker, '_send') as worker:
            response = broker.handle(request, rental_admission=self.admission())
        self.assertFalse(response['ok']); self.assertEqual(response['error']['code'], 'rental_unavailable')
        worker.assert_not_called(); self.assertNotEqual(broker.states['left'], 'fault')

    def test_unpack_arms_watchdog_binds_replay_and_rechecks_owner_after_queue(self):
        broker = self.broker(); request = self.request('unpack')
        with patch.object(broker, '_send', return_value=dict(ok=True, result={'reached': True, 'unpacked': True})) as worker:
            response = broker.handle(request, rental_admission=self.admission(request))
            self.assertTrue(response['ok']); self.assertEqual(response['request_id'], request['request_id'])
            self.assertEqual(self.owner.rental._state()['entries']['left']['context'], self.context)
            self.assertNotIn('_rental', worker.call_args.args[0])
            replay = broker.handle(request, rental_admission=self.admission(request))
            self.assertEqual(replay, response); worker.assert_called_once()
        self.claim(status='ended')
        with self.assertRaises(ValueError): self.admission(request)

    def test_unpack_missing_generation_and_owner_expired_in_queue_do_not_dispatch(self):
        broker = self.broker(); request = self.request('unpack')
        missing = dict(request); missing.pop('expected_stop_generation')
        with patch.object(broker, '_send') as worker:
            response = broker.handle(missing, rental_admission=self.admission(missing))
        self.assertFalse(response['ok']); worker.assert_not_called()
        def queue(*_args, **_kwargs):
            broker.motion_owner = 'left'; self.claim(status='ended'); return 'acquired'
        with patch.object(broker, '_motion_turn', side_effect=queue), patch.object(broker, '_send') as worker:
            response = broker.handle(request, rental_admission=self.admission(request))
        self.assertFalse(response['ok']); worker.assert_not_called()

    def test_plan_requires_no_client_stop_generation_and_does_not_arm_motion_watch(self):
        broker = self.broker(); request = self.request('plan')
        with patch.object(broker, '_send', return_value=dict(ok=True, result={'planned': True})):
            self.assertTrue(broker.handle(request, rental_admission=self.admission(request))['ok'])
        self.assertEqual(self.owner.rental._state()['entries'], {})

    def test_uncertain_native_receipt_quarantines_and_requests_conditional_stop(self):
        broker = self.broker(); request = self.request(); self.arm()
        key = hashlib.sha256(request['request_id'].encode()).hexdigest()
        broker.save_receipt(broker.receipts / (key + '.json'), dict(
            fingerprint=hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest(), boot_id=BOOT))
        response = broker.handle(request, rental_admission=self.admission())
        self.assertEqual(response['error']['code'], 'outcome_unknown')
        stop = Mock(return_value={'confirmed': True})
        self.owner.rental.step(stop)
        stop.assert_called_once_with('left', 0)


    def test_durable_renewal_chain_advances_watchdog_without_stop_and_preserves_initial_owner(self):
        from protected_rental.lease_renewal import directory
        side=Path(self.paths['left']).parent
        original=dict(station_id='emma-x0',arm='left',session_id='alice',generation='alice-generation',expires_at=1100)
        owner=side/'owners'/(hashlib.sha256(b'alice').hexdigest()+'.json')
        self.write(owner,original); initial=owner.read_bytes()
        self.arm()
        folder=directory(side,'alice','alice-generation');folder.mkdir(parents=True)
        intent=dict(original,request_id='renew-one',expected_expires_at=1100,expires_at=1200,issued_at=1000)
        self.write(folder/(hashlib.sha256(b'renew-one').hexdigest()+'.json'),dict(intent=intent,status='completed'))
        self.claim(expires=1200)
        stop=Mock(return_value={'confirmed':True});self.owner.rental.step(stop)
        stop.assert_not_called()
        self.assertEqual(self.owner.rental.state['entries']['left']['expires_at'],1200)
        self.assertEqual(owner.read_bytes(),initial)
        self.held(generation=1)
        self.owner.rental.prepare_predecessor('left',dict(session_id='alice',generation='alice-generation',expires_at=1200),1)

    def test_unproved_deadline_change_cannot_hide_behind_new_motion_registration(self):
        side=Path(self.paths['left']).parent
        self.write(side/'owners'/(hashlib.sha256(b'alice').hexdigest()+'.json'),
            dict(station_id='emma-x0',arm='left',session_id='alice',generation='alice-generation',expires_at=1100))
        self.arm();self.claim(expires=1200)
        with self.assertRaises(ValueError):self.arm()
        stop=Mock(return_value={'confirmed':True});self.owner.rental.step(stop)
        stop.assert_called_once_with('left',0)


if __name__ == '__main__': unittest.main()
