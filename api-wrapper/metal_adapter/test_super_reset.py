"""Owner recovery with fake workers, immutable lease files and cached samples."""
import copy
import hashlib
import json
import os
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_bridge import validate_request
import test_metal_rental as rentals


class SuperResetTests(unittest.TestCase):
    def setUp(self):
        self.fx=rentals.RentalTests();self.fx.setUp();self.addCleanup(self.fx.doCleanups)
        self.b=self.fx.broker();self.b.rental_guard=self.fx.owner.rental
        self.worker=Mock(pid=os.getpid());self.worker.poll.return_value=None
        self.b.workers['left']=self.worker;self.b.states['left']='holding'
        self.b.worker_paused['left']=(self.worker,True)
        self.b._send=Mock(side_effect=AssertionError('Super reset must not command a worker'))
        self.b._send_worker=Mock(side_effect=AssertionError('Super reset must not command a worker'))
        self.fx.arm(generation=7);self.fx.held(generation=8);self.fx.claim(status='ended')
        owner=self.fx.root/'canonical/left/owners'/ (hashlib.sha256(b'alice').hexdigest()+'.json')
        self.fx.write(owner,dict(station_id='emma-x0',arm='left',session_id='alice',generation='alice-generation',expires_at=1100))
        self.stop=self.b.stop_paths['left'];self.stop.touch();self.stop.with_suffix('.ack').touch()
        self.b.save_receipt(self.b.root/'stop-generation-left.json',9)
        self.sample=dict(fresh=True,motors=[dict(connected=True,faults=[],status=1,velocity_rad_s=0.)for _ in range(7)])
        self.b._observe_snapshot=Mock(side_effect=lambda *a,**k:copy.deepcopy(self.sample))
        for target,value in [('metal_armfarm_bridge.source_hashes',self.b.sources),
                             ('metal_armfarm_bridge._process_starttime','worker-start')]:
            p=patch(target,return_value=value);p.start();self.addCleanup(p.stop)
        self.evidence='stop-'+'a'*32
        self.record=dict(ok=True,arm='left',operation='stop',state='holding',result=dict(
            evidence_id=self.evidence,stop_generation=9,os_boot_id=rentals.BOOT,hold_confirmed=True,
            owner_hold_provenance=self.b._hold_provenance('left',self.worker)))
        self.write_record()
        self.original_lease=(self.fx.root/'canonical/left/lease.json').read_bytes()
        self.owner_before=owner.read_bytes()

    def write_record(self):self.b.save_receipt(self.b.receipts/(self.evidence+'.json'),self.record)
    def run_reset(self,**kwargs):
        return self.b.handle(dict(arm='left',operation='super_reset',request_id='one-reset',
            expected_stop_generation=9,operator_confirmed=True,**kwargs))
    def assert_blocked(self):
        result=self.run_reset()['result']
        self.assertFalse(result['recovery_completed']);self.assertIsNone(result['public_rental_ready'])
        self.assertEqual(self.fx.owner.rental._state()['entries']['left']['stop_generation'],8)
        self.b._send.assert_not_called();self.b._send_worker.assert_not_called()

    def test_exact_live_owner_stop_rebinds_only_watch_generation(self):
        result=self.run_reset()['result']
        self.assertTrue(result['recovery_completed']);self.assertTrue(result['rental_prepare_available'])
        self.assertEqual(self.fx.owner.rental._state()['entries']['left']['stop_generation'],9)
        self.assertEqual((self.fx.root/'canonical/left/lease.json').read_bytes(),self.original_lease)
        owner=self.fx.root/'canonical/left/owners'/(hashlib.sha256(b'alice').hexdigest()+'.json')
        self.assertEqual(owner.read_bytes(),self.owner_before)
        self.assertTrue(self.stop.exists());self.assertTrue(self.stop.with_suffix('.ack').exists())
        self.assertEqual(result['motor_commands'],0);self.assertIsNone(result['public_rental_ready'])
        self.b._send.assert_not_called();self.b._send_worker.assert_not_called()
        self.assertEqual(self.run_reset()['result'],result,'Same request replays only its durable receipt')

    def test_active_lease_is_never_reconciled(self):
        self.fx.claim(status='active');self.assert_blocked()
    def current_marker(self):
        self.b.save_receipt(self.b.active_paths['left'],dict(arm='left',worker_pid=self.worker.pid,boot_id=rentals.BOOT))
    def test_known_stationary_owner_without_stop_proof_can_offer_separate_supported_shutdown(self):
        self.current_marker();del self.record['result']['owner_hold_provenance'];self.write_record()
        result=self.run_reset()['result']
        self.assertFalse(result['recovery_completed']);self.assertTrue(result['supported_shutdown_required'])
        self.assertEqual(result['observed_state'],'holding');self.assertEqual(result['stop_generation'],9)
        self.b._send.assert_not_called();self.b._send_worker.assert_not_called()
    def test_shutdown_classification_requires_ended_authority_and_known_current_owner(self):
        self.current_marker();self.fx.claim(status='active')
        self.assertFalse(self.run_reset()['result']['supported_shutdown_required'])
    def test_shutdown_classification_rejects_motion_and_unknown_feedback(self):
        self.current_marker()
        for change in ('moving','stale','owner','queue'):
            with self.subTest(change=change):
                self.b.states['left']='holding';self.sample['fresh']=True
                self.b.worker_paused['left']=(self.worker,True);self.b.motion_queue.clear()
                if change=='moving':self.b.states['left']='moving'
                elif change=='stale':self.sample['fresh']=False
                elif change=='owner':self.b.worker_paused['left']=None
                else:self.b.motion_queue.append(('right',object()))
                self.assertFalse(self.b._supported_shutdown_candidate('left',self.worker,9))
    def test_known_stationary_faulted_owner_can_offer_supported_shutdown_but_not_clear_fault(self):
        self.current_marker();self.b.states['left']='fault'
        result=self.run_reset()['result']
        self.assertTrue(result['supported_shutdown_required']);self.assertFalse(result['recovery_completed'])
        self.assertEqual(self.b.states['left'],'fault');self.assertNotIn('disabled',result)
    def test_shutdown_classifier_rejects_source_identity_drift_and_late_lease(self):
        self.current_marker()
        with patch('metal_armfarm_bridge.source_hashes',return_value={'changed':'bytes'}):
            self.assertFalse(self.b._supported_shutdown_candidate('left',self.worker,9))
        self.b.save_receipt(self.b.active_paths['left'],dict(arm='left',worker_pid=self.worker.pid,boot_id=rentals.OTHER_BOOT))
        self.assertFalse(self.b._supported_shutdown_candidate('left',self.worker,9))
        self.current_marker()
        def sample(*a,**k):
            self.fx.claim(status='active');return self.sample
        self.b._observe_snapshot.side_effect=sample
        self.assertFalse(self.b._supported_shutdown_candidate('left',self.worker,9))
    def test_new_owner_stop_archives_source_profile_and_worker_proof(self):
        member=dict(requested=True,confirmed=True,hold_confirmed=True,stop_generation=9,state='holding',queued_cancelled=False)
        with patch.object(self.b,'_stop_members',return_value={'left':member}):
            reply=self.b.handle(dict(arm='left',operation='stop'))
        result=reply['result']
        self.assertEqual(result['owner_hold_provenance'],self.b._hold_provenance('left',self.worker))
        saved=json.loads((self.b.receipts/(result['evidence_id']+'.json')).read_text())
        self.assertEqual(saved,reply)
    def test_tampered_immutable_owner_proof_is_blocked(self):
        owner=self.fx.root/'canonical/left/owners'/(hashlib.sha256(b'alice').hexdigest()+'.json')
        changed=json.loads(owner.read_text());changed['expires_at']=1200;self.fx.write(owner,changed)
        self.assert_blocked()
    def test_writable_receipt_is_not_authority(self):
        (self.b.receipts/(self.evidence+'.json')).chmod(0o666);self.assert_blocked()
    def test_legacy_stop_without_worker_provenance_is_preserved_and_blocked(self):
        del self.record['result']['owner_hold_provenance'];self.write_record();self.assert_blocked()
    def test_stale_worker_stop_provenance_is_blocked(self):
        self.record['result']['owner_hold_provenance']['worker_starttime']='previous';self.write_record();self.assert_blocked()
    def test_source_drift_is_blocked(self):
        with patch('metal_armfarm_bridge.source_hashes',return_value={'changed':'bytes'}):self.assert_blocked()
    def test_boot_drift_is_blocked(self):
        config=dict(self.fx.config,boot_id=rentals.OTHER_BOOT);self.fx.write(self.fx.owner.rental.path,config);self.assert_blocked()
    def test_profile_drift_is_blocked(self):
        config=dict(self.fx.config,profile_generation=2);self.fx.write(self.fx.owner.rental.path,config);self.assert_blocked()
    def test_freshness_and_fault_uncertainty_are_not_nuisance_warnings(self):
        self.sample['fresh']=False;self.assert_blocked()
    def test_live_fault_requires_supported_shutdown(self):
        self.b.states['left']='fault';self.assert_blocked()
    def test_external_watch_edit_is_never_adopted(self):
        journal=self.fx.owner.rental.journal
        changed=json.loads(journal.read_text());changed['entries']['left']['stop_generation']=9
        self.fx.write(journal,changed)
        result=self.run_reset()['result']
        self.assertFalse(result['recovery_completed']);self.assertEqual(json.loads(journal.read_text()),changed)
        self.b._send.assert_not_called();self.b._send_worker.assert_not_called()
    def test_repair_success_does_not_invent_final_readiness(self):
        samples=[self.sample,dict(fresh=False,motors=[])]
        self.b._observe_snapshot.side_effect=lambda *a,**k:copy.deepcopy(samples.pop(0))
        result=self.run_reset()['result']
        self.assertTrue(result['recovery_completed']);self.assertFalse(result['rental_prepare_available'])
        self.assertEqual(result['rental_prepare_blocked'],'feedback_unavailable')
    def test_no_ack_blocks_metadata_repair(self):
        self.stop.with_suffix('.ack').unlink();self.assert_blocked()
    def test_new_stop_during_sample_blocks_repair(self):
        def sample(*a,**k):
            self.b.save_receipt(self.b.root/'stop-generation-left.json',10);return self.sample
        self.b._observe_snapshot.side_effect=sample;self.assert_blocked()
    def test_disabled_candidate_uses_existing_reset_proof(self):
        self.b.workers['left']=None
        with patch.object(self.b,'_reset_session',return_value=dict(ok=True,state='inactive',result=dict(reset=True,disabled=True))) as reset:
            result=self.run_reset()['result']
        reset.assert_called_once_with('left',9,operator_confirmed=True)
        self.assertTrue(result['disabled']);self.assertTrue(result['recovery_completed'])
        self.assertFalse(result['rental_prepare_available']);self.assertEqual(result['rental_prepare_blocked'],'no_worker')
    def test_disabled_candidate_does_not_clear_active_rental(self):
        self.b.workers['left']=None;self.fx.claim(status='active')
        with patch.object(self.b,'_reset_session') as reset:result=self.run_reset()['result']
        reset.assert_not_called();self.assertFalse(result['recovery_completed'])
    def test_owner_recovered_bookkeeping_requires_actual_disabled_reset_receipt(self):
        guard=self.fx.owner.rental
        guard.state['entries']['left']['quarantined']=True;guard._save()
        before=guard.journal.read_bytes()
        request=dict(operation='super_reset')
        guard.owner_recovered('left',request,dict(ok=True,result=dict(recovery_completed=True)))
        self.assertEqual(guard.journal.read_bytes(),before,'Metadata-only reset cannot assert OFF recovery')
        guard.owner_recovered('left',request,dict(ok=True,result=dict(reset=True,disabled=True)))
        self.assertFalse(guard._state()['entries']['left']['quarantined'])
        self.assertEqual(guard._state()['entries']['left']['state'],'held')
        self.assertEqual(guard._state()['entries']['left']['stop_generation'],8)
    def test_confirmation_generation_and_no_override_contract(self):
        for change in ({'operator_confirmed':False},{'expected_stop_generation':True},{'force':True},{'_rental':{}}):
            request=dict(arm='left',operation='super_reset',operator_confirmed=True,expected_stop_generation=9)
            request.update(change)
            with self.subTest(change=change),self.assertRaises(ValueError):validate_request(request)


if __name__=='__main__':unittest.main()
