"""Native startup integration with fake feedback, SDK and subprocess handoff."""
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
import io
import json
import tempfile
import unittest
from unittest.mock import Mock,patch

import metal_armfarm_bridge as bridge
import metal_armfarm_worker as worker
import metal_peer_state as peer
from metal_startup_policy import REQUIRED,StartupPolicy


class StartupIntegrationTests(unittest.TestCase):
    def setUp(self):
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        self.home=Path(temporary.name);self.root=self.home/'native';self.root.mkdir(mode=0o700)
        updates=self.home/'armfarm/updates';updates.mkdir(parents=True);(updates/'lock').touch(mode=0o600)
        (self.home/'armfarm/profiles').mkdir()
        for target in ('metal_startup_policy.Path.home','metal_armfarm_bridge.Path.home','metal_armfarm_worker.Path.home'):
            p=patch(target,return_value=self.home);p.start();self.addCleanup(p.stop)
        p=patch('platform.node',return_value='emma-p1');p.start();self.addCleanup(p.stop)
        self.broker=bridge.Broker(self.root,adapter_sources={'fixture':'fixed'})
        self.ownership=SimpleNamespace(lock=lambda exclusive:nullcontext())
        self.evidence=dict.fromkeys(REQUIRED,True);self.evidence.update(sample_age_seconds=.01,hardware_identity='a'*64)

    def test_internal_handoff_has_durable_pending_intent_and_no_faked_human_fields(self):
        calls=[]
        def send(request,*,startup_token):
            from protected_rental.transaction import station_update_guard
            with self.assertRaises(BlockingIOError):
                with station_update_guard(_home=self.home):raise AssertionError('Lease claim entered startup transaction')
            self.assertNotIn('operator_confirmed',request);self.assertNotIn('workspace_clear',request)
            self.assertEqual(request['operation'],'enable')
            policy=self.broker.startup_policy(request['arm']);state=policy.load()
            self.assertEqual(state['phase'],'pending');self.assertEqual(state['attempt'],startup_token)
            calls.append(request['arm']);self.broker.workers[request['arm']]=Mock(poll=Mock(return_value=None))
            self.broker.states[request['arm']]='fold'
            return dict(ok=True,state='fold')
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence),patch.object(self.broker,'_send_worker',side_effect=send):
            result=self.broker.clean_startup(self.ownership)
        self.assertEqual(calls,['left','right']);self.assertTrue(all(row['enabled'] for row in result.values()))
        self.assertFalse(self.broker.startup_status('left')['reset_required'])

    def test_unknown_enable_ack_latches_across_new_broker_without_retry(self):
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence),patch.object(self.broker,'_send_worker',side_effect=RuntimeError('lost acknowledgement')) as send:
            self.broker.clean_startup(self.ownership);count=send.call_count
            self.broker.clean_startup(self.ownership);self.assertEqual(send.call_count,count)
        self.assertTrue(self.broker.startup_status('left')['reset_required'])
        self.assertEqual(self.broker.startup_policy('left').load()['phase'],'latched')

    def test_attempt_failure_diagnostics_distinguish_worker_and_completion_without_payloads(self):
        for stage in ('worker_enable','policy_complete'):
            with self.subTest(stage=stage):
                # Each case needs a clean arm; uncertainty is deliberately not retried.
                arm='left' if stage=='worker_enable' else 'right'
                policy=self.broker.startup_policy(arm)
                reply=dict(ok=False,state='fault',error=dict(code='hardware_fault',message='SECRET_PAYLOAD'),
                           result=dict(token='SECRET_TOKEN'),operator_confirmed='SECRET_FLAG')
                if stage=='policy_complete':reply=dict(ok=True,state='fold',result='SECRET_RESULT')
                log=io.StringIO()
                with patch.object(self.broker,'startup_evidence',return_value=self.evidence), \
                        patch.object(self.broker,'_send_worker',return_value=reply), \
                        patch.object(self.broker,'startup_policy',return_value=policy), \
                        patch.object(policy,'complete',side_effect=OSError('SECRET_DISK_PATH')), \
                        patch('metal_armfarm_bridge.sys.stderr',log):
                    self.broker.clean_startup(self.ownership,arms=(arm,))
                event=json.loads(log.getvalue())
                self.assertEqual(event['event'],'clean_startup_failed')
                self.assertEqual(event['phase'],stage)
                self.assertEqual(event['exception_type'],'ValueError' if stage=='worker_enable' else 'OSError')
                self.assertEqual(event['worker_reply'],dict(ok=reply['ok'],state=reply['state'],
                    error_code='hardware_fault' if stage=='worker_enable' else None))
                self.assertNotIn('SECRET',log.getvalue())
                self.assertTrue(policy.load()['phase']=='latched')

    def test_preflight_failures_emit_no_attempt_diagnostic(self):
        log=io.StringIO()
        with patch.object(self.broker,'startup_evidence',side_effect=ValueError('SECRET_PREFLIGHT')), \
                patch('metal_armfarm_bridge.sys.stderr',log):
            self.broker.clean_startup(self.ownership)
            self.broker.clean_startup(self.ownership)
        self.assertEqual(log.getvalue(),'')

    def test_worker_exception_has_only_fixed_stage_and_exception_class(self):
        log=io.StringIO()
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence), \
                patch.object(self.broker,'_send_worker',side_effect=RuntimeError('SECRET_ACK_PAYLOAD')), \
                patch('metal_armfarm_bridge.sys.stderr',log):
            self.broker.clean_startup(self.ownership,arms=('left',))
        event=json.loads(log.getvalue())
        self.assertEqual(event['phase'],'worker_enable')
        self.assertEqual(event['exception_type'],'RuntimeError')
        self.assertEqual(event['worker_reply'],dict(ok=None,state=None,error_code=None))
        self.assertNotIn('SECRET',log.getvalue())

    def test_diagnostic_io_failure_cannot_prevent_durable_fault_latch(self):
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence), \
                patch.object(self.broker,'_send_worker',side_effect=RuntimeError('lost ACK')), \
                patch('metal_armfarm_bridge.sys.stderr',Mock(write=Mock(side_effect=OSError('log unavailable')))):
            self.broker.clean_startup(self.ownership,arms=('left',))
        self.assertEqual(self.broker.startup_policy('left').load()['phase'],'latched')

    def test_interrupted_session_never_starts_another_worker(self):
        self.broker.active_paths['left'].write_text('{}')
        with patch.object(self.broker,'startup_evidence',side_effect=ValueError('not clean')),patch.object(self.broker,'_send_worker') as send:
            self.broker.clean_startup(self.ownership)
        send.assert_not_called();self.assertEqual(self.broker.startup_policy('left').load()['reason'],'interrupted')

    def test_no_ownership_or_incomplete_feedback_never_opens_controller(self):
        with patch.object(self.broker,'_send_worker') as send:
            self.broker.clean_startup(None)
            with patch.object(self.broker,'startup_evidence',return_value=dict(self.evidence,feedback_fresh=False)):
                self.broker.clean_startup(self.ownership)
        send.assert_not_called()

    def test_update_and_owner_maintenance_journals_defer_until_removed_then_recheck(self):
        for relative in ('transaction.json','station-maintenance/active.json'):
            marker=self.home/'armfarm/updates'/relative;marker.parent.mkdir(exist_ok=True);marker.write_text('{}')
            with patch.object(self.broker,'startup_evidence') as evidence,patch.object(self.broker,'_send_worker') as send:
                result=self.broker.clean_startup(self.ownership)
                self.assertEqual(result['left']['reason'],'maintenance_or_preparation_pending')
                evidence.assert_not_called();send.assert_not_called()
            marker.unlink()
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence) as evidence,patch.object(self.broker,'_send_worker',return_value=dict(ok=True,state='fold')) as send:
            self.broker.clean_startup(self.ownership,arms=('left',))
        self.assertEqual(evidence.call_count,2);send.assert_called_once()

    def test_updater_exclusive_lock_and_rental_preparation_never_allow_handoff(self):
        import fcntl
        with (self.home/'armfarm/updates/lock').open('r') as descriptor:
            fcntl.flock(descriptor,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with patch.object(self.broker,'_send_worker') as send:self.broker.clean_startup(self.ownership)
            send.assert_not_called()
        (self.root/'rental-prepared-left.json').write_text('{}')
        with patch.object(self.broker,'_send_worker') as send:self.broker.clean_startup(self.ownership)
        send.assert_not_called()

    def actual_evidence_fixture(self):
        import json
        (self.home/'armfarm/updates/installed.json').write_text(json.dumps(dict(source='a'*40)))
        header=self.home/'metal-python-ros/metal_sdk/native/can_manager.h';header.parent.mkdir(parents=True);header.write_bytes(b'qualified SDK header')
        assets=self.home/'calibration';assets.mkdir()
        for name in ('camera-wood-frame-provisional.json','left-gravity-offsets.txt','shared-joint-profile.json','model.urdf'):
            (assets/name).write_bytes(b'fixed commissioned geometry')
        self.ownership.selection=lambda:dict(station='emma-p1',mode='dual',generation=1)
        self.ownership.rental=SimpleNamespace(transition=Mock())
        replies={motor:bytes([motor,128,0,128,0,0,0,20]) for motor in range(1,8)}
        return assets,replies

    def test_actual_evidence_collector_requires_both_complete_disabled_stationary_samples(self):
        assets,replies=self.actual_evidence_fixture()
        with patch('protected_rental.qualify_feedback.FeedbackQualification') as qualification,patch('emma_joint_profile.ROOT',assets),patch('metal_kinematic_model.select_model',return_value=SimpleNamespace(sdk_urdf=assets/'model.urdf')),patch('metal_peer_state.read_motor_replies',return_value=replies) as read:
            result=self.broker.startup_evidence('left',self.ownership)
        self.assertTrue(StartupPolicy.evidence_ok(result));self.assertEqual(read.call_count,2)
        self.ownership.rental.transition.assert_called_once_with()
        self.assertEqual(qualification.return_value.check.call_args.args[0],'a'*40)
        with patch('protected_rental.qualify_feedback.FeedbackQualification'),patch('emma_joint_profile.ROOT',assets),patch('metal_kinematic_model.select_model',return_value=SimpleNamespace(sdk_urdf=assets/'model.urdf')):
            for bad in ({key:value for key,value in replies.items() if key!=7},dict(replies,**{})):
                if len(bad)==7:bad[1]=bytes([0x81,128,0,128,0,0,0,20])
                with patch('metal_peer_state.read_motor_replies',return_value=bad),self.assertRaises(ValueError):
                    self.broker.startup_evidence('left',self.ownership)

    def test_deferred_retry_waits_for_maintenance_then_one_attempt_per_arm(self):
        marker=self.home/'armfarm/updates/transaction.json';marker.write_text('{}')
        with patch.object(self.broker,'startup_evidence',return_value=self.evidence),patch.object(self.broker,'_send_worker',return_value=dict(ok=True,state='fold')) as send,patch.object(bridge.time,'sleep',side_effect=lambda seconds:marker.unlink()):
            self.broker.clean_startup_loop(self.ownership)
        self.assertEqual(send.call_count,2)

    def test_public_request_cannot_supply_internal_authorization_or_skip_confirmation(self):
        for request in (dict(arm='left',operation='enable',_startup_token='a'*32,operator_confirmed=True),
                        dict(arm='left',operation='enable'),dict(arm='left',operation='reset_broker')):
            with self.assertRaises(ValueError):bridge.validate_request(request)

    def test_latched_no_worker_projects_reset_needed_and_normal_explicit_reset_clears(self):
        self.broker.startup_policy('left').fault()
        with patch.object(self.broker,'_observe_snapshot',return_value=dict(warnings=[])):
            result=self.broker.handle(dict(operation='observe',arm='left'))['result']
        self.assertTrue(result['broker_reset']['needed']);self.assertEqual(result['session_state'],'fault')
        with patch('metal_ownership.StationOwnership',return_value=self.ownership),patch.object(self.broker,'startup_evidence',return_value=self.evidence),patch.object(bridge,'verify_disabled_motors') as disabled:
            reply=self.broker._reset_session('left',0,operator_confirmed=True)
        self.assertTrue(reply['ok']);disabled.assert_called_once_with('left')
        self.assertTrue(self.broker.startup_policy('left').check(self.evidence)['eligible'])

    def test_worker_fault_persists_after_protective_hold_before_later_disable_or_restart(self):
        session=worker.Session.__new__(worker.Session);session.side='left';session.stop_path=self.root/'stop-left'
        events=[];session.motor=Mock();session.audio=Mock();session.invalidate_preparation=Mock()
        session.hold=Mock(side_effect=lambda:events.append('held'))
        original=StartupPolicy.fault
        def latch(policy,*args):
            self.assertEqual(events,['held']);events.append('latched');return original(policy,*args)
        with patch.object(StartupPolicy,'fault',latch):session.notice('fault','synthetic hardware fault')
        self.assertEqual(events,['held','latched'])
        self.assertEqual(StartupPolicy(self.broker.startup_directory,'left').load()['phase'],'latched')
        self.broker.startup_policy('left').clean_disabled()
        self.assertFalse(self.broker.startup_policy('left').check(self.evidence)['eligible'])


class WorkerEnableTests(unittest.TestCase):
    def fake(self,root,stroke=40.):
        motor=Mock(bus='can0');motor.disabled_pose.return_value=[0.]*6+[stroke];motor.sample.return_value=([0.]*6+[stroke],[0.]*7,[0.]*7)
        session=SimpleNamespace(enabled=False,initialize=Mock(),motor=motor,side='left',require_folded_start=Mock(),
            origin=[0.]*6+[stroke],audio=Mock(available=True),check_stop=Mock(),stop_path=root/'stop-left',
            lease=SimpleNamespace(command=lambda function,*args:function(*args)),sample=Mock(),notice=Mock(),
            settings={},watch=Mock(),recover_overopen_gripper=Mock(),recover_operating_gripper=Mock(),qualify_owner_park_anchor=Mock())
        return session

    def test_startup_enable_holds_measured_pose_without_any_gripper_recovery(self):
        with tempfile.TemporaryDirectory() as temp:
            session=self.fake(Path(temp))
            with patch.object(worker,'read_peer',return_value=SimpleNamespace(overopen_rad=0)),patch.object(worker,'ActuatorCurrentMonitor'),patch.object(worker.threading,'Thread'):
                result=worker.Session._execute(session,dict(operation='enable',expected_stop_generation=0),startup_only=True)
            self.assertEqual(result['joints_deg'],[0.]*6)
            session.motor.target.assert_called_once_with([0.]*6);session.motor.enable.assert_called_once_with()
            session.recover_overopen_gripper.assert_not_called();session.recover_operating_gripper.assert_not_called()
            session.require_folded_start.assert_called_once();session.qualify_owner_park_anchor.assert_called_once_with(0)

    def test_startup_needing_gripper_recovery_rejects_before_target_or_enable(self):
        for stroke,excess in ((81.,0),(40.,.01),(-1.,0)):
            with tempfile.TemporaryDirectory() as temp:
                session=self.fake(Path(temp),stroke)
                with patch.object(worker,'read_peer',return_value=SimpleNamespace(overopen_rad=excess)):
                    with self.assertRaisesRegex(ValueError,'no recovery motion'):
                        worker.Session._execute(session,dict(operation='enable'),startup_only=True)
                session.motor.enable.assert_not_called();session.motor.target.assert_not_called()

    def raw_replies(self,gripper_code):
        return {i:bytes([i])+int(gripper_code if i==7 else 32767).to_bytes(2,'big')+bytes(5)
                for i in range(1,8)}

    def test_startup_rejects_below_physical_zero_and_upper_before_sdk_writes(self):
        angles=tuple(.002+i*.02 for i in range(81))
        # Negative feedback beyond physical-zero quantization stays invalid.
        for code in (32766,round((1.7/6.28+1)*65535/2)):
            with self.subTest(code=code),tempfile.TemporaryDirectory() as temp:
                session=self.fake(Path(temp));session.motor.angles=angles
                raw=self.raw_replies(code)
                with patch.object(peer,'read_motor_replies',return_value=raw):
                    with self.assertRaisesRegex(ValueError,'raw gripper feedback'):
                        worker.Session._execute(session,dict(operation='enable'),startup_only=True)
                session.motor.target.assert_not_called();session.motor.enable.assert_not_called()
                session.audio.begin.assert_not_called();session.require_folded_start.assert_not_called()
                session.recover_overopen_gripper.assert_not_called();session.recover_operating_gripper.assert_not_called()

    def test_closed_endpoint_startup_retains_pose_without_gripper_recovery(self):
        first_table_code=round((.002/6.28+1)*65535/2)
        for code in range(32767,first_table_code+1):
            with self.subTest(code=code),tempfile.TemporaryDirectory() as temp:
                session=self.fake(Path(temp),stroke=0.)
                session.motor.angles=tuple(.002+i*.02 for i in range(81))
                with patch.object(peer,'read_motor_replies',return_value=self.raw_replies(code)), \
                        patch.object(worker,'ActuatorCurrentMonitor'),patch.object(worker.threading,'Thread'):
                    worker.Session._execute(session,dict(operation='enable',expected_stop_generation=0),startup_only=True)
                session.motor.enable.assert_called_once_with();session.motor.target.assert_called_once_with([0.]*6)
                session.recover_overopen_gripper.assert_not_called();session.recover_operating_gripper.assert_not_called()

    def test_in_range_raw_feedback_accepts_startup_without_changing_conversion(self):
        with tempfile.TemporaryDirectory() as temp:
            session=self.fake(Path(temp));session.motor.angles=tuple(.002+i*.02 for i in range(81))
            raw=self.raw_replies(round((.4/6.28+1)*65535/2))
            with patch.object(peer,'read_motor_replies',return_value=raw),patch.object(worker,'ActuatorCurrentMonitor'),patch.object(worker.threading,'Thread'):
                worker.Session._execute(session,dict(operation='enable',expected_stop_generation=0),startup_only=True)
            session.motor.enable.assert_called_once_with();session.motor.target.assert_called_once_with([0.]*6)
            session.recover_overopen_gripper.assert_not_called();session.recover_operating_gripper.assert_not_called()

    def test_manual_read_peer_retains_bounded_raw_recovery_conversion(self):
        angles=tuple(.002+i*.02 for i in range(81))
        with patch.object(peer,'read_motor_replies',return_value=self.raw_replies(32767)):
            value=peer.read_peer('left',angles)
        self.assertEqual(value.stroke_mm,0);self.assertEqual(value.overopen_rad,0)
        with patch.object(peer,'read_motor_replies',return_value=self.raw_replies(round((1.7/6.28+1)*65535/2))):
            value=peer.read_peer('left',angles)
        self.assertEqual(value.stroke_mm,80);self.assertGreater(value.overopen_rad,0)

    def test_normal_supervised_enable_retains_existing_recovery_behavior(self):
        with tempfile.TemporaryDirectory() as temp:
            session=self.fake(Path(temp))
            with patch.object(worker,'read_peer',return_value=SimpleNamespace(overopen_rad=0)),patch.object(worker,'ActuatorCurrentMonitor'),patch.object(worker.threading,'Thread'):
                worker.Session._execute(session,dict(operation='enable',expected_stop_generation=0))
            session.recover_overopen_gripper.assert_called_once_with(0);session.recover_operating_gripper.assert_called_once_with()


if __name__=='__main__':unittest.main()
