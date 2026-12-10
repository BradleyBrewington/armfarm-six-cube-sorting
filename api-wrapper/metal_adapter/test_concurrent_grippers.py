"""Software-only admission, peer-envelope and prelimit tests; no hardware access."""
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
import numpy as np
from unittest.mock import Mock, patch

from metal_armfarm_bridge import Broker, validate_request
from metal_armfarm_worker import Session
from metal_actuator_current_gate import JointCurrentPrelimit
from metal_peer_state import PeerMotionGuard, PeerPose
from metal_peer_scene import full_gripper_vertices


class ConcurrentGrippers(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        with patch('metal_armfarm_bridge.source_hashes',return_value={'test':'source'}):
            self.broker = Broker(self.tmp.name)
        self.broker.concurrent_grippers = lambda: True
        self.results = []

    def start(self, side, operation, token):
        t=threading.Thread(target=lambda:self.results.append(self.broker.handle(dict(
            arm=side,operation=operation,request_id=token,expected_stop_generation=0,
            **({'opening':.2} if operation=='gripper' else {})))))
        t.start();self.addCleanup(t.join,2);return t

    def test_different_grippers_overlap_with_broker_owned_envelopes(self):
        entered = {side:threading.Event() for side in ('left','right')}
        release = threading.Event();self.addCleanup(release.set)
        def send(request):
            self.assertTrue(request['_concurrent_gripper'])
            entered[request['arm']].set()
            self.assertTrue(release.wait(2))
            return dict(ok=True,state='holding',result={'completed':True,'reached':True})
        with patch.object(self.broker,'_send',side_effect=send):
            left=self.start('left','gripper','left');self.assertTrue(entered['left'].wait(1))
            right=self.start('right','gripper','right');self.assertTrue(entered['right'].wait(1))
            self.assertEqual(self.broker.motion_owner,'grippers')
            self.assertEqual(self.broker.gripper_owners,{'left','right'})
            release.set();left.join(2);right.join(2)
        self.assertIsNone(self.broker.motion_owner)
        self.assertFalse(self.broker.gripper_owners)
        self.assertTrue(all(r['ok'] for r in self.results))

    def test_same_gripper_and_arm_moves_do_not_overlap(self):
        for second_side,operation in (('left','gripper'),('right','move')):
            with self.subTest(side=second_side,operation=operation):
                entered=threading.Event();release=threading.Event();calls=[]
                def send(request):
                    calls.append(request)
                    if len(calls)==1:
                        entered.set();self.assertTrue(release.wait(2))
                    return dict(ok=True,state='holding',result={'completed':True,'reached':True})
                with patch.object(self.broker,'_send',side_effect=send):
                    first=self.start('left','gripper','first-'+operation);self.assertTrue(entered.wait(1))
                    second=self.start(second_side,operation,'second-'+operation)
                    time.sleep(.05);self.assertEqual(len(calls),1)
                    release.set();first.join(2);second.join(2)
                self.assertEqual(len(calls),2)

    def test_independent_profile_retains_global_serialization(self):
        self.broker.concurrent_grippers=lambda:False
        entered=threading.Event();release=threading.Event();calls=[]
        def send(request):
            self.assertNotIn('_concurrent_gripper',request);calls.append(request)
            if len(calls)==1:
                entered.set();self.assertTrue(release.wait(2))
            return dict(ok=True,state='holding',result={'completed':True,'reached':True})
        with patch.object(self.broker,'_send',side_effect=send):
            first=self.start('left','gripper','a');self.assertTrue(entered.wait(1))
            second=self.start('right','gripper','b');time.sleep(.05);self.assertEqual(len(calls),1)
            release.set();first.join(2);second.join(2)
        self.assertEqual(len(calls),2)

    def test_failure_requests_both_holds_and_does_not_retry(self):
        with patch.object(self.broker,'_send',return_value=dict(ok=False,error={'code':'hardware_fault'})) as send, \
                patch.object(self.broker,'_stop_members') as stop:
            response=self.broker.handle(dict(arm='left',operation='gripper',opening=.2,request_id='fault'))
        self.assertFalse(response['ok']);send.assert_called_once();stop.assert_called_once_with(('left','right'), {'left':0,'right':0})
        self.assertIsNone(self.broker.motion_owner)

    def test_transport_failure_uses_admitted_generation_guard(self):
        with patch.object(self.broker,'_send',side_effect=RuntimeError('worker lost')), \
                patch.object(self.broker,'_stop_members') as stop:
            response=self.broker.handle(dict(arm='left',operation='gripper',opening=.2,request_id='lost'))
        self.assertFalse(response['ok'])
        stop.assert_called_once_with(('left','right'),{'left':0,'right':0})
        self.assertIsNone(self.broker.motion_owner)

    def test_incomplete_or_unknown_gripper_outcomes_couple_stop(self):
        outcomes = ({'completed':False,'reached':False}, {'completed':True,'timed_out':True},
                    {'completed':True,'current_limited':True,'reached':False}, {},
                    {'completed':True,'reached':False})
        for index,result in enumerate(outcomes):
            with self.subTest(result=result), patch.object(self.broker,'_send',return_value=dict(ok=True,result=result)), patch.object(self.broker,'_stop_members') as stop:
                self.broker.handle(dict(arm='left',operation='gripper',opening=.2,request_id='incomplete-'+str(index)))
                stop.assert_called_once_with(('left','right'), {'left':0,'right':0})
        with patch.object(self.broker,'_send',return_value=dict(ok=True,result={'completed':True,'contact_hold':True,'reached':False})), patch.object(self.broker,'_stop_members') as stop:
            response=self.broker.handle(dict(arm='left',operation='gripper',opening=.2,request_id='contact'))
            self.assertTrue(response['ok']);stop.assert_not_called()

    def test_single_side_stop_is_coupled_during_shared_gripper_turn(self):
        self.broker.motion_owner='grippers';self.broker.gripper_owners={'left','right'}
        with patch.object(self.broker,'_stop_members',wraps=self.broker._stop_members) as stop:
            self.broker.handle(dict(arm='left',operation='stop'))
        stop.assert_called_once_with(('left','right'))
        for side in ('left','right'):
            self.assertEqual((Path(self.tmp.name)/('stop-generation-'+side+'.json')).read_text().strip(),'1')
        self.broker.motion_owner=None;self.broker.gripper_owners.clear()

    def test_supervisor_stop_survives_two_paused_results(self):
        entered = {side:threading.Event() for side in ('left','right')}
        release = threading.Event(); self.addCleanup(release.set)
        for side in entered:
            self.broker.workers[side] = Mock()
            self.broker.states[side] = 'holding'
        def send(request):
            entered[request['arm']].set()
            self.assertTrue(release.wait(2))
            return dict(ok=False,error={'code':'paused'})
        def acknowledge(_):
            for path in self.broker.stop_paths.values():
                path.with_suffix('.ack').write_text('original supervisor ack')
        with patch.object(self.broker,'_send',side_effect=send):
            left=self.start('left','gripper','supervised-left')
            self.assertTrue(entered['left'].wait(1))
            right=self.start('right','gripper','supervised-right')
            self.assertTrue(entered['right'].wait(1))
            with patch('metal_armfarm_bridge.time.sleep',side_effect=acknowledge):
                stopped=self.broker.handle(dict(arm='left',operation='stop_pair'))
            self.assertTrue(stopped['result']['confirmed'])
            release.set();left.join(2);right.join(2)
        for side,path in self.broker.stop_paths.items():
            self.assertEqual((self.broker.root/f'stop-generation-{side}.json').read_text(),'1')
            self.assertEqual(path.with_suffix('.ack').read_text(),'original supervisor ack')

    def test_real_failure_stops_unchanged_peer_preserving_newer_member_stop(self):
        def send(request):
            self.broker.save_receipt(self.broker.root/'stop-generation-left.json',1)
            self.broker.stop_paths['left'].with_suffix('.ack').write_text('newer ack')
            return dict(ok=False,error={'code':'hardware_fault'})
        with patch.object(self.broker,'_send',side_effect=send):
            self.broker.handle(dict(arm='left',operation='gripper',opening=.2,request_id='real-fault'))
        for side in ('left','right'):
            self.assertEqual((self.broker.root/f'stop-generation-{side}.json').read_text(),'1')
        self.assertEqual(self.broker.stop_paths['left'].with_suffix('.ack').read_text(),'newer ack')

    def test_conditional_stop_reports_superseded_without_ack_churn(self):
        self.broker._stop_members(('left','right'))
        for path in self.broker.stop_paths.values():path.with_suffix('.ack').write_text('keep')
        response=self.broker.handle(dict(arm='left',operation='stop_pair',
                                        expected_stop_generations={'left':0,'right':0}))
        self.assertFalse(response['result']['confirmed'])
        for side,member in response['result']['members'].items():
            self.assertTrue(member['superseded']);self.assertFalse(member['requested'])
            self.assertEqual(member['stop_generation'],1)
            self.assertEqual(self.broker.stop_paths[side].with_suffix('.ack').read_text(),'keep')
        for invalid in ({'left':0},{'left':True,'right':0},{'left':-1,'right':0}):
            with self.assertRaises(ValueError):
                validate_request(dict(arm='left',operation='stop_pair',expected_stop_generations=invalid))

    def test_caller_cannot_inject_gripper_mode(self):
        with self.assertRaisesRegex(ValueError,'broker-owned'):
            validate_request(dict(arm='left',operation='gripper',_concurrent_gripper=True))

    def test_concurrent_prelimit_does_not_enter_auto_open_or_park_recovery(self):
        session=Session.__new__(Session);session.lease=Mock();session.guard=Mock()
        session._execute=Mock(side_effect=JointCurrentPrelimit('J4 prelimit'))
        session.recover_prelimit=Mock();session.prepared_pair=None
        with self.assertRaisesRegex(RuntimeError,'retain hold'):
            session.execute(dict(operation='gripper',_concurrent_gripper=True))
        session.lease.begin_gripper_motion.assert_called_once()
        session.lease.end_motion.assert_called_once()
        session.recover_prelimit.assert_not_called()


class GripperPeerEnvelope(unittest.TestCase):
    def guard(self):
        self.pose=PeerPose('right',(0.,)*6,70.,'measured',enabled=True)
        with patch.object(PeerMotionGuard,'_start_watcher'):
            guard=PeerMotionGuard('right',lambda:self.pose)
            guard.begin_gripper_motion()
        return guard

    def test_full_stroke_is_allowed_without_moving_peer_collision_pose(self):
        guard=self.guard()
        for stroke in (0.,13.,57.,80.,57.,20.):
            self.assertIsNone(guard._accept_feedback(replace(self.pose,stroke_mm=stroke),time.monotonic()))
            self.assertEqual(guard.pose,self.pose)
        guard.end_motion();self.assertFalse(guard.gripper_envelope)

    def test_joint_motion_or_unhealthy_peer_fences_writes(self):
        for changed in (dict(joints_rad=(math.radians(.6),)+(0.,)*5),dict(enabled=False),dict(overopen_rad=.01)):
            guard=self.guard()
            self.assertIsNotNone(guard._accept_feedback(replace(self.pose,**changed),time.monotonic()))
            write=Mock()
            with self.assertRaises(RuntimeError):guard.command(write)
            write.assert_not_called()

    def test_both_jaw_envelopes_contain_every_stroke_and_reference(self):
        mesh=np.array([[-.01,-.02,-.03],[.01,.02,.03]])
        for link,direction in (('link7',1),('link8',-1)):
            for reference in (0.,17.,57.,80.):
                envelope=full_gripper_vertices(mesh,reference,link)
                for stroke in np.linspace(0,80,161):
                    pose=mesh+np.array([direction*(reference-stroke)/2000,0,0])
                    self.assertTrue((pose>=envelope.min(axis=0)-1e-12).all())
                    self.assertTrue((pose<=envelope.max(axis=0)+1e-12).all())

    def test_gripper_mode_requires_healthy_enabled_peer_at_admission(self):
        for update in ({'enabled':False},{'overopen_rad':.01}):
            pose=PeerPose('right',(0.,)*6,70.,'measured',enabled=True)
            with patch.object(PeerMotionGuard,'_start_watcher'):
                guard=PeerMotionGuard('right',lambda:replace(pose,**update))
                with self.assertRaisesRegex(ValueError,'healthy enabled'):
                    guard.begin_gripper_motion()

    def test_ordinary_motion_still_rejects_peer_jaw_travel(self):
        guard=self.guard();guard.end_motion()
        with patch.object(PeerMotionGuard,'_start_watcher'):guard.begin_motion()
        self.assertIsNotNone(guard._accept_feedback(replace(self.pose,stroke_mm=57.),time.monotonic()))


if __name__=='__main__':unittest.main()
