"""Offline opt-in actual-route envelope; no SDK/ROS/socket/hardware startup."""
import copy
import math
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock,patch

import numpy as np
from scipy.spatial.transform import Rotation
from metal_armfarm_worker import Session,ShortTranslationEnvelope
from metal_armfarm_bridge import validate_request,Broker
from metal_actuator_current_gate import JointCurrentPrelimit


TARGET=dict(frame='wood',position_mm=[100,100,205],orientation={'mode':'maintain'},motion_envelope='short_translation')
ZERO=[0.]*6


class Bounds:
    def check(self,q):return np.array([100+q[0]*1000,100+q[1]*1000,200+q[2]*1000])
    def link6_transform_wood(self,q):
        transform=np.eye(4);transform[:3,:3]=Rotation.from_euler('z',q[5]).as_matrix()
        transform[:3,3]=self.check(q)/1000
        return transform


class ShortTests(unittest.TestCase):
    def session(self):
        session=Session.__new__(Session)
        session.side='left';session.state='holding';session.enabled=True;session.paused=False;session.fault=None
        session.settings={'broad_deg_s':7};session.frame_path=Path('fixed-frame');session.urdf=Path('fixed-model')
        session.departure=[];session.origin=ZERO+[40];session.limits=[(-180,180)]*6
        session.sample=Mock(return_value=(ZERO+[40],[0.]*7));session.motor=Mock()
        session.motor.measured_enabled_sample.return_value=(ZERO+[40],[0.]*7,[0.]*7)
        session.guard=Mock();session.guard.bounds=Bounds();session.lease=Mock()
        session.lease.command.side_effect=lambda action,*args:action(*args)
        session.current_monitor=Mock();session.current_monitor.command.side_effect=lambda action,*args:action(*args)
        session.command_lock=threading.RLock();session.check_stop=Mock();session.audio=Mock();session.history=[]
        session.recover_operating_gripper=Mock(return_value=False)
        return session

    def planner(self,*args):
        goal=ZERO.copy();goal[2]=.005
        return dict(target=args[5],start_rad=list(args[6]),route=[goal])

    def test_optional_preset_and_capability_are_strict_and_no_numeric_overrides(self):
        request=dict(arm='left',operation='plan',target=copy.deepcopy(TARGET))
        validate_request(request)
        for change in ({'motion_envelope':{'name':'short_translation','max_mm':100}},
                       {'motion_envelope':'unbounded'},{'orientation':{'mode':'downward','spin_deg':0}}):
            with self.assertRaises(ValueError):validate_request(dict(request,target=dict(TARGET,**change)))
        with tempfile.TemporaryDirectory() as folder,patch('metal_armfarm_bridge.source_hashes',return_value={}):
            cap=Broker(Path(folder)).handle(dict(arm='left',operation='capabilities'))['result']
        self.assertIs(type(cap['short_translation_protocol']),int);self.assertEqual(cap['short_translation_protocol'],1)
        self.assertEqual(cap['motion_envelopes'],['short_translation'])

    def test_fixed_limits_allow_any_short_translation_direction_not_only_positive_z(self):
        for delta in ([5,0,0],[-5,0,0],[0,4,0],[0,0,-5],[1,2,3]):
            target=dict(TARGET,position_mm=(np.array([100,100,200])+delta).tolist())
            envelope=ShortTranslationEnvelope(Bounds(),ZERO,target)
            q=ZERO.copy();q[:3]=(np.array(delta)/1000).tolist();envelope.check_route([ZERO,q])
            envelope.check_route([q,ZERO])
        for target in (dict(TARGET,position_mm=[100,100,205.01]),dict(TARGET,position_mm=[float('nan'),100,200])):
            with self.assertRaises(ValueError):ShortTranslationEnvelope(Bounds(),ZERO,target)

    def test_joint_orientation_and_corridor_violations_refuse_without_fallback(self):
        envelope=ShortTranslationEnvelope(Bounds(),ZERO,TARGET)
        for point in ([.001,0,0,0,0,0],[0,0,0,0,0,math.radians(1.1)],[0,0,0,math.radians(3.1),0,0],
                      [False,0,0,0,0,0],[float('inf')]*6,[1e300]*6):
            with self.subTest(point=point),self.assertRaises(ValueError):envelope.check_route([ZERO,point])

    def test_all_interpolations_checked_even_when_waypoint_endpoints_are_valid(self):
        class CurvedBounds(Bounds):
            def check(self,q):
                xyz=super().check(q);xyz[0]+=2*math.sin(math.pi*q[2]/.005);return xyz
        envelope=ShortTranslationEnvelope(CurvedBounds(),ZERO,TARGET)
        end=ZERO.copy();end[2]=.005
        envelope.check_point(end)
        with self.assertRaisesRegex(ValueError,'corridor'):envelope.check_route([ZERO,end])
        with self.assertRaisesRegex(ValueError,'corridor'):envelope.check_route([end,ZERO])

    def test_actual_move_replan_is_checked_even_if_previous_preview_was_safe(self):
        session=self.session()
        unsafe=ZERO.copy();unsafe[0]=.003;unsafe[2]=.005
        with patch('metal_armfarm_worker.cartesian_candidate',side_effect=[self.planner(*[None]*5,TARGET,ZERO),
                dict(target=TARGET,start_rad=ZERO,route=[unsafe])]):
            session.plan(TARGET)
            with tempfile.TemporaryDirectory() as folder:
                session.stop_path=Path(folder)/'stop-left';session.stream=Mock()
                with self.assertRaisesRegex(ValueError,'corridor'):
                    session._execute(dict(operation='move',target=copy.deepcopy(TARGET),expected_stop_generation=0))
                session.stream.assert_not_called()
        session.motor.target.assert_not_called()

    def test_stream_checks_actual_start_and_forward_reverse_route_before_writing(self):
        session=self.session();envelope=ShortTranslationEnvelope(session.guard.bounds,ZERO,TARGET)
        goal=ZERO.copy();goal[2]=.005
        session.motor.measured_enabled_sample.return_value=([.002,0,0,0,0,0,40],[0.]*7,[0.]*7)
        with self.assertRaisesRegex(ValueError,'corridor'):
            session.stream([goal],7,translation_envelope=envelope)
        session.motor.target.assert_not_called();session.audio.begin.assert_not_called()

    def test_every_write_checks_generated_segment_and_fresh_measurement_inside_command_fence(self):
        session=self.session();envelope=ShortTranslationEnvelope(session.guard.bounds,ZERO,TARGET)
        goal=ZERO.copy();goal[2]=.002
        with tempfile.TemporaryDirectory() as folder:
            session.stop_path=Path(folder)/'stop-left'
            session.write(goal,translation_envelope=envelope)
            session.motor.target.assert_called_once_with(goal)
            session.motor.measured_enabled_sample.return_value=([.002,0,0,0,0,0,40],[0.]*7,[0.]*7)
            with self.assertRaisesRegex(RuntimeError,'runtime guard'):session.write(goal,translation_envelope=envelope)
            self.assertEqual(session.motor.target.call_count,1)
            session.motor.measured_enabled_sample.side_effect=ValueError('stale')
            with self.assertRaisesRegex(RuntimeError,'feedback unavailable'):session.write(goal,translation_envelope=envelope)
            self.assertEqual(session.motor.target.call_count,1)
        self.assertGreaterEqual(session.check_stop.call_count,3)
        self.assertGreaterEqual(session.lease.command.call_count,3)

    def test_real_stream_checks_every_sdk_interpolation_and_reports_distinct_motion_evidence(self):
        session=self.session();envelope=ShortTranslationEnvelope(session.guard.bounds,ZERO,TARGET)
        q=ZERO.copy();commands=[]
        session.sample.side_effect=lambda:(q.copy()+[40],[0.]*7)
        session.motor.measured_enabled_sample.side_effect=lambda:(q.copy()+[40],[0.]*7,[0.]*7)
        def target(point):commands.append(list(point));q[:]=point
        session.motor.target.side_effect=target
        end=ZERO.copy();end[2]=.005
        with patch('metal_armfarm_worker.time.sleep'),patch('metal_armfarm_worker.time.monotonic',return_value=0.):
            result=session.stream([end],.5,translation_envelope=envelope)
        self.assertTrue(result['reached']);self.assertGreater(len(commands),1)
        self.assertEqual(session.guard.check_route.call_count,3)
        for command in commands:envelope.check_point(command)
        receipt=result['motion_envelope_receipt']
        expected=hashlib.sha256(b''.join(json.dumps(q,separators=(',',':')).encode()+b'\n' for q in commands)).hexdigest()
        self.assertEqual(receipt['commanded_setpoints_sha256'],expected)
        self.assertEqual(receipt['commanded_setpoint_count'],len(commands))
        self.assertGreater(receipt['checked_feedback_reads'],len(commands))
        self.assertAlmostEqual(receipt['max_commanded_displacement_mm'],5.)
        self.assertAlmostEqual(receipt['max_sampled_displacement_mm'],5.)
        self.assertAlmostEqual(receipt['commanded_setpoint_travel_mm'],5.)
        self.assertIn('not continuous',receipt['sampled_basis'])
        self.assertIs(receipt['executed'],True)
        self.assertEqual(len(receipt['checked_waypoint_route_sha256']),64)

    def test_measured_excursion_after_first_setpoint_prevents_every_later_sdk_write(self):
        session=self.session();envelope=ShortTranslationEnvelope(session.guard.bounds,ZERO,TARGET)
        q=ZERO.copy();calls=[0];commands=[]
        session.sample.side_effect=lambda:(q.copy()+[40],[0.]*7)
        def measured():
            calls[0]+=1
            value=q.copy()
            if calls[0]>=4:value[0]=.002
            return value+[40],[0.]*7,[0.]*7
        session.motor.measured_enabled_sample.side_effect=measured
        def target(point):commands.append(list(point));q[:]=point
        session.motor.target.side_effect=target
        end=ZERO.copy();end[2]=.005
        with patch('metal_armfarm_worker.time.sleep'),patch('metal_armfarm_worker.time.monotonic',return_value=0.):
            with self.assertRaisesRegex(RuntimeError,'runtime guard'):
                session.stream([end],.5,translation_envelope=envelope)
        self.assertEqual(len(commands),1)
        self.assertEqual(session.state,'moving')  # Native main converts this RuntimeError into measured hold/fault.

    def test_opt_in_execute_passes_constraint_to_normal_stream_while_plain_maintain_does_not(self):
        session=self.session();session.stream=Mock(return_value={'reached':True})
        with tempfile.TemporaryDirectory() as folder:
            session.stop_path=Path(folder)/'stop-left'
            with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner):
                session._execute(dict(operation='move',target=copy.deepcopy(TARGET),expected_stop_generation=0))
                self.assertIsInstance(session.stream.call_args.kwargs['translation_envelope'],ShortTranslationEnvelope)
                session.stream.reset_mock()
                plain={key:value for key,value in TARGET.items() if key!='motion_envelope'}
                session._execute(dict(operation='move',target=plain,expected_stop_generation=0))
                self.assertEqual(session.stream.call_args.kwargs,{})

    def test_current_prelimit_for_opt_in_never_attempts_historical_rollback(self):
        session=self.session();session._execute=Mock(side_effect=JointCurrentPrelimit('limit'))
        session.recover_prelimit=Mock()
        with self.assertRaisesRegex(RuntimeError,'no automatic rollback'):
            session.execute(dict(operation='move',target=copy.deepcopy(TARGET)))
        session.recover_prelimit.assert_not_called();session.lease.end_motion.assert_called_once()
        # Existing untagged maintain semantics keep the established recovery path.
        with self.assertRaises(JointCurrentPrelimit):
            session.execute(dict(operation='move',target={key:value for key,value in TARGET.items() if key!='motion_envelope'}))

    def test_stop_arriving_during_extra_checks_prevents_sdk_write(self):
        session=self.session();envelope=ShortTranslationEnvelope(session.guard.bounds,ZERO,TARGET)
        session.check_stop.side_effect=[None,None,RuntimeError('Stop arrived')]
        with self.assertRaisesRegex(RuntimeError,'Stop arrived'):
            session.write([0,0,.003,0,0,0],translation_envelope=envelope)
        session.motor.target.assert_not_called()


if __name__=='__main__':unittest.main()
