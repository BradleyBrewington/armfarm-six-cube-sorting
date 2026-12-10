"""Measured-orientation qualification using synthetic feedback and mocked planners."""
import copy
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import numpy as np
from scipy.spatial.transform import Rotation
from metal_armfarm_worker import Session,maintain_measured_target,target_pose
from metal_station_arm import StationArm
from metal_armfarm_bridge import Broker,validate_request
from test_metal_feedback_recording import replies,ANGLES,BOOT,decode_reply


TARGET=dict(frame='wood',position_mm=[250,-180,300],orientation=dict(mode='maintain'))


class MaintainTests(unittest.TestCase):
    def session(self):
        session=Session.__new__(Session)
        session.side='left';session.state='holding';session.frame_path=Path('fixed-frame.json')
        session.urdf=Path('fixed-model.urdf');session.limits=[(-180,180)]*6;session.departure=[]
        session.sample=Mock(return_value=([.9]*6+[40],[0.]*7))
        session.motor=Mock()
        session.motor.measured_enabled_sample.return_value=([.1,.2,.3,.4,.5,.6,41],[0.]*7,[0.]*7)
        session.guard=Mock()
        transform=np.eye(4);transform[:3,:3]=Rotation.from_euler('xyz',[120,20,75],degrees=True).as_matrix()
        session.guard.bounds.link6_transform_wood.return_value=transform
        return session,transform

    def planner(self,*args):
        return dict(target=args[5],start_rad=list(args[6]),route=[[.11]*6],joint_deg=[6.3]*6)

    def test_maintain_resolves_arbitrary_measured_rotation_without_downward_reorientation(self):
        _,transform=self.session()
        resolved=maintain_measured_target(copy.deepcopy(TARGET),transform)
        xyz,rotation=target_pose(resolved)
        np.testing.assert_allclose(rotation,transform[:3,:3])
        self.assertEqual(xyz.tolist(),TARGET['position_mm'])
        self.assertFalse(np.allclose(rotation[:,0],[0,0,-1]))
        self.assertEqual(TARGET['orientation'],{'mode':'maintain'})

    def test_maintain_rejects_client_matrix_spin_and_malformed_trusted_fk(self):
        for orientation in ({'mode':'maintain','rotation':np.eye(3).tolist()},
                            {'mode':'maintain','spin_deg':0},{'mode':'matrix','rotation':np.eye(3).tolist()}):
            with self.subTest(orientation=orientation),self.assertRaises(ValueError):
                maintain_measured_target(dict(TARGET,orientation=orientation),np.eye(4))
        for transform in (np.eye(3),np.full((4,4),float('nan')),np.diag([-1,1,1,1])):
            with self.assertRaises(ValueError):maintain_measured_target(TARGET,transform)

    def test_measured_snapshot_is_both_fk_input_and_existing_guarded_planner_start(self):
        session,transform=self.session()
        with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner) as planner:
            result=session.plan(copy.deepcopy(TARGET))
        measured=session.motor.measured_enabled_sample.return_value[0]
        session.guard.bounds.link6_transform_wood.assert_called_once_with(measured[:6])
        self.assertEqual(list(planner.call_args.args[6]),measured[:6])
        np.testing.assert_allclose(planner.call_args.args[5]['orientation']['rotation'],transform[:3,:3])
        self.assertEqual(result['target'],TARGET);self.assertEqual(result['fixed_stroke_mm'],41)
        self.assertEqual(session.guard.check_route.call_count,2)
        self.assertEqual(session.guard.check_route.call_args_list[0].args[0][0],measured[:6])
        self.assertEqual(session.guard.check_route.call_args_list[1].args[0][-1],measured[:6])
        session.sample.assert_called_once()

    def test_separate_plan_and_move_planning_never_reuses_previous_orientation_sample(self):
        session,_=self.session()
        first=[.1]*6+[40];second=[.2]*6+[40]
        session.motor.measured_enabled_sample.side_effect=[(first,[0.]*7,[0.]*7),(second,[0.]*7,[0.]*7)]
        with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner) as planner:
            session.plan(TARGET);session.plan(TARGET)
        self.assertEqual([list(c.args[6]) for c in planner.call_args_list],[first[:6],second[:6]])
        self.assertEqual(session.motor.measured_enabled_sample.call_count,2)

    def test_move_uses_the_normal_guarded_plan_and_stream_without_exposing_matrix(self):
        session,_=self.session()
        session.enabled=True;session.paused=False;session.fault=None
        session.settings={'broad_deg_s':7};session.recover_operating_gripper=Mock()
        session.stream=Mock(return_value={'reached':True})
        with tempfile.TemporaryDirectory() as folder:
            session.stop_path=Path(folder)/'stop-left'
            with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner):
                result=session._execute(dict(operation='move',target=copy.deepcopy(TARGET),expected_stop_generation=0))
        session.stream.assert_called_once_with([[.11]*6],7)
        self.assertEqual(session.guard.check_route.call_count,2)
        self.assertEqual(result['target'],TARGET)

    def test_unavailable_moving_out_of_limits_or_guard_rejection_cannot_plan_motion(self):
        for failure in (ValueError('stale raw feedback'),ValueError('missing decoder')):
            session,_=self.session();session.motor.measured_enabled_sample.side_effect=failure
            with patch('metal_armfarm_worker.cartesian_candidate') as planner,self.assertRaises(ValueError):session.plan(TARGET)
            planner.assert_not_called()
        for actual,velocity in (([0.]*6+[40],[.03]*7),([4.]*6+[40],[0.]*7),([float('nan')]*7,[0.]*7)):
            session,_=self.session();session.motor.measured_enabled_sample.return_value=(actual,velocity,[0.]*7)
            with patch('metal_armfarm_worker.cartesian_candidate') as planner,self.assertRaises(ValueError):session.plan(TARGET)
            planner.assert_not_called()
        session,_=self.session();session.guard.check_route.side_effect=RuntimeError('collision')
        with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner),self.assertRaisesRegex(RuntimeError,'collision'):
            session.plan(TARGET)
        session.motor.target.assert_not_called()

    def test_legacy_downward_keeps_existing_sampling_and_planning_path(self):
        session,_=self.session();target=dict(TARGET,orientation=dict(mode='downward',spin_deg=0))
        with patch('metal_armfarm_worker.cartesian_candidate',side_effect=self.planner) as planner:session.plan(target)
        session.motor.measured_enabled_sample.assert_not_called()
        self.assertEqual(list(planner.call_args.args[6]),[.9]*6)

    def test_measured_enabled_sample_reuses_raw_receiver_not_sdk_positions(self):
        motor=StationArm.__new__(StationArm);motor.bus='can0';motor.sdk=Mock()
        motor.recording=SimpleNamespace(feedback_decoder=decode_reply,gripper_angles=ANGLES,provenance={'os_boot_id':BOOT})
        motor.feedback=Mock();motor.feedback.raw_snapshot.return_value=replies()
        with patch('metal_station_arm.time.time',return_value=100.):sample=motor.measured_enabled_sample()
        self.assertEqual(len(sample[0]),7)
        self.assertAlmostEqual(sample[0][0],(32768/65535*2-1)*6.28)
        motor.feedback.raw_snapshot.assert_called_once();self.assertEqual(motor.sdk.mock_calls,[])
        for raw in ({},replies()):
            if raw:raw[1]=(99.,raw[1][1])
            motor.feedback.raw_snapshot.return_value=raw
            with patch('metal_station_arm.time.time',return_value=100.),self.assertRaises(ValueError):motor.measured_enabled_sample()
        raw=replies();raw[1]=(99.99,bytes([1])+raw[1][1][1:])
        motor.feedback.raw_snapshot.return_value=raw
        with patch('metal_station_arm.time.time',return_value=100.),self.assertRaises(ValueError):motor.measured_enabled_sample()

    def test_capability_is_integer_and_rental_input_never_accepts_matrix(self):
        with tempfile.TemporaryDirectory() as folder,patch('metal_armfarm_bridge.source_hashes',return_value={}):
            result=Broker(Path(folder)).handle(dict(arm='left',operation='capabilities'))['result']
        self.assertIs(type(result['maintain_orientation_protocol']),int)
        self.assertEqual(result['maintain_orientation_protocol'],1);self.assertIn('maintain',result['orientations'])
        for orientation in ({'mode':'maintain','spin_deg':0},{'mode':'matrix','rotation':np.eye(3).tolist()}):
            with self.assertRaises(ValueError):validate_request(dict(arm='left',operation='plan',_rental={},target=dict(TARGET,orientation=orientation)))


if __name__=='__main__':unittest.main()
