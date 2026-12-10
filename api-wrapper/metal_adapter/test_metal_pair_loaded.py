import copy
import math
from pathlib import Path
from types import SimpleNamespace as N
import unittest
from unittest.mock import Mock, patch
from contextlib import nullcontext

import numpy as np

from metal_pair_payload import (validate_payload, inflated_dimensions, require_registered_load,
    verify_payload_scene, fixture_boxes, check_payload_route)
from metal_pair_barrier import check_start, prepare_member
from metal_pair_coordinator import CheckedPath
from metal_pair_clearance import Sweep


def payload():
    return dict(kind='registered_box',registration_id='evidence/grasp-registration.json',
                center_link6_m=[.12,0.,0.],dimensions_m=[.06,.06,.06],uncertainty_m=.005)


def pose(x=0.,y=0.,z=0.):
    return N(position=N(x=x,y=y,z=z),orientation=N(x=0.,y=0.,z=0.,w=1.))


def fixture(name='wood_table'):
    return N(header=N(frame_id='base_link'),primitives=[N(type=1,dimensions=[1.,1.,.02])],
             primitive_poses=[pose(z=-.01)],meshes=[],mesh_poses=[],planes=[],plane_poses=[])


class LoadedPairTests(unittest.TestCase):
    def test_payloadless_possible_load_cannot_downgrade_to_empty_pair(self):
        for state in ('holding','parked'):
            with self.subTest(state=state), self.assertRaises(ValueError):
                require_registered_load(dict(start_state=state,fixed_stroke_mm=60.))
        require_registered_load(dict(start_state='parked',fixed_stroke_mm=79.))
        require_registered_load(dict(start_state='holding',fixed_stroke_mm=79.,gripper_stroke_bounds_mm=[78.,80.]))
        with self.assertRaises(ValueError):
            require_registered_load(dict(start_state='holding',fixed_stroke_mm=78.,gripper_stroke_bounds_mm=[77.,79.]))

    def test_payload_registration_cannot_enable_parked_contact_exemptions(self):
        with self.assertRaises(ValueError):
            require_registered_load(dict(start_state='parked',fixed_stroke_mm=60.,payload=payload()))
        require_registered_load(dict(start_state='holding',fixed_stroke_mm=60.,payload=payload()))

    def test_invalid_registration_and_understated_cube_geometry_rejected(self):
        for change in ({'registration_id':''},{'center_link6_m':[0,0,math.nan]},
                       {'dimensions_m':[.059,.06,.06]},{'uncertainty_m':0.},
                       {'kind':'assumed_empty'},{'extra':True}):
            value=payload();value.update(change)
            with self.subTest(change=change),self.assertRaises(ValueError):validate_payload(value)
        np.testing.assert_allclose(inflated_dimensions(payload()),[.07]*3)

    def test_loaded_stroke_envelope_matches_feedback_without_changing_targets(self):
        path=CheckedPath([[0.]*6,[.1]*6],[.01]*6,60.,[59.,61.])
        for stroke in (59.,60.,61.):path.check([.05]*6,stroke)
        for stroke in (58.99,61.01,math.nan):
            with self.assertRaises(ValueError):path.check([.05]*6,stroke)
        with self.assertRaises(ValueError):CheckedPath([[0.]*6,[.1]*6],[.01]*6,60.,[58.,62.])

    def test_barrier_requires_stationary_gripper_as_well_as_arm(self):
        for axis in range(7):
            velocities=[0.]*7;velocities[axis]=.03
            with self.subTest(axis=axis),self.assertRaises(ValueError):
                check_start(([0.]*6+[60.],velocities),[0.]*6,60.,[59.,61.])

    def test_holding_start_never_uses_fold_exemption(self):
        member=dict(start_state='holding',start_rad=[.2]*6,fixed_stroke_mm=79.,
                    gripper_stroke_bounds_mm=[78.,80.])
        guard=Mock()
        prepare_member('left',dict(member=member,route=[[.3]*6],stage_id='s',preview_sha256='d'),
                       lambda:([.2]*6+[79.],[0.]*7),guard)
        self.assertTrue(all(c.kwargs['fold_release_origin'] is None for c in guard.check_route.call_args_list))
        self.assertEqual(guard.check_route.call_args.kwargs['gripper_stroke_bounds_mm'],[78.,80.])

    def test_fixture_bounds_preserve_table_and_reject_unknown_frames(self):
        obj=fixture()
        boxes=fixture_boxes({'wood_table':obj},np.eye(4),'peer_left')
        self.assertEqual(len(boxes),1)
        np.testing.assert_allclose(boxes[0][1],[-.5,-.5,-.02])
        np.testing.assert_allclose(boxes[0][2],[.5,.5,0.])
        obj.header.frame_id='unknown'
        with self.assertRaises(ValueError):fixture_boxes({'wood_table':obj},np.eye(4),'peer_left')

    def test_payload_tracking_sweep_blocks_table_and_own_camera(self):
        guard=N(verify_scene=Mock(),_pair_payload=('pair_payload_left',payload()),
                _pair_payload_world={'wood_table':fixture()},bounds=N(arm='left',wood_t_base=np.eye(4)),
                frame_path=Path('unused'),peer_object='peer_right')
        member=dict(payload=payload(),start_state='holding',start_rad=[0.]*6,
                    fixed_stroke_mm=60.,gripper_stroke_bounds_mm=[59.,61.],
                    joint_margin_rad=[.08]*6,linear_margin_m=.005)
        for sweep,pattern in (
                (Sweep(('held_registered_box',),np.array([[0.,0.,-.001]]),np.array([[.1,.1,.1]])),'fixture'),
                (Sweep(('held_registered_box','wrist_camera'),
                       np.array([[0.,0.,.1],[.05,.05,.15]]),np.array([[.1,.1,.2],[.15,.15,.25]])),'own wrist_camera')):
            with patch('metal_pair_clearance.ArmSweep'),patch('metal_pair_clearance.path_sweeps',return_value=[sweep]):
                with self.assertRaisesRegex(ValueError,pattern):check_payload_route(guard,member,[[0.]*6,[.1]*6])

    def test_payload_scene_requires_exact_registration_and_touch_links(self):
        value=payload();guard=N(_pair_payload=('pair_payload_left',value))
        shape=N(header=N(frame_id='link6'),primitives=[N(type=1,dimensions=[.07]*3)],
                primitive_poses=[pose(x=.12)],meshes=[],mesh_poses=[],planes=[],plane_poses=[])
        body=N(link_name='link6',touch_links=['link6','link7','link8'],object=shape)
        verify_payload_scene(guard,{}, {'pair_payload_left':body})
        body.touch_links.append('wood_table')
        with self.assertRaises(RuntimeError):verify_payload_scene(guard,{}, {'pair_payload_left':body})
        guard._pair_payload=None
        with self.assertRaises(RuntimeError):verify_payload_scene(guard,{}, {'pair_payload_left':body})

    def test_runtime_repreparation_with_json_start_and_tuple_path_uses_real_route_validation(self):
        from metal_armfarm_worker import Session
        from metal_motion_guard import MotionRouteGuard
        # Stage members arrive over JSON as lists; CheckedPath deliberately stores
        # immutable tuples. Keep this real shape boundary in the execution test.
        member=dict(start_state='parked',start_rad=[0.]*6,fixed_stroke_mm=79.,
                    joint_margin_rad=[.08]*6,linear_margin_m=.005)
        path=CheckedPath([[0.]*6,[.1]*6],member['joint_margin_rad'],79.)
        guard=MotionRouteGuard.__new__(MotionRouteGuard)
        guard.max_step_rad=.05
        guard.verify_scene=Mock()
        guard._check_state=Mock(return_value=False)
        worker=N(side='left',state='fold',sample=lambda:([0.]*6+[79.],[0.]*7),
                 guard=guard,lease=Mock(),motor=Mock())
        identity=dict(arm='left',stage_id='stage',preview_sha256='d'*64)
        with patch('metal_armfarm_worker.receive_worker_command',side_effect=['prepare',ValueError('stop before start')]), \
             patch('metal_armfarm_worker.transmit'):
            with self.assertRaisesRegex(ValueError,'stop before start'):
                Session.run_pair_stage(worker,Mock(),identity,path,path,Mock(),1.,
                                       'parked',None,member)
        self.assertGreater(guard._check_state.call_count,0)
        worker.lease.begin_pair_motion.assert_not_called()
        self.assertEqual(worker.motor.mock_calls,[])

    def test_runtime_repreparation_preserves_complete_screened_payload_member(self):
        from metal_armfarm_worker import Session
        member=dict(start_state='holding',start_rad=[0.]*6,fixed_stroke_mm=60.,
                    gripper_stroke_bounds_mm=[59.,61.],payload=payload(),
                    joint_margin_rad=[.08]*6,linear_margin_m=.011)
        path=CheckedPath([[0.]*6,[.1]*6],member['joint_margin_rad'],60.,[59.,61.])
        worker=N(side='left',state='holding',sample=lambda:([0.]*6+[60.],[0.]*7),
                 guard=Mock(),lease=Mock(),motor=Mock())
        identity=dict(arm='left',stage_id='stage',preview_sha256='d'*64)
        permission=Mock()
        with patch('metal_armfarm_worker.receive_worker_command',side_effect=['prepare',ValueError('stop before start')]), \
             patch('metal_armfarm_worker.transmit'), \
             patch('metal_pair_barrier.payload_scope',return_value=nullcontext()), \
             patch('metal_pair_barrier.check_payload_route') as screen:
            with self.assertRaisesRegex(ValueError,'stop before start'):
                Session.run_pair_stage(worker,Mock(),identity,path,path,permission,1.,
                                       'holding',member['payload'],member)
        self.assertIs(screen.call_args.args[1],member)
        self.assertEqual(screen.call_args.args[1]['linear_margin_m'],.011)
        worker.lease.begin_pair_motion.assert_not_called()
        self.assertEqual(worker.motor.mock_calls,[])

    def test_worker_holding_sample_is_truthful_and_contains_no_motor_write(self):
        from metal_armfarm_worker import Session
        worker=N(enabled=True,paused=False,state='holding',check_stop=Mock(),
                 sample=Mock(return_value=([.3]*6+[60.],[0.]*7)),motor=Mock())
        got=Session.pair_start_sample(worker)
        self.assertEqual(got['start_state'],'holding')
        self.assertEqual(got['gripper_stroke_bounds_mm'],[59.,61.])
        worker.motor.assert_not_called()
        with self.assertRaises(ValueError):Session.pair_start_sample(worker,parked_only=True)
        worker.state='moving'
        with self.assertRaises(ValueError):Session.pair_start_sample(worker)


if __name__ == '__main__':
    unittest.main()
