"""Camera floor clearance and pre-write feedback gate, without ROS or hardware."""
import ast
import contextlib
import io
import json
import math
import re
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).parent


def extracted(filename, class_name=None, names=()):
    tree = ast.parse((ROOT / filename).read_text(encoding='utf-8'))
    nodes = tree.body
    if class_name:
        cls = next(n for n in nodes if isinstance(n, ast.ClassDef) and n.name == class_name)
        cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
        nodes = [cls]
    else:
        nodes = [n for n in nodes if isinstance(n, ast.FunctionDef) and n.name in names]
    if filename == 'metal_motion_guard.py':
        exception = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CameraTableClearanceRejected')
        helper = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'check_camera_table_clearance')
        bound_exception = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'OperatingBoundRejected')
        nodes = [exception, bound_exception] + ([helper] if class_name else []) + nodes
    ns = {'np': np, 'math': math, 're': re, 'time': time, 'CAMERA_TABLE_CLEARANCE_MM': 10.,
          'check_joint_limits': lambda q: None,
          'bench': SimpleNamespace(measure=lambda *a: contextlib.nullcontext())}
    exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])), filename, 'exec'), ns)
    return ns


class CameraTableClearanceTests(unittest.TestCase):
    def setUp(self):
        self.check = extracted('metal_motion_guard.py', names=('check_camera_table_clearance',))['check_camera_table_clearance']
        self.camera = {'center_link6_m': [.04235, 0., .068], 'dimensions_m': [.06, .07, .074]}

    def check_transform(self, matrix, camera=None):
        return self.check(SimpleNamespace(link6_transform_wood=lambda q: matrix), [0.] * 6, camera or self.camera)

    def test_folded_orientation_remains_clear(self):
        self.assertAlmostEqual(self.check_transform(np.eye(4)), 31.)

    def test_positive_geometric_clearance_can_still_be_too_close(self):
        matrix = np.eye(4);matrix[2, 3] = -.025
        with self.assertRaisesRegex(ValueError, '6.0 mm.*10.0 mm'):
            self.check_transform(matrix)

    def test_downward_camera_checks_corner_not_center(self):
        matrix = np.diag([1., -1., -1., 1.]);matrix[2, 3] = .11
        # Camera center is 42 mm above wood, but its lower padded corner is only 5 mm.
        with self.assertRaisesRegex(ValueError, '5.0 mm'):
            self.check_transform(matrix)

    def test_tilted_box_matches_explicit_eight_corner_minimum(self):
        a=.7;matrix=np.eye(4);matrix[:3,:3]=[[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]];matrix[2,3]=.1
        from itertools import product
        center=np.array(self.camera['center_link6_m']);half=np.array(self.camera['dimensions_m'])/2
        corners=[matrix[:3,:3] @ (center+half*np.array(signs))+matrix[:3,3] for signs in product((-1,1),repeat=3)]
        self.assertAlmostEqual(self.check_transform(matrix),min(p[2] for p in corners)*1000)

    def test_nonfinite_geometry_fails_closed(self):
        for matrix,camera in [(np.full((4,4),np.nan),self.camera),(np.eye(4),{**self.camera,'dimensions_m':[.06,0,.074]})]:
            with self.assertRaisesRegex(ValueError,'Invalid wrist-camera'):
                self.check_transform(matrix,camera)

    def test_preflight_rejects_clearance_before_moveit_request(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state',))
        guard=ns['MotionRouteGuard']();guard.bounds=Mock()
        guard.check_camera_table=Mock(side_effect=ns['CameraTableClearanceRejected']('Wrist-camera/table clearance 5.0 mm'))
        guard.validity_request_type=Mock()
        with self.assertRaisesRegex(ValueError,'Wrist-camera/table clearance'):
            guard._check_state([0.]*6,80.)
        guard.validity_request_type.Request.assert_not_called()

    def worker_response(self, execute, camera_error_type=None, state='holding', bound_error_type=None):
        """Run the actual worker dispatch with fake I/O and a fake motor session."""
        ns=extracted('metal_armfarm_worker.py',names=('main',))
        session=SimpleNamespace(state=state,fault=None,enabled=True,paused=False,
                                execute=execute,hold=Mock(return_value=True),audio=Mock(),motor=Mock(),
                                finish_motion_trace=Mock(),invalidate_preparation=Mock())
        output=io.StringIO();input_stream=io.StringIO('{"operation":"plan"}\n')
        class ResponseCaptured(Exception):pass
        def emit(text,**kwargs):
            self.assertIs(kwargs['file'],output);output.write(text);raise ResponseCaptured()
        ns.update(Session=lambda *args:session,Path=Path,json=json,
                  sys=SimpleNamespace(argv=['worker','left','unused-stop'],stdout=SimpleNamespace(fileno=lambda:1),stderr=SimpleNamespace(fileno=lambda:2),stdin=input_stream),
                  os=SimpleNamespace(dup=lambda *args:1,dup2=lambda *args:None,fdopen=lambda *args,**kwargs:output),
                  contextlib=SimpleNamespace(redirect_stdout=lambda *args:contextlib.nullcontext()),
                  select=SimpleNamespace(select=lambda *args:([input_stream],[],[])),
                  error=lambda code,message,recoverable=True:{'ok':False,'error':{'code':code,'message':message}},print=emit)
        for name in ('RouteCollision','StaleStop','FoldRequired','JointCurrentPrelimit','Paused',
                     'ResumeRequired','PreparationUnavailable'):
            ns[name]=type(name,(Exception,),{})
        ns['CameraTableClearanceRejected']=camera_error_type or type('CameraTableClearanceRejected',(ValueError,),{})
        ns['OperatingBoundRejected']=bound_error_type or type('OperatingBoundRejected',(ValueError,),{})
        ns['subprocess']=SimpleNamespace(SubprocessError=type('SubprocessError',(Exception,),{}))
        with self.assertRaises(ResponseCaptured):ns['main']()
        return json.loads(output.getvalue()),session

    def test_real_preview_rejection_does_not_enter_worker_hold_or_fault_path(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state','check_camera_table'))
        guard=ns['MotionRouteGuard']();guard.bounds=Mock();matrix=np.eye(4);matrix[2,3]=-.025
        guard.bounds.link6_transform_wood.return_value=matrix;guard.camera_spec=self.camera
        guard.validity_request_type=Mock()
        response,session=self.worker_response(lambda request:guard._check_state([0.]*6,80.),ns['CameraTableClearanceRejected'])
        self.assertEqual(response['error']['code'],'rejected')
        self.assertIn('6.0 mm',response['error']['message'])
        self.assertEqual(session.state,'holding');self.assertIsNone(session.fault)
        session.hold.assert_not_called();session.audio.fault.assert_not_called()
        guard.validity_request_type.Request.assert_not_called()

    def test_workspace_preview_rejections_preserve_stationary_session_but_active_breach_faults(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state',))
        for message in ('Jaw-tip XY radius=550.1 mm exceeds 550.0 mm from left J1',
                        'Jaw-tip Z=-0.1 mm outside [0.0, 1000.0] mm'):
            for state in ('holding','moving'):
                with self.subTest(message=message,state=state):
                    guard=ns['MotionRouteGuard']();guard.bounds=Mock()
                    guard.bounds.check.side_effect=ValueError(message)
                    guard.validity_request_type=Mock()
                    response,session=self.worker_response(lambda request:guard._check_state([0.]*6,80.),
                        state=state,bound_error_type=ns['OperatingBoundRejected'])
                    self.assertEqual(response['error']['code'],'rejected' if state=='holding' else 'collision_state')
                    self.assertEqual(session.state,'holding' if state=='holding' else 'fault')
                    self.assertEqual(session.hold.call_count,0 if state=='holding' else 1)
                    guard.validity_request_type.Request.assert_not_called()

    def test_invalid_workspace_geometry_still_faults(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state',))
        for message in ('Expected six finite joints','Expected finite jaw-tip XYZ',
                        'Jaw-tip XY radius=nan mm exceeds 550.0 mm from left J1'):
            guard=ns['MotionRouteGuard']();guard.bounds=Mock()
            guard.bounds.check.side_effect=ValueError(message)
            response,session=self.worker_response(lambda request:guard._check_state([0.]*6,80.))
            self.assertEqual(response['error']['code'],'hardware_fault')
            self.assertEqual(session.state,'fault');session.hold.assert_called_once()
    def test_clearance_rejection_during_active_motion_still_holds_and_faults(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state','check_camera_table'))
        guard=ns['MotionRouteGuard']();guard.bounds=Mock();matrix=np.eye(4);matrix[2,3]=-.025
        guard.bounds.link6_transform_wood.return_value=matrix;guard.camera_spec=self.camera
        response,session=self.worker_response(lambda request:guard._check_state([0.]*6,80.),ns['CameraTableClearanceRejected'],state='moving')
        self.assertEqual(response['error']['code'],'collision_state')
        self.assertEqual(session.state,'fault');self.assertIsNotNone(session.fault)
        session.hold.assert_called_once()

    def test_measured_streaming_breach_still_uses_worker_hold_and_fault_path(self):
        def measured(request):raise RuntimeError('Measured camera/table clearance breach')
        response,session=self.worker_response(measured)
        self.assertEqual(response['error']['code'],'hardware_fault')
        self.assertEqual(session.state,'fault');self.assertIn('Measured',session.fault)
        session.hold.assert_called_once();session.audio.fault.assert_called_once()

    def test_invalid_clearance_geometry_remains_a_worker_fault(self):
        ns=extracted('metal_motion_guard.py','MotionRouteGuard',('_check_state','check_camera_table'))
        guard=ns['MotionRouteGuard']();guard.bounds=Mock()
        guard.bounds.link6_transform_wood.return_value=np.full((4,4),np.nan)
        guard.camera_spec=self.camera
        response,session=self.worker_response(lambda request:guard._check_state([0.]*6,80.))
        self.assertEqual(response['error']['code'],'hardware_fault')
        self.assertEqual(session.state,'fault');session.hold.assert_called_once()

    def test_measured_clearance_rejects_before_next_streamed_target(self):
        Session=extracted('metal_armfarm_worker.py','Session',('stream',))['Session']
        session=Session();session.sample=Mock(return_value=([0.]*6+[80.],[0.]*7));session.state='holding'
        session.guard=Mock();session.guard.check_camera_table.side_effect=ValueError('camera too close')
        session.collision_stroke=lambda value:value;session.audio=Mock();session.motor=Mock();session.write=Mock()
        with patch('time.sleep'),self.assertRaisesRegex(RuntimeError,'Measured camera too close'):
            session.stream([[.01]*6],10.)
        session.guard.check_route.assert_called()
        session.guard.check_camera_table.assert_called_once_with([0.]*6)
        session.write.assert_not_called()


if __name__ == '__main__':
    unittest.main()
