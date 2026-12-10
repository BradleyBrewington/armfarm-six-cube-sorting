"""Controller-only fakes: no SDK, CAN, ROS, broker or hardware commands."""
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_worker import Session
from normalized_gripper import MetalStrokeGripper


class GripperTimeoutTests(unittest.TestCase):
    def run_close(self, motor, target, timeout=90, guard_delay=0):
        clock = motor.clock
        with tempfile.TemporaryDirectory() as temporary, patch(
                'metal_armfarm_worker.load_session_settings', return_value=(
                    'test', {'gripper_close_timeout_s':timeout,'gripper_step_settle_s':8})):
            session = Session('left',Path(temporary)/'stop')
            session.motor = motor
            session.gripper = MetalStrokeGripper(motor)
            session.lease = Mock(fault=None)
            session.lease.command.side_effect = lambda call,*args:call(*args)
            session.current_monitor = Mock(fault=None,soft_trip=None,limits=[
                SimpleNamespace(sdk_per_phase_amp=1,instant_a=5)]*7)
            session.current_monitor.command.side_effect = lambda call,*args:call(*args)
            session.guard = Mock()
            session.guard.check_gripper_sweep.side_effect = lambda *args: sleep(guard_delay)
            session.limits = [(-180,180)]*6
            def sleep(seconds):
                clock[0] += seconds
            with patch('metal_armfarm_worker.time.monotonic',side_effect=lambda:clock[0]), \
                    patch('metal_armfarm_worker.time.sleep',side_effect=sleep):
                result = session.close_gripper_to_contact(target)
            self.assertIsNone(session.fault)
            return result

    def test_slow_progress_does_not_reset_the_overall_budget(self):
        class Motor:
            def __init__(self):
                self.clock=[0.];self.stroke=80.;self.target=80.;self.changed=0.;self.commands=[]
            def sample(self):
                if self.target<self.stroke and self.clock[0]-self.changed>=7:
                    self.stroke=self.target
                return [0.]*6+[self.stroke],[0.]*7,[0.]*6+[.6]
            def SetGripperStroke(self,stroke,speed):
                self.target=math.floor(stroke+.5);self.changed=self.clock[0]
                self.commands.append((self.target,speed))
        motor=Motor()
        result=self.run_close(motor,10,timeout=90)
        self.assertTrue(result['timed_out'])
        self.assertFalse(result['completed'])
        self.assertFalse(result['reached'])
        self.assertLessEqual(motor.clock[0],90.06)
        self.assertGreater(result['stroke_mm'],10)
        self.assertEqual(motor.commands[-1],(result['stroke_mm'],1))
        self.assertTrue(result['hold_requested_at_measured_stroke'])

    def test_pinned_low_load_is_held_when_budget_expires_inside_settle_wait(self):
        class Motor:
            def __init__(self):self.clock=[0.];self.commands=[]
            def sample(self):return [0.]*6+[60.],[0.]*7,[0.]*6+[.6]
            def SetGripperStroke(self,stroke,speed):self.commands.append((stroke,speed))
        motor=Motor();result=self.run_close(motor,57,timeout=5)
        self.assertTrue(result['timed_out'])
        self.assertFalse(result['completed'])
        self.assertNotIn('contact_hold',result)
        self.assertEqual(motor.commands,[(59.,1),(60.,1)])
        self.assertLessEqual(motor.clock[0],5.06)

    def test_loaded_object_can_hold_above_requested_57_endpoint(self):
        class Motor:
            def __init__(self):self.clock=[0.];self.stroke=80.;self.target=80.;self.commands=[]
            def sample(self):
                self.stroke=max(60.,self.target)
                current=.1 if self.target>=60 else (60-self.target)*.7
                return [0.]*6+[self.stroke],[0.]*7,[0.]*6+[current]
            def SetGripperStroke(self,stroke,speed):
                self.target=math.floor(stroke+.5);self.commands.append((self.target,speed))
        motor=Motor();result=self.run_close(motor,57)
        self.assertTrue(result['completed'])
        self.assertTrue(result['contact_hold'])
        self.assertFalse(result['reached'])
        self.assertFalse(result.get('timed_out',False))
        self.assertEqual(result['stroke_mm'],60)
        self.assertEqual(motor.commands[-1],(57,1))
        self.assertGreaterEqual(result['current_a'],2)
        self.assertLess(motor.clock[0],90)

    def test_expired_guard_check_never_submits_a_new_inward_target(self):
        class Motor:
            def __init__(self):self.clock=[0.];self.commands=[]
            def sample(self):return [0.]*6+[80.],[0.]*7,[0.]*7
            def SetGripperStroke(self,stroke,speed):self.commands.append((stroke,speed))
        motor=Motor();result=self.run_close(motor,57,timeout=5,guard_delay=6)
        self.assertTrue(result['timed_out'])
        self.assertEqual(motor.commands,[(80.,1)])

    def test_free_air_progress_also_has_a_single_total_budget(self):
        class Motor:
            def __init__(self):self.clock=[0.];self.stroke=80.;self.target=80.;self.tick=0;self.commands=[]
            def sample(self):
                tick=int(self.clock[0])
                if tick>self.tick and self.target<self.stroke:
                    self.stroke=max(self.target,self.stroke-1)
                self.tick=tick
                return [0.]*6+[self.stroke],[0.]*7,[0.]*6+[.1]
            def SetGripperStroke(self,stroke,speed):self.target=stroke;self.commands.append((stroke,speed))
        motor=Motor();result=self.run_close(motor,10,timeout=5)
        self.assertTrue(result['timed_out'])
        self.assertFalse(result['completed'])
        self.assertEqual(motor.commands[0],(10,5))
        self.assertEqual(motor.commands[-1],(result['stroke_mm'],1))
        self.assertLessEqual(motor.clock[0],5.06)

    def test_timeout_does_not_bypass_existing_soft_current_relief(self):
        class Motor:
            def __init__(self):self.clock=[0.];self.target=60.;self.commands=[]
            def sample(self):
                self.clock[0]+=3
                return [0.]*6+[self.target],[0.]*7,[0.]*6+[3.5 if self.target<=60 else 1.]
            def SetGripperStroke(self,stroke,speed):self.target=stroke;self.commands.append((stroke,speed))
        motor=Motor();result=self.run_close(motor,57,timeout=5)
        self.assertTrue(result['completed'])
        self.assertTrue(result['current_limited'])
        self.assertEqual(motor.commands,[(61.,1)])
        self.assertLess(result['current_a'],result['soft_limit_a'])


if __name__=='__main__':
    unittest.main()
