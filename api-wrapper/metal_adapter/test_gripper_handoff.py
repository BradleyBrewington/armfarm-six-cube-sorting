"""Exercise the real handoff methods with quantized feedback and no hardware."""
import ast
import math
from pathlib import Path
import time
import threading
import unittest
from unittest.mock import Mock, patch


def methods():
    tree=ast.parse(Path(__file__).with_name('metal_armfarm_worker.py').read_text(encoding='utf-8'))
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Session')
    keep={'wait_gripper_still','finish_gripper_opening'}
    cls.body=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in keep]
    namespace={'math':math,'time':time}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[cls],type_ignores=[])),str(Path(__file__)), 'exec'),namespace)
    return namespace['Session']


class Motor:
    def __init__(self, speed=2., stop_at=80., ignore_hold=False):
        self.clock=0.;self.updated=0.;self.position=1.;self.target=1.
        self.speed=speed;self.stop_at=stop_at;self.ignore_hold=ignore_hold;self.commands=[]
    def sample(self):
        delta=self.target-self.position
        step=min(abs(delta),self.speed*(self.clock-self.updated))
        self.position+=math.copysign(step,delta) if delta else 0
        self.position=min(self.position,self.stop_at);self.updated=self.clock
        # Reproduce SDK velocity reporting zero during a changing stroke.
        return [0.]*6+[math.floor(self.position+.5)],[0.]*7
    def command(self,target):
        self.sample();self.commands.append(target)
        if not (self.ignore_hold and len(self.commands)>1):self.target=target
    def sleep(self,seconds):self.clock+=seconds


class GripperHandoffTests(unittest.TestCase):
    def session(self,motor,timeout=90):
        session=methods()();session.settings={'gripper_open_timeout_s':timeout}
        session.command_lock=threading.RLock()
        session.check_stop=Mock();session.sample=motor.sample
        session.command_gripper_stroke=motor.command;session.audio=Mock()
        def bounded(stroke):
            if not math.isfinite(stroke) or not -2<=stroke<=82:raise RuntimeError('Invalid stroke')
            return min(80.,max(0.,stroke))
        session.collision_stroke=bounded
        session.gripper=Mock();session.gripper.at_opening.side_effect=lambda stroke,opening:abs(stroke-opening*80)<=2
        for context in (patch('time.monotonic',side_effect=lambda:motor.clock),
                        patch('time.sleep',side_effect=motor.sleep)):
            context.start();self.addCleanup(context.stop)
        return session

    def test_slow_opening_keeps_turn_past_old_five_second_cutoff(self):
        motor=Motor(speed=2.);session=self.session(motor)
        result=session.finish_gripper_opening(.95,76.)
        self.assertTrue(result['completed']);self.assertTrue(result['stationary_confirmed'])
        self.assertFalse(result['timed_out']);self.assertTrue(result['reached'])
        self.assertGreater(motor.clock,35)
        self.assertGreaterEqual(result['stroke_mm'],75)
        self.assertEqual(motor.commands,[76.])

    def test_zero_sdk_velocity_does_not_mask_measured_movement(self):
        motor=Motor(speed=4.);motor.target=17.;session=self.session(motor)
        session.wait_gripper_still()
        self.assertGreaterEqual(motor.clock,4.)
        self.assertGreaterEqual(motor.position,16.)

    def test_settled_fractional_target_uses_same_endpoint_tolerance_as_receipt(self):
        # Cycle16: opening .94 requested75.2 mm, settled74 mm. The SDK says
        # reached=true within2 mm; a separate1 mm gate wasted the full90 s budget.
        motor=Motor(speed=4.,stop_at=74.);session=self.session(motor)
        result=session.finish_gripper_opening(.94,75.2)
        self.assertTrue(result['reached']);self.assertTrue(result['completed'])
        self.assertTrue(result['stationary_confirmed']);self.assertFalse(result['timed_out'])
        self.assertEqual(result['stroke_mm'],74.)
        self.assertLess(motor.clock,30.)
        self.assertEqual(motor.commands,[75.2])

    def test_timeout_cancels_original_target_and_verifies_measured_hold(self):
        motor=Motor(speed=2.);session=self.session(motor,timeout=5)
        result=session.finish_gripper_opening(.95,76.)
        self.assertTrue(result['timed_out']);self.assertFalse(result['completed'])
        self.assertFalse(result['reached']);self.assertTrue(result['stationary_confirmed'])
        self.assertTrue(result['hold_requested_at_measured_stroke'])
        self.assertEqual(motor.commands,[76.,result['hold_request_stroke_mm']])
        self.assertLessEqual(abs(result['stroke_mm']-result['hold_request_stroke_mm']),1)
        self.assertGreaterEqual(motor.clock,6.)

    def test_ignored_hold_never_returns_a_safe_handoff_receipt(self):
        motor=Motor(speed=4.,ignore_hold=True);session=self.session(motor,timeout=5)
        with self.assertRaisesRegex(RuntimeError,'stationary|hold was not confirmed'):
            session.finish_gripper_opening(.95,76.)

    def test_stop_is_not_swallowed_or_retried(self):
        motor=Motor();session=self.session(motor)
        session.check_stop.side_effect=RuntimeError('stop requested')
        with self.assertRaisesRegex(RuntimeError,'stop requested'):
            session.finish_gripper_opening(.95,76.)
        self.assertEqual(motor.commands,[])
