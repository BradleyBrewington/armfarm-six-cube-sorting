"""Reproduce the SDK's existing two-mm endpoint tolerance without hardware."""
import ast
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


class Paused(RuntimeError):pass


def recovery_session(bias=2.,current=0.,moving=False):
    text=Path(__file__).with_name('metal_armfarm_worker.py').read_text(encoding='utf-8')
    tree=ast.parse(text);cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Session')
    cls.body=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ('recover_operating_gripper','recover_overopen_gripper')]
    ns={'math':math,'time':time,'Paused':Paused};exec(compile(ast.fix_missing_locations(ast.Module(body=[cls],type_ignores=[])),str(Path(__file__)),'exec'),ns)
    session=ns['Session']();session.stroke=81.;session.commands=[];session.feedback_lock=threading.Lock()
    session.command_lock=threading.RLock()
    def sample():return [0.]*6+[session.stroke],[.1 if moving else 0.]+[0.]*6
    def command(target):session.commands.append(target);session.stroke=target+bias
    session.sample=sample;session.command_gripper_stroke=command;session.check_stop=Mock();session.wait_gripper_still=Mock()
    def collision(stroke):
        if not math.isfinite(stroke) or stroke>82:raise RuntimeError('outside calibrated range')
        return min(stroke,80.)
    session.collision_stroke=collision
    session.motor=Mock();session.motor.sample.side_effect=lambda:(*sample(),[0.]*6+[current])
    session.current_monitor=Mock(fault=None,limits=[SimpleNamespace(instant_sdk=5.)]*7)
    session.current_monitor.command.side_effect=lambda function,*args:function(*args)
    session.gripper=Mock();session.gripper.set_opening.side_effect=lambda opening:command(opening*80)
    return session


class GripperRecoveryMarginTests(unittest.TestCase):
    def test_two_mm_tracking_error_settles_inside_eighty_on_both_recovery_paths(self):
        for startup in (False,True):
            session=recovery_session()
            if startup:session.recover_overopen_gripper(.01)
            else:self.assertTrue(session.recover_operating_gripper())
            self.assertEqual(session.stroke,80.)
            self.assertEqual(session.commands,[78.])
            session.wait_gripper_still.assert_called_once()

    def test_feedback_outside_existing_range_never_commands_recovery(self):
        session=recovery_session();session.stroke=83.
        with self.assertRaisesRegex(RuntimeError,'calibrated range'):session.recover_operating_gripper()
        self.assertEqual(session.commands,[])

    def test_moving_arm_cannot_start_recovery(self):
        session=recovery_session(moving=True)
        with self.assertRaises(Paused):session.recover_operating_gripper()
        self.assertEqual(session.commands,[])

    def test_current_guard_is_not_weakened(self):
        session=recovery_session(current=4.)
        with self.assertRaisesRegex(RuntimeError,'current limit'):session.recover_operating_gripper()
        session.wait_gripper_still.assert_not_called()

    def test_recovery_that_stays_over_eighty_still_times_out_without_retries(self):
        session=recovery_session(bias=3.);clock=[0.]
        def sleep(seconds):clock[0]+=seconds
        with patch('time.monotonic',side_effect=lambda:clock[0]),patch('time.sleep',side_effect=sleep):
            with self.assertRaisesRegex(RuntimeError,'inside 80'):session.recover_operating_gripper()
        self.assertEqual(session.commands,[78.])
        session.wait_gripper_still.assert_not_called()
