"""Deterministic idle-only feedback grace; no hardware, SDK construction or writes."""
import io
import math
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_actuator_current_gate import actuator_limits
from metal_armfarm_worker import Session
from metal_settings import DEFAULTS
from metal_station_arm import IncompleteEnabledFeedback
from monitor.metal_can import decode_reply

BOOT='11111111-1111-4111-8111-111111111111'
ANGLES=tuple(.002+i*.01975 for i in range(81))


class StationaryFeedbackGraceTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.log=io.StringIO();p=patch('metal_armfarm_worker.sys.stderr',self.log);p.start();self.addCleanup(p.stop)

    def fixture(self):
        code=round((.4/6.28+1)*65535/2)
        raw={i:(99.99,bytes((0x10+i,0x80,0,0x7f,0xf7,0xff,25,23)))for i in range(1,8)}
        raw[7]=(99.99,bytes((0x17,code>>8,code&255,0x7f,0xf7,0xff,25,23)))
        q=[(int.from_bytes(raw[i][1][1:3],'big')/65535*2-1)*6.28 for i in range(1,8)]
        s=Session.__new__(Session);s.side='left';s.enabled=True;s.fault=None;s.state='fold';s.paused=False
        s.stop_path=self.root/'stop-left';s.gripper_target_active=False;s.motion_trace=None;s.prepared_binding=None
        s.lease=Mock();s.current_monitor=SimpleNamespace(fault=None,soft_trip=None,limits=actuator_limits('can0',DEFAULTS))
        s.limits=((-180.,180.),)*6;s.motor=Mock(bus='can0');s.motor.feedback.raw_snapshot.side_effect=lambda:dict(raw)
        s.motor.recording=SimpleNamespace(feedback_decoder=decode_reply,gripper_angles=ANGLES,
            provenance={'os_boot_id':BOOT},event=Mock())
        s.motor.sdk.GetJointErrorCode.return_value=[1]*7
        s.motor.sdk.GetJointPosition.return_value=q[:6]+[20.]
        s.motor.sdk.GetJointVelocity.return_value=[0.]*7;s.motor.sdk.GetMotorCurrent.return_value=[0.]*7
        s.sample=Mock(return_value=(q[:6]+[20.],[0.]*7))
        with patch('metal_armfarm_worker.time.time',return_value=100.),patch('metal_armfarm_worker.time.monotonic',return_value=10.):
            s.idle_sample()
        return s,raw

    def defer(self,s,*,wall=100.21,mono=10.21):
        with patch('metal_armfarm_worker.time.time',return_value=wall),patch('metal_armfarm_worker.time.monotonic',return_value=mono):
            return s.defer_idle_feedback()

    def gap(self,raw,*,wall=100.21):
        for i,(stamp,payload)in raw.items():raw[i]=(wall-.01,payload)
        raw[7]=(wall-.21,raw[7][1])

    def test_transient_idle_recovers_without_write_enable_hold_ack_or_unpause(self):
        s,raw=self.fixture();s.paused=True;self.gap(raw)
        self.assertTrue(self.defer(s));self.assertTrue(s._idle_feedback_pending)
        with patch('metal_armfarm_worker.time.time',return_value=100.21),patch('metal_armfarm_worker.time.monotonic',return_value=10.21):
            with self.assertRaises(ValueError):s.passive_park_sample()  # Only motor7 is >150 ms.
        for i,(stamp,payload)in raw.items():raw[i]=(100.3,payload)
        with patch('metal_armfarm_worker.time.time',return_value=100.31),patch('metal_armfarm_worker.time.monotonic',return_value=10.31):
            s.idle_sample()
        self.assertFalse(s._idle_feedback_pending);self.assertIsNone(s.fault);self.assertTrue(s.paused)
        self.assertIn('"phase": "entered"',self.log.getvalue());self.assertIn('"phase": "recovered"',self.log.getvalue())
        s.motor.target.assert_not_called();s.motor.enable.assert_not_called();s.motor.disable.assert_not_called()
        self.assertFalse(s.stop_path.with_suffix('.ack').exists())

    def test_partial_refresh_never_extends_deadline_since_last_full_sample(self):
        s,raw=self.fixture()
        for elapsed in (.2,.3,.49):
            self.gap(raw,wall=100.+elapsed)
            self.assertTrue(self.defer(s,wall=100.+elapsed,mono=10.+elapsed))
            self.assertEqual(s._idle_full_feedback[0],10.)
        self.gap(raw,wall=100.501)
        self.assertFalse(self.defer(s,wall=100.501,mono=10.501))
        self.assertEqual(self.log.getvalue().count('"phase": "entered"'),1)

    def test_no_prior_full_sample_or_backward_clock_cannot_enter_grace(self):
        for defect in ('no_sample','monotonic_future','wall_future'):
            s,raw=self.fixture();self.gap(raw)
            if defect=='no_sample':s._idle_full_feedback=None
            if defect=='monotonic_future':s._idle_full_feedback=(11.,s._idle_full_feedback[1])
            if defect=='wall_future':raw[7]=(100.22,raw[7][1])
            with self.subTest(defect=defect):self.assertFalse(self.defer(s))

    def test_off_mixed_fault_missing_all_stale_or_invalid_measurement_never_deferred(self):
        for defect in ('sdk_off','sdk_bool','raw_off','fault','missing','all_stale','invalid_position','invalid_current','high_current','raw_high_current','gripper_range','moved'):
            s,raw=self.fixture();self.gap(raw)
            if defect=='sdk_off':s.motor.sdk.GetJointErrorCode.return_value=[1,0,1,1,1,1,1]
            if defect=='sdk_bool':s.motor.sdk.GetJointErrorCode.return_value=[True]*7
            if defect in ('raw_off','fault'):raw[7]=(raw[7][0],bytes((7 if defect=='raw_off' else 0x87,))+raw[7][1][1:])
            if defect=='missing':raw.pop(7)
            if defect=='all_stale':
                for i,(_,payload)in raw.items():raw[i]=(100.,payload)
            if defect=='invalid_position':s.motor.sdk.GetJointPosition.return_value=[float('nan')]*7
            if defect=='invalid_current':s.motor.sdk.GetMotorCurrent.return_value=[float('nan')]*7
            if defect=='high_current':s.motor.sdk.GetMotorCurrent.return_value=[1e6]*7
            if defect=='raw_high_current':
                b=bytearray(raw[1][1]);b[4]|=15;b[5]=255;raw[1]=(raw[1][0],bytes(b))
            if defect=='gripper_range':raw[7]=(raw[7][0],bytes((0x17,0xff,0xff))+raw[7][1][3:])
            if defect=='moved':raw[1]=(raw[1][0],bytes((0x11,0x81,0))+raw[1][1][3:])
            with self.subTest(defect=defect):self.assertFalse(self.defer(s))

    def test_motion_gripper_lease_stop_and_current_faults_never_get_grace(self):
        for defect in ('moving','gripper','trace','rental','stop','current_fault','current_trip','lease'):
            s,raw=self.fixture();self.gap(raw)
            if defect=='moving':s.state='moving'
            if defect=='gripper':s.gripper_target_active=True
            if defect=='trace':s.motion_trace=object()
            if defect=='rental':s.prepared_binding=('rental',1)
            if defect=='stop':s.stop_path.touch()
            if defect=='current_fault':s.current_monitor.fault='current fault'
            if defect=='current_trip':s.current_monitor.soft_trip='current prelimit'
            if defect=='lease':s.lease.check.side_effect=RuntimeError('lease fault')
            with self.subTest(defect=defect):self.assertFalse(self.defer(s))
            s.stop_path.unlink(missing_ok=True)

    def test_recovery_after_deadline_or_displacement_is_not_automatic(self):
        for late in (False,True):
            s,raw=self.fixture();self.gap(raw);self.assertTrue(self.defer(s))
            for i,(_,payload)in raw.items():raw[i]=(100.6 if late else 100.3,payload)
            if not late:raw[1]=(100.3,bytes((0x11,0x81,0))+raw[1][1][3:])
            with patch('metal_armfarm_worker.time.time',return_value=100.61 if late else 100.31), \
                    patch('metal_armfarm_worker.time.monotonic',return_value=10.61 if late else 10.31):
                with self.assertRaises(RuntimeError):s.idle_sample()
            s.motor.target.assert_not_called()

    def test_motion_admission_still_uses_strict_sample_and_never_replays_it(self):
        s,raw=self.fixture();self.gap(raw);self.assertTrue(self.defer(s))
        s.sample=Session.sample.__get__(s);s.feedback_lock=__import__('threading').Lock()
        s.motor.sample.side_effect=IncompleteEnabledFeedback('six fresh replies')
        s.check_stop=Mock()
        with self.assertRaises(IncompleteEnabledFeedback):s.stationary_start_sample()
        s.motor.target.assert_not_called()

    def test_real_idle_dispatch_defers_only_incomplete_then_faults_hold_before_latch(self):
        s,raw=self.fixture();self.gap(raw)
        s.sample.side_effect=IncompleteEnabledFeedback('transient six replies')
        s.invalidate_preparation=Mock();s.hold=Mock();s.persist_startup_fault=Mock();s.audio=Mock()
        with patch('metal_armfarm_worker.time.time',return_value=100.21),patch('metal_armfarm_worker.time.monotonic',return_value=10.21):
            s.poll_idle()
        self.assertIsNone(s.fault);s.hold.assert_not_called();s.persist_startup_fault.assert_not_called()
        calls=[];s.hold.side_effect=lambda:calls.append('hold');s.persist_startup_fault.side_effect=lambda:calls.append('latch')
        self.gap(raw,wall=100.51)
        with patch('metal_armfarm_worker.time.time',return_value=100.51),patch('metal_armfarm_worker.time.monotonic',return_value=10.51):
            s.poll_idle()
        self.assertEqual(s.state,'fault');self.assertEqual(calls,['hold','latch'])
        s.audio.fault.assert_called_once_with()

    def test_priority_stop_during_recovery_retains_normal_hold_ack_path(self):
        from metal_armfarm_worker import Paused
        s,raw=self.fixture();self.gap(raw);self.assertTrue(self.defer(s))
        for i,(_,payload)in raw.items():raw[i]=(100.3,payload)
        s.stop_path.touch();s.check_stop=Mock(side_effect=Paused('operator Stop'))
        s.hold_and_acknowledge=Mock();s.persist_startup_fault=Mock()
        with patch('metal_armfarm_worker.time.time',return_value=100.31),patch('metal_armfarm_worker.time.monotonic',return_value=10.31):s.poll_idle()
        self.assertIsNone(s.fault);self.assertTrue(s.paused);self.assertEqual(s.state,'holding')
        s.hold_and_acknowledge.assert_called_once_with();s.persist_startup_fault.assert_not_called()


if __name__=='__main__':unittest.main()
