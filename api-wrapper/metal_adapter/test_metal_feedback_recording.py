"""Offline received-frame qualification; no sockets, SDK, camera or hardware."""
import math
import hashlib
import json
from pathlib import Path
import socket
import struct
import threading
import tempfile
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace

from metal_station_arm import MotorFeedback,StationArm
from metal_peer_state import FRAME
from metal_session_recording import (MetalSessionRecorder,normalize_motor_feedback,
                                     installed_source_revision,feedback_source_hashes)
from monitor.metal_can import decode_reply


BOOT='11111111-1111-4111-8111-111111111111'
ANGLES=tuple(i*.02 for i in range(81))


def replies():
    # Position near zero, velocity near zero, healthy enabled motor replies.
    return {i:(99.99,bytes((0x10+i,0x80,0,0x80,0,0,25,26))) for i in range(1,8)}


class FeedbackRecordingTests(unittest.TestCase):
    def normalized(self,raw=None,**kwargs):
        return normalize_motor_feedback('can0',replies() if raw is None else raw,ANGLES,decode_reply,BOOT,
                                        now=kwargs.get('now',100.),monotonic=1000.)

    def receiver(self):
        receiver=MotorFeedback.__new__(MotorFeedback)
        receiver.lock=threading.Lock();receiver.last={};receiver.raw={}
        return receiver

    def test_existing_receiver_retains_immutable_individually_timestamped_frames(self):
        receiver=self.receiver();raw=replies()
        for motor,(_,data) in raw.items():
            receiver._record_frame(FRAME.pack(0x10+motor,8,data),
                [(socket.SOL_SOCKET,35,struct.pack('@ll',99,990000000))])
        self.assertEqual(receiver.raw_snapshot(),raw)
        snapshot=receiver.raw_snapshot();snapshot.clear()
        self.assertEqual(receiver.raw_snapshot(),raw)
        with patch('metal_station_arm.time.time',return_value=100.):
            self.assertEqual(receiver.snapshot(),([1]*7,99.99))

    def test_truncated_wrong_identity_or_unstamped_frames_never_refresh_receiver(self):
        receiver=self.receiver();frame=FRAME.pack(0x11,8,replies()[1][1])
        stamp=[(socket.SOL_SOCKET,35,struct.pack('@ll',99,990000000))]
        for data,controls,flags in ((frame,stamp,socket.MSG_CTRUNC),(frame,stamp,socket.MSG_TRUNC),
                (frame[:-1],stamp,0),(frame,[],0),(frame,stamp*2,0),
                (frame,[(socket.SOL_SOCKET,35,b'short')],0),
                (FRAME.pack(0x12,8,replies()[1][1]),stamp,0),
                (FRAME.pack(0x11|socket.CAN_EFF_FLAG,8,replies()[1][1]),stamp,0)):
            receiver._record_frame(data,controls,flags)
        self.assertEqual(receiver.raw_snapshot(),{});self.assertEqual(receiver.last,{})

    def test_normalization_uses_exact_raw_motor_frames_and_oldest_timestamp(self):
        raw=replies();raw[3]=(99.9,raw[3][1])
        sample=self.normalized(raw)
        self.assertEqual(sample['sample_unix_time_second'],99.9)
        self.assertEqual(sample['boot_id'],BOOT)
        self.assertEqual(sample['source'],'native_motor_feedback')
        self.assertEqual(len(sample['motors']),7)
        for motor in sample['motors']:
            self.assertEqual(motor['raw_reply_hex'],raw[motor['id']][1].hex())
            self.assertEqual(motor['received_unix_time_second'],raw[motor['id']][0])
            self.assertTrue(math.isfinite(motor['position_rad']))
        self.assertEqual(sample['joints_rad'],[m['position_rad'] for m in sample['motors'][:6]])
        self.assertEqual(sample['gripper']['position_rad'],sample['motors'][6]['position_rad'])
        self.assertEqual(sample['gripper']['velocity_rad_s'],sample['motors'][6]['velocity_rad_s'])

    def test_other_fresh_motors_cannot_hide_missing_stale_future_or_faulted_motor(self):
        for defect in ('missing','stale','future','fault','mixed','mismatch','nonfinite'):
            with self.subTest(defect=defect):
                raw=replies();timestamp,data=raw[4]
                if defect=='missing':del raw[4]
                elif defect=='stale':raw[4]=(99.8,data)
                elif defect=='future':raw[4]=(100.001,data)
                elif defect=='nonfinite':raw[4]=(float('nan'),data)
                else:
                    value=bytearray(data)
                    value[0]=dict(fault=0x84,mixed=0x04,mismatch=0x15)[defect]
                    raw[4]=(timestamp,bytes(value))
                with self.assertRaises(ValueError):self.normalized(raw)

    def test_raw_calibrated_gripper_overopen_bounds_and_boot_are_enforced(self):
        raw=replies();value=bytearray(raw[7][1]);value[1:3]=b'\xff\xff';raw[7]=(99.99,bytes(value))
        with self.assertRaises(ValueError):self.normalized(raw)
        with self.assertRaises(ValueError):
            normalize_motor_feedback('can0',replies(),ANGLES,decode_reply,'invalid',now=100.,monotonic=1000.)

    def recorder(self,provider):
        recorder=MetalSessionRecorder.__new__(MetalSessionRecorder)
        recorder.bus='can0';recorder.profile='test';recorder.id='recording-fixture'
        recorder.sample_period_s=.02
        recorder.stop_event=threading.Event();recorder.lock=threading.RLock()
        recorder.stage='holding';recorder.last_command=None;recorder.error=None
        recorder._flush_arm_targets=Mock(return_value=True)
        recorder.feedback_provider=provider;recorder.feedback_decoder=decode_reply;recorder.gripper_angles=ANGLES
        recorder.provenance=dict(worker_pid=123,os_boot_id=BOOT,recording_session_id=recorder.id,
                                 adapter_source_sha256={'worker':'a'*64},feedback_source_sha256={'decoder':'b'*64},
                                 source_revision='c'*40)
        recorder.arm=Mock()
        for name in ('GetJointPosition','GetJointVelocity','GetJointEffort','GetMotorCurrent','GetRotorTemperature'):
            getattr(recorder.arm,name).return_value=[0.]*7
        recorder.arm.GetJointErrorCode.return_value=[1]*7
        recorder.evidence=Mock()
        recorder.evidence.telemetry.side_effect=lambda row:recorder.stop_event.set()
        return recorder

    def test_recorder_publishes_existing_receiver_provenance_without_querying(self):
        provider=Mock(return_value=replies());recorder=self.recorder(provider)
        with patch('metal_session_recording.time.time',return_value=100.), \
                patch('metal_session_recording.time.monotonic',return_value=1000.), \
                patch('pathlib.Path.read_text',return_value='10'):
            recorder._sample_loop()
        provider.assert_called_once_with()
        row=recorder.evidence.telemetry.call_args.args[0]
        self.assertEqual(row['worker_pid'],123)
        self.assertEqual(row['adapter_source_sha256'],recorder.provenance['adapter_source_sha256'])
        self.assertEqual(row['motor_feedback'],self.normalized())

    def test_valid_sdk_cache_does_not_replace_missing_qualified_motor_sample(self):
        recorder=self.recorder(lambda:{})
        with patch('metal_session_recording.time.time',return_value=100.), \
                patch('metal_session_recording.time.monotonic',return_value=1000.), \
                patch('pathlib.Path.read_text',return_value='10'):
            recorder._sample_loop()
        row=recorder.evidence.telemetry.call_args.args[0]
        self.assertIsNone(row['motor_feedback'])
        self.assertEqual(row['motor_status'],[1]*7)

    def test_sdk_getter_failure_does_not_discard_received_raw_or_qualified_can_data(self):
        provider=Mock(return_value=replies());recorder=self.recorder(provider)
        recorder.arm.GetJointPosition.side_effect=RuntimeError('/private/sdk/path')
        with patch('metal_session_recording.time.time',return_value=100.), \
                patch('metal_session_recording.time.monotonic',return_value=1000.), \
                patch('pathlib.Path.read_text',side_effect=OSError('rx counter unavailable')):
            recorder._sample_loop()
        row=recorder.evidence.telemetry.call_args.args[0]
        self.assertEqual(len(row['motor_feedback_raw']),7)
        self.assertEqual(row['motor_feedback'],self.normalized())
        self.assertIsNone(row['joint_position_radian'])
        self.assertEqual(row['motor_status'],[1]*7)
        self.assertFalse(row['sdk_cache_available'])
        self.assertIn('GetJointPosition',row['sdk_cache_error_detail'])
        self.assertIsNone(row['can_rx_packets'])
        provider.assert_called_once_with()

    def test_fault_partial_and_stale_raw_replies_remain_diagnostic_when_normalization_fails(self):
        for defect in ('partial','fault','stale'):
            raw=replies()
            if defect=='partial':raw.pop(7)
            elif defect=='fault':
                value=bytearray(raw[1][1]);value[0]=0x81;raw[1]=(99.99,bytes(value))
            else:raw[1]=(98.,raw[1][1])
            recorder=self.recorder(lambda:raw)
            with patch('metal_session_recording.time.time',return_value=100.), \
                    patch('metal_session_recording.time.monotonic',return_value=1000.), \
                    patch('pathlib.Path.read_text',return_value='10'):
                recorder._sample_loop()
            row=recorder.evidence.telemetry.call_args.args[0]
            self.assertEqual(len(row['motor_feedback_raw']),len(raw))
            self.assertIsNone(row['motor_feedback'])
            self.assertTrue(row['sdk_cache_available'])

    def test_nonfinite_sdk_cache_is_unavailable_without_poisoning_recorded_json(self):
        recorder=self.recorder(replies)
        recorder.arm.GetMotorCurrent.return_value=[float('nan')]*7
        with patch('metal_session_recording.time.time',return_value=100.), \
                patch('metal_session_recording.time.monotonic',return_value=1000.), \
                patch('pathlib.Path.read_text',return_value='10'):
            recorder._sample_loop()
        row=recorder.evidence.telemetry.call_args.args[0]
        self.assertIsNone(row['motor_current_sdk'])
        self.assertFalse(row['sdk_cache_available'])
        self.assertIsNotNone(row['motor_feedback'])
        json.dumps(row,allow_nan=False)

    def test_invalid_raw_timestamp_is_retained_privately_without_nonfinite_recording_json(self):
        raw=replies();raw[1]=(float('nan'),raw[1][1])
        recorder=self.recorder(lambda:raw)
        with patch('metal_session_recording.time.time',return_value=100.), \
                patch('metal_session_recording.time.monotonic',return_value=1000.):
            row=recorder._sample_row(None,False)
        self.assertEqual(row['motor_feedback_raw_invalid'][0]['received_timestamp_repr'],'nan')
        self.assertEqual(len(row['motor_feedback_raw']),6)
        self.assertIsNone(row['motor_feedback'])
        json.dumps(row,allow_nan=False)

    def test_worker_constructor_preserves_left_owner_evidence_and_adds_fixed_right_capture(self):
        sdk=Mock();module=SimpleNamespace(ControlMode=SimpleNamespace(NRT_JOINT_POSITION='position'),
                                        MetalSDKInterface=Mock(return_value=sdk))
        for side,expected in (('left',['overhead','wrist_left','wrist_right']),('right',['overhead','wrist_right'])):
            with patch.dict('sys.modules',{'metal_sdk':module}), \
                    patch('metal_station_arm.sdk_gripper_angles',return_value=ANGLES), \
                    patch.object(StationArm,'disabled_pose',return_value=(0.,)*7), \
                    patch('metal_session_recording.installed_source_revision',side_effect=FileNotFoundError), \
                    patch('metal_station_arm.MotorFeedback'), \
                    patch('metal_session_recording.MetalSessionRecorder') as recorder:
                StationArm(side)
                cameras=recorder.call_args.kwargs['cameras']
                self.assertEqual([camera['id'] for camera in cameras],expected)
                self.assertTrue(all(camera['url'].startswith('http://127.0.0.1:808') for camera in cameras))

    def test_recording_metadata_and_rows_share_explicit_process_and_source_identity(self):
        with tempfile.TemporaryDirectory() as root,patch('metal_session_recording.Path.read_text',return_value=BOOT), \
                patch('metal_session_recording.worker_starttime',return_value='1234'), \
                patch('metal_session_recording.threading.Thread'),patch('metal_session_recording.Evidence') as evidence:
            recorder=MetalSessionRecorder(Mock(),'can0',root=root,cameras=(),source_revision='c'*40,
                adapter_source_sha256={'worker':'a'*64},feedback_source_sha256={'decoder':'b'*64})
            stack=evidence.call_args.args[2]
            self.assertEqual(stack['source_revision'],'c'*40)
            self.assertEqual(stack['recording_session_id'],recorder.id)
            for key,value in recorder.provenance.items():self.assertEqual(stack[key],value)

    def test_fixed_installed_source_and_decoder_calibration_hashes_match_owner_receipt(self):
        with tempfile.TemporaryDirectory() as temp:
            home=Path(temp)/'home';root=home/'armfarm/releases/3'
            adapter=root/'metal-runtime/adapter';adapter.mkdir(parents=True)
            (root/'.emma-release').mkdir();(root/'monitor').mkdir()
            receipt=home/'armfarm/updates/installed.json';receipt.parent.mkdir()
            header=home/'metal-python-ros/metal_sdk/native/can_manager.h';header.parent.mkdir(parents=True)
            header.write_bytes(b'calibration\r\n');(root/'monitor/metal_can.py').write_bytes(b'decoder\r\n')
            (root/'.emma-release/release.json').write_text(json.dumps(dict(source='c'*40,number=3)))
            receipt.write_text(json.dumps(dict(source='c'*40,number=3,path=str(root))))
            with patch('metal_session_recording.__file__',str(adapter/'metal_session_recording.py')), \
                    patch('metal_session_recording.Path.home',return_value=home):
                self.assertEqual(installed_source_revision(),'c'*40)
                self.assertEqual(feedback_source_hashes(),dict(decoder=hashlib.sha256(b'decoder\n').hexdigest(),
                    sdk_header=hashlib.sha256(b'calibration\r\n').hexdigest()))
                for defect in (dict(source='d'*40,number=3,path=str(root)),
                               dict(source='c'*40,number=2,path=str(root)),
                               dict(source='c'*40,number=3,path=str(home))):
                    receipt.write_text(json.dumps(defect))
                    with self.assertRaises(ValueError):installed_source_revision()

    def test_legacy_development_worker_remains_usable_without_installed_provenance(self):
        sdk=Mock();module=SimpleNamespace(ControlMode=SimpleNamespace(NRT_JOINT_POSITION='position'),
                                        MetalSDKInterface=Mock(return_value=sdk))
        with patch.dict('sys.modules',{'metal_sdk':module}), \
                patch('metal_station_arm.sdk_gripper_angles',return_value=ANGLES), \
                patch.object(StationArm,'disabled_pose',return_value=(0.,)*7), \
                patch('metal_session_recording.installed_source_revision',side_effect=FileNotFoundError), \
                patch('metal_station_arm.MotorFeedback') as feedback, \
                patch('metal_session_recording.MetalSessionRecorder') as recorder:
            arm=StationArm('left')
            self.assertIs(arm.sdk,sdk)
            sdk.Init.assert_called_once_with()
            feedback.assert_called_once_with('can0')
            self.assertIsNone(recorder.call_args.kwargs['feedback_provider'])
            self.assertNotIn('source_revision',recorder.call_args.kwargs)

    def test_recording_startup_failure_closes_existing_passive_receiver(self):
        sdk=Mock();module=SimpleNamespace(ControlMode=SimpleNamespace(NRT_JOINT_POSITION='position'),
                                        MetalSDKInterface=Mock(return_value=sdk))
        with patch.dict('sys.modules',{'metal_sdk':module}), \
                patch('metal_station_arm.sdk_gripper_angles',return_value=ANGLES), \
                patch.object(StationArm,'disabled_pose',return_value=(0.,)*7), \
                patch('metal_session_recording.installed_source_revision',side_effect=FileNotFoundError), \
                patch('metal_station_arm.MotorFeedback') as feedback, \
                patch('metal_session_recording.MetalSessionRecorder',side_effect=OSError('fixture disk full')):
            with self.assertRaises(OSError):StationArm('left')
            feedback.return_value.close.assert_called_once_with()


if __name__=='__main__':unittest.main()
