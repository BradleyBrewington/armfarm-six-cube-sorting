"""Software-only prepared jaw-start protocol tests. No SDK or hardware access."""
import contextlib
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from metal_armfarm_bridge import Broker
from metal_armfarm_worker import Session
from metal_actuator_current_gate import JointCurrentPrelimit
from metal_gripper_pair import GripperPath, run_gripper_worker
from metal_pair_coordinator import coordinate


class PreparedJawProtocol(unittest.TestCase):
    def session(self, side, root, writes, delay=0, no_op=False, fail=False):
        session=Mock()
        session.side=side;session.enabled=True;session.paused=False;session.state='holding'
        session.stop_path=Path(root)/side
        session.command_lock=threading.RLock()
        session.gripper_pair_gate=None
        stroke=[40. if no_op else 76.]
        session.sample=Mock(side_effect=lambda:([0.]*6+[stroke[0]],[0.]*7))
        session.check_stop=lambda:Session.check_stop(session)
        session.gripper.MAX_STROKE_MM=80.
        session.gripper.velocity_ratio=1
        session.gripper.stroke_for_opening=lambda value:value*80
        session.gripper.at_opening=lambda actual,opening:abs(actual-opening*80)<.5
        def sdk(value):
            writes.append((side,time.monotonic(),value))
            stroke[0]=value*80
        session.gripper.set_opening=sdk
        session.current_monitor.command=lambda fn,*args:fn(*args)
        session.lease.command=lambda fn,*args:fn(*args)
        session.hold_and_acknowledge=lambda:True
        session.stop_acknowledged=lambda:False
        def routine(request):
            time.sleep(delay)
            if fail=='contact':return dict(completed=True,contact_hold=True,reached=False)
            if fail:raise RuntimeError('failed collision preparation')
            Session.command_gripper_stroke(session,40.)
            return dict(completed=True,reached=True,stroke_mm=40.)
        session._execute=routine
        return session

    def run_pair(self, *, delays=(0,0), no_ops=(False,False), failure=False, cancel_when_ready=False):
        writes=[];out={};threads=[];channels={};worker_channels={};sessions={}
        with tempfile.TemporaryDirectory() as root:
            for index,side in enumerate(('left','right')):
                channels[side],worker_channels[side]=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
                sessions[side]=self.session(side,root,writes,delays[index],no_ops[index],failure if side=='right' else False)
                def worker(side=side):
                    try:
                        with worker_channels[side]:
                            out[side]=run_gripper_worker(sessions[side],worker_channels[side],
                                dict(arm=side,stage_id='test',preview_sha256='digest'),
                                {'left':0,'right':0},.5)
                    except Exception as exc:out[side]={'error':str(exc)}
                t=threading.Thread(target=worker);threads.append(t);t.start()
            abort=Mock();ready=set()
            def status(side,packet):
                if packet.get('event')=='ready':ready.add(side)
            try:
                result=coordinate(channels,'test','digest',{s:GripperPath([0.]*6) for s in channels},
                    abort,ready_timeout=2,watchdog=.5,run_timeout=2,
                    endpoint_tolerance_rad=.01,on_sample=lambda *_:None,on_status=status,
                    cancelled=lambda:cancel_when_ready and len(ready)==2)
            except Exception as exc:
                result={'error':str(exc)}
            finally:
                for channel in channels.values():channel.close()
                for t in threads:t.join(2);self.assertFalse(t.is_alive())
            return result,out,writes,abort

    def test_preparation_sample_prelimit_cannot_enter_automatic_recovery(self):
        session=Session.__new__(Session)
        session.pair_start_sample=Mock(side_effect=JointCurrentPrelimit('J3'))
        with self.assertRaisesRegex(ValueError,'prelimit during gripper pair observation'):
            session.execute(dict(operation='_gripper_pair_start_sample'))

    def test_slow_preparation_cannot_start_early_peer(self):
        result,out,writes,abort=self.run_pair(delays=(.001,.15))
        self.assertNotIn('error',result);abort.assert_not_called()
        self.assertEqual(len(writes),2)
        for side in ('left','right'):
            self.assertGreaterEqual(out[side]['first_write_monotonic_s'],result['started_monotonic_s'])
            self.assertGreaterEqual(result['started_monotonic_s'],out[side]['ready_monotonic_s'])
            self.assertFalse(out[side]['no_op'])

    def test_failed_preparation_prevents_both_sdk_writes(self):
        result,out,writes,abort=self.run_pair(delays=(0,.05),failure=True)
        self.assertIn('error',result);abort.assert_called_once();self.assertEqual(writes,[])
        self.assertTrue(all('error' in out[s] for s in ('left','right')))

    def test_stop_after_both_ready_prevents_release(self):
        result,out,writes,abort=self.run_pair(cancel_when_ready=True)
        self.assertIn('error',result);abort.assert_called_once();self.assertEqual(writes,[])

    def test_prewrite_contact_report_cannot_masquerade_as_prepared_motion(self):
        result,out,writes,abort=self.run_pair(failure='contact')
        self.assertIn('error',result);abort.assert_called_once();self.assertEqual(writes,[])

    def test_two_no_ops_have_no_fictitious_sdk_start(self):
        result,out,writes,abort=self.run_pair(no_ops=(True,True))
        self.assertNotIn('error',result);self.assertEqual(writes,[]);abort.assert_not_called()
        self.assertTrue(all(v['no_op'] and v['first_write_monotonic_s'] is None for v in out.values()))

    def test_one_no_op_still_participates_in_ready_barrier(self):
        result,out,writes,abort=self.run_pair(delays=(0,.08),no_ops=(True,False))
        self.assertNotIn('error',result);self.assertEqual([w[0] for w in writes],['right'])
        self.assertTrue(out['left']['no_op']);self.assertIsNone(out['left']['first_write_monotonic_s'])


class PreparedJawBroker(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        with patch('metal_armfarm_bridge.source_hashes',return_value={}):
            self.broker=Broker(self.temp.name)
        self.broker.concurrent_grippers=lambda:True;self.broker.pair_executor=Mock()
        self.broker.workers={s:Mock() for s in ('left','right')}
        self.broker.states={s:'holding' for s in ('left','right')}
        self.request=dict(arm='left',operation='gripper_pair',openings={'left':.5,'right':.5},
                          expected_stop_generations={'left':0,'right':0},request_id='one')

    def test_durable_pair_receipt_is_replayed_without_dispatch(self):
        @contextlib.contextmanager
        def channels(plan,speed):
            yield {}
            plan['worker_receipts']={s:dict(ok=True,result={'completed':True,'reached':True}) for s in ('left','right')}
        with patch.object(self.broker,'_send',return_value={'ok':True,'result':{'start_rad':[0.]*6,'worker_pid':123}}) as send, \
             patch.object(self.broker,'paired_worker_channels',side_effect=channels), \
             patch('metal_armfarm_bridge.coordinate',return_value={'started_monotonic_s':1}) as coordinator:
            first=self.broker.gripper_pair(self.request,7)
            second=self.broker.gripper_pair(self.request,7)
        self.assertEqual(first,second);self.assertTrue(first['result']['ok'])
        self.assertEqual(send.call_count,2);coordinator.assert_called_once()
        self.assertIsNone(self.broker.motion_owner)

    def test_busy_or_stale_pair_never_sends(self):
        with patch.object(self.broker,'_send') as send:
            self.broker.motion_owner='left'
            self.assertFalse(self.broker.gripper_pair(self.request,7)['ok'])
            self.broker.motion_owner=None
            self.broker.save_receipt(Path(self.temp.name)/'stop-generation-left.json',1)
            self.assertFalse(self.broker.gripper_pair(self.request,7)['ok'])
        send.assert_not_called()


if __name__=='__main__':unittest.main()
