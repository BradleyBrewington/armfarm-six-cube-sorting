"""Pause rejection and correlated native receipts; files/fake workers only."""
import hashlib,json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import Mock,patch

from metal_armfarm_worker import Session,ResumeRequired,StaleStop
from metal_armfarm_bridge import Broker
import test_metal_rental as rental_fixture

class ReachedExistingUnpackPreflight(Exception):pass

class ResumeGuardTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.root=Path(self.temp.name)
  self.stop=self.root/'stop-left';self.stop.write_text('held');self.stop.with_suffix('.ack').write_text('ack')
  (self.root/'stop-generation-left.json').write_text('7')
  self.session=Session.__new__(Session);s=self.session;s.side='left';s.stop_path=self.stop;s.paused=True;s.state='holding';s.fault=None;s.enabled=True;s.motor=Mock()
  s.stationary_start_sample=Mock(side_effect=ReachedExistingUnpackPreflight())
 def request(self,**change):return dict(operation='unpack',request_id='unpack-one',expected_stop_generation=7,**change)
 def test_paused_guard_rejects_before_feedback_marker_changes_or_sdk_writes(self):
  with self.assertRaises(ResumeRequired):self.session._execute(self.request())
  self.assertTrue(self.session.paused);self.assertEqual(self.stop.read_text(),'held');self.assertEqual(self.stop.with_suffix('.ack').read_text(),'ack')
  self.session.motor.assert_not_called();self.assertEqual(self.session.motor.mock_calls,[]);self.session.stationary_start_sample.assert_not_called()
 def test_explicit_fresh_generation_preserves_existing_resume_gate(self):
  with self.assertRaises(ReachedExistingUnpackPreflight):self.session._execute(self.request(resume_after_pause=True))
  self.assertFalse(self.session.paused);self.assertFalse(self.stop.exists());self.assertFalse(self.stop.with_suffix('.ack').exists())
  self.session.stationary_start_sample.assert_called_once_with(parked_only=True);self.assertEqual(self.session.motor.mock_calls,[])
 def test_stale_generation_cannot_clear_pause_or_stop(self):
  request=self.request(resume_after_pause=True);request['expected_stop_generation']=6
  with self.assertRaises(StaleStop):self.session._execute(request)
  self.assertTrue(self.session.paused);self.assertTrue(self.stop.exists());self.assertTrue(self.stop.with_suffix('.ack').exists());self.assertEqual(self.session.motor.mock_calls,[])
 def test_real_worker_error_loop_emits_typed_resume_required_without_hold(self):
  program='''import sys
from pathlib import Path
from unittest.mock import Mock
import metal_armfarm_worker as w
Original=w.Session
class Fake(Original):
 def __init__(self,side,stop):
  self.side=side;self.stop_path=Path(stop);self.enabled=True;self.paused=True;self.state='holding';self.fault=None;self.motor=Mock();self.audio=Mock()
  self.hold=Mock(side_effect=AssertionError('No hold for pre-dispatch resume rejection'))
 def execute(self,request):
  try:return Original._execute(self,request)
  finally:self.enabled=False
 def close(self):pass
w.Session=Fake
w.main()
'''
  result=subprocess.run([sys.executable,'-B','-c',program,'left',str(self.stop)],input=json.dumps(self.request())+'\n',text=True,capture_output=True,timeout=10)
  self.assertEqual(result.returncode,0,result.stderr);response=json.loads(result.stdout)
  self.assertEqual(response['error']['code'],'resume_required');self.assertIs(response['error']['recoverable'],True);self.assertIs(response['paused'],True)
  self.assertEqual(self.stop.read_text(),'held');self.assertEqual(self.stop.with_suffix('.ack').read_text(),'ack')

class CorrelatedReceiptTests(unittest.TestCase):
 def setUp(self):
  self.fixture=rental_fixture.RentalTests();self.fixture.setUp();self.addCleanup(self.fixture.doCleanups);self.broker=self.fixture.broker()
 def test_all_authenticated_terminal_error_frames_and_new_journals_correlate(self):
  for index,code in enumerate(('resume_required','rejected','hardware_fault','outcome_unknown','invalid_request')):
   request=self.fixture.request('unpack',request_id='terminal-'+str(index));admission=self.fixture.admission(request)
   self.broker._send=Mock(return_value=dict(ok=False,state='holding',paused=True,error=dict(code=code,message='fixture',recoverable=code=='resume_required')))
   response=self.broker.handle(request,rental_admission=admission)
   self.assertEqual([response[key] for key in ('arm','operation','request_id')],['left','unpack',request['request_id']]);self.assertEqual(response['error']['code'],code)
   path=self.broker.receipts/(hashlib.sha256(request['request_id'].encode()).hexdigest()+'.json');stored=json.loads(path.read_bytes())['response']
   self.assertEqual([stored[key] for key in ('arm','operation','request_id')],['left','unpack',request['request_id']])
 def test_missing_authentication_never_receives_claimed_authenticated_echo(self):
  request=self.fixture.request('unpack');response=self.broker.handle(request)
  self.assertFalse(response['ok']);self.assertNotIn('request_id',response)
 def test_historical_replay_gets_wire_correlation_without_rewriting_evidence(self):
  request=self.fixture.request('unpack');path=self.broker.receipts/(hashlib.sha256(request['request_id'].encode()).hexdigest()+'.json')
  saved=dict(fingerprint=hashlib.sha256(json.dumps(request,sort_keys=True).encode()).hexdigest(),boot_id=self.broker.boot_id,response=dict(ok=False,error=dict(code='outcome_unknown',message='historical',recoverable=False)))
  path.write_text(json.dumps(saved));before=path.read_bytes();self.broker._send=Mock(side_effect=AssertionError('No replay dispatch'))
  response=self.broker.handle(request,rental_admission=self.fixture.admission(request))
  self.assertEqual(response['request_id'],request['request_id']);self.assertEqual(response['error']['code'],'outcome_unknown');self.assertEqual(path.read_bytes(),before);self.broker._send.assert_not_called()
 def test_uncertain_dispatch_stays_unavailable_and_watch_quarantined(self):
  request=self.fixture.request('unpack');self.broker._send=Mock(side_effect=RuntimeError('unconfirmed worker'))
  response=self.broker.handle(request,rental_admission=self.fixture.admission(request))
  self.assertEqual(response['request_id'],request['request_id']);self.assertEqual(response['error']['code'],'controller_unavailable');self.assertFalse(response['error']['recoverable'])
  self.assertTrue(self.fixture.owner.rental.state['entries']['left']['quarantined'])
 def test_postdispatch_receipt_write_failure_never_becomes_known_invalid_request(self):
  request=self.fixture.request('unpack');self.broker._send=Mock(return_value=dict(ok=True,state='holding',result={}))
  original=self.broker.save_receipt
  def persist(path,value):
   if 'response' in value:raise OSError('fixture final receipt fsync failure')
   return original(path,value)
  with patch.object(self.broker,'save_receipt',side_effect=persist):
   response=self.broker.handle(request,rental_admission=self.fixture.admission(request))
  self.assertEqual(response['error']['code'],'outcome_unknown');self.assertEqual(response['request_id'],request['request_id']);self.assertFalse(response['error']['recoverable'])
  self.broker._send.assert_called_once();self.assertTrue(self.fixture.owner.rental.state['entries']['left']['quarantined'])

class ResumeObservationTests(unittest.TestCase):
 def test_holding_is_not_paused_and_worker_identity_is_fenced(self):
  with tempfile.TemporaryDirectory() as tmp:
   broker=Broker(tmp,adapter_sources={});worker=Mock(pid=1);worker.poll.return_value=None;broker.workers['left']=worker;broker.states['left']='holding'
   with patch.object(broker,'_observe_snapshot',return_value=dict(fresh=True,warnings=[])):
    read=lambda:broker.handle(dict(arm='left',operation='observe'))['result']['resume_required']
    self.assertFalse(read());broker.worker_paused['left']=(worker,True);self.assertTrue(read())
    replacement=Mock(pid=1);replacement.poll.return_value=None;broker.workers['left']=replacement;self.assertFalse(read())
    broker.stop_paths['left'].write_text('stop');self.assertTrue(read());broker.workers['left']=None;self.assertFalse(read())
 def test_actual_worker_terminal_flag_updates_only_that_worker_cache(self):
  with tempfile.TemporaryDirectory() as tmp:
   broker=Broker(tmp,adapter_sources={});worker=Mock(pid=2);worker.poll.return_value=None;broker.workers['left']=worker
   worker.stdout.readline.return_value=json.dumps(dict(ok=False,state='holding',paused=True,error=dict(code='resume_required',message='fixture',recoverable=True)))
   broker._send_worker(dict(arm='left',operation='unpack',request_id='wire'))
   self.assertIs(broker.worker_paused['left'][0],worker);self.assertIs(broker.worker_paused['left'][1],True)
   worker.stdout.readline.return_value=json.dumps(dict(ok=True,state='holding',paused=False,result={}))
   broker._send_worker(dict(arm='left',operation='plan',request_id='next'))
   self.assertIs(broker.worker_paused['left'][1],False)

if __name__=='__main__':unittest.main()
