"""Private starting-lease preparation with fake worker/passive replies only."""
import copy,hashlib,json,os,subprocess,sys,tempfile,threading,unittest
from contextlib import ExitStack,contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch

from metal_armfarm_worker import Session,FoldRequired
from metal_park_profiles import fold_departure_waypoints
from metal_armfarm_bridge import Broker,_process_starttime,stop_generation
from metal_rental_prepare import OPERATION,proof_path,invalidate
from metal_session_recording import normalize_motor_feedback
import test_metal_rental as rentals
import test_metal_feedback_recording as feedback

class PrepareTests(unittest.TestCase):
 def setUp(self):
  self.fx=rentals.RentalTests();self.fx.setUp();self.addCleanup(self.fx.doCleanups)
  self.broker=self.fx.broker();self.broker.rental_guard=self.fx.owner.rental
  # Bind the registered launcher/group separately from the proof's Python PID;
  # the explicit child test below injects distinct identities on every runner.
  self.worker=Mock(pid=os.getpgid(0));self.worker.poll.return_value=None;self.broker.workers['left']=self.worker;self.broker.states['left']='holding'
  self.source='c'*40;self.new=dict(self.fx.context,session_id='bob',generation='bob-generation');self.expiry=1500.
  self.old=dict(session_id=self.fx.context['session_id'],generation=self.fx.context['generation'],expires_at=1100.)
  self.owner(self.fx.context,1100.);self.fx.arm();self.fx.held(generation=7);self.fx.claim(status='ended')
  self.reserve()
  self.stop=self.broker.stop_paths['left'];self.stop.write_text('held');self.stop.with_suffix('.ack').write_text('ack');self.counter=self.broker.root/'stop-generation-left.json';self.counter.write_text('7')
  self.broker.worker_paused['left']=(self.worker,True)
  raw={motor:(999.99,payload) for motor,(_,payload) in feedback.replies().items()}
  self.sample=normalize_motor_feedback('can0',raw,feedback.ANGLES,feedback.decode_reply,rentals.BOOT,now=1000.,monotonic=2000.)
  motor=SimpleNamespace(bus='can0',feedback=Mock(raw_snapshot=Mock(return_value=raw)),sdk=Mock(),
    recording=SimpleNamespace(gripper_angles=feedback.ANGLES,feedback_decoder=feedback.decode_reply,provenance=dict(worker_pid=os.getpid(),worker_starttime=_process_starttime(os.getpid()),os_boot_id=rentals.BOOT,source_revision=self.source)))
  self.session=Session.__new__(Session);s=self.session;s.side='left';s.stop_path=self.stop;s.enabled=True;s.paused=True;s.state='holding';s.fault=None;s.current_monitor=SimpleNamespace(fault=None);s.lease=Mock();s.motor=motor;s.limits=[(-180,180)]*6;s.command_lock=threading.RLock();s.park_confirmation=list(self.sample['joints_rad']);s.prepared_binding=None;s.gripper_target_active=False
  def send(request):
   try:result=self.session._execute(request);response=dict(ok=True,state=self.session.state,paused=self.session.paused,result=result)
   except (ValueError,RuntimeError):response=dict(ok=False,state=self.session.state,paused=self.session.paused,error=dict(code='preparation_unavailable',message='fixture',recoverable=False))
   self.broker.states['left']=response['state'];self.broker.worker_paused['left']=(self.worker,response['paused']);return response
  self.broker._send_worker=Mock(side_effect=send)
 def test_controller_ready_rejection_logs_only_fixed_predicate_evidence(self):
  self.session.gripper_target_active=True
  with patch('metal_armfarm_worker.print') as diagnostic:
   result=self.prepare()
  self.assertFalse(result['ok'])
  records=[json.loads(call.args[0]) for call in diagnostic.call_args_list if isinstance(call.args[0],str) and call.args[0].startswith('{')]
  record=next(value for value in records if value.get('event')=='rental_prepare_controller_unready')
  self.assertEqual(record,dict(event='rental_prepare_controller_unready',state='holding',expected_stop_generation=7,
   actual_stop_generation=7,enabled=True,fault_latched=False,current_monitor_present=True,current_monitor_fault=False,gripper_target_active=True))
  self.assertFalse(proof_path(self.broker.root,'left').exists())
  self.session.motor.sdk.assert_not_called()
 def owner(self,context,expiry):
  root=Path(self.fx.paths['left']).parent/'owners';path=root/(hashlib.sha256(context['session_id'].encode()).hexdigest()+'.json')
  self.fx.write(path,dict(station_id='emma-x0',arm='left',session_id=context['session_id'],generation=context['generation'],expires_at=expiry))
 def reserve(self):self.fx.claim(context=self.new,status='starting',expires=self.expiry);self.owner(self.new,self.expiry)
 def request(self,**changes):
  value=dict(arm='left',operation=OPERATION,request_id='prepare',_rental=copy.deepcopy(self.new),expires_at=self.expiry,predecessor=copy.deepcopy(self.old),expected_stop_generation=7);value.update(changes);return value
 def patches(self):
  stack=ExitStack()
  for target,value in [('metal_armfarm_bridge.source_hashes',self.broker.sources),('metal_session_recording.installed_source_revision',self.source),('metal_armfarm_bridge.time.time',1000.),('metal_armfarm_bridge.time.monotonic',2000.)]:stack.enter_context(patch(target,return_value=value))
  return stack
 def prepare(self,**changes):
  request=self.request(**changes)
  with self.patches():return self.broker.handle(request,rental_admission=self.fx.admission(request))
 def ended(self):self.fx.claim(status='ended')
 def snapshot(self):return dict(fresh=True,motors=copy.deepcopy(self.sample['motors']),joints_rad=list(self.sample['joints_rad']),warnings=[])
 def qualified_owner_enable(self,public_joints=None):
  """Fake SDK's successful owner-enable packet through the REAL broker parser."""
  self.stop.unlink(missing_ok=True);self.stop.with_suffix('.ack').unlink(missing_ok=True)
  self.session.paused=False;self.session.state='fold';self.session.owner_prepared=True
  self.worker.stdout.readline.return_value=json.dumps(dict(ok=True,state='fold',paused=False,owner_prepared=True,
   owner_park_joints_rad=list(self.session.park_confirmation),
   result=dict(joints_deg=[value*180/3.141592653589793 for value in (public_joints or self.sample['joints_rad'])])))
  return Broker._send_worker(self.broker,dict(arm='left',operation='enable',request_id='owner-enabled'))
 def anchor_clock(self,mode='settle'):
  clock=[2000.];self.stop.unlink(missing_ok=True);self.stop.with_suffix('.ack').unlink(missing_ok=True);self.session.paused=False;self.counter.write_text('7');self.session.current_monitor.fault=None
  def sleep(seconds):
   clock[0]+=seconds
   if mode=='stop' and clock[0]>=2000.06:self.stop.write_text('new Stop')
   if mode=='counter' and clock[0]>=2000.06:self.counter.write_text('8')
   if mode=='fault' and clock[0]>=2000.06:self.session.current_monitor.fault='new fault'
  def raw():
   tick=round((clock[0]-2000.)/.02)
   shift=(-4 if tick==0 else 0) if mode!='drift' else tick*3
   result={}
   for motor,(_,payload) in feedback.replies().items():
    data=bytearray(payload)
    if motor==3:data[1:3]=(0x8000+shift).to_bytes(2,'big')
    result[motor]=(1000.+clock[0]-2000.-.001,bytes(data))
   return result
  self.session.motor.feedback.raw_snapshot.side_effect=raw
  stack=ExitStack();stack.enter_context(patch('metal_armfarm_worker.time.monotonic',side_effect=lambda:clock[0]));stack.enter_context(patch('metal_armfarm_worker.time.time',side_effect=lambda:1000.+clock[0]-2000.));stack.enter_context(patch('metal_armfarm_worker.time.sleep',side_effect=sleep))
  return stack,clock
 def test_post_enable_settled_anchor_replaces_disabled_eight_tick_offset(self):
  disabled=list(self.sample['joints_rad']);disabled[2]-=8*(2*6.28/65535);self.session.park_confirmation=disabled
  scope,clock=self.anchor_clock()
  with scope:self.session.qualify_owner_park_anchor(7)
  self.assertGreaterEqual(clock[0]-2000.,.22);self.assertEqual(self.session.park_confirmation,self.sample['joints_rad']);self.assertTrue(self.session.owner_prepared)
  response=self.qualified_owner_enable(public_joints=disabled);self.assertNotIn('owner_park_joints_rad',response)
  self.assertEqual(self.broker.owner_prepared_workers['left'][1],self.sample['joints_rad'])
  self.ended();self.reserve();self.session.motor.feedback.raw_snapshot.side_effect=None
  self.assertTrue(self.prepare()['ok']);self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_drift_stop_or_stale_feedback_never_establish_owner_anchor(self):
  for mode in ('drift','stop','stale','counter','fault'):
   self.session.owner_prepared=True;self.session.park_confirmation=list(self.sample['joints_rad']);scope,_clock=self.anchor_clock(mode)
   if mode=='stale':self.session.motor.feedback.raw_snapshot.side_effect=lambda:{motor:(999.,payload) for motor,(_,payload) in feedback.replies().items()}
   with self.subTest(mode=mode),scope,self.assertRaises((ValueError,RuntimeError)):
    self.session.qualify_owner_park_anchor(7)
   self.assertFalse(self.session.owner_prepared);self.assertIsNone(self.session.park_confirmation);self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_three_readonly_successors_recertify_discrete_holds_with_fixed_origin(self):
  self.assertTrue(self.prepare()['ok'])
  session=self.session;session.feedback_lock=threading.RLock();session.origin=[*self.sample['joints_rad'],self.sample['gripper']['stroke_mm']];session.departure=fold_departure_waypoints(session.origin[:6]);fixed_origin=list(session.origin)
  level=[0];clock=[2000.]
  def raw():
   result={}
   for motor,(_,payload) in feedback.replies().items():
    data=bytearray(payload)
    if motor==3:data[1:3]=(0x8000+level[0]).to_bytes(2,'big')
    result[motor]=(1000.+clock[0]-2000.-.001,bytes(data))
   return result
  def normalized():return normalize_motor_feedback('can0',raw(),feedback.ANGLES,feedback.decode_reply,rentals.BOOT,now=1000.+clock[0]-2000.,monotonic=clock[0])
  def sdk_sample():
   value=normalized();q=[*value['joints_rad'],value['gripper']['stroke_mm']];q[2]+=.1*(2*6.28/65535)
   return q,[0.]*7,[0.]*7
  def hold_target(_q):level[0]+=2  # Recorded discrete target hold settles two more raw ticks.
  session.motor.sample=Mock(side_effect=sdk_sample);session.motor.target=Mock(side_effect=hold_target)
  for turn in range(3):
   context=dict(self.new);self.fx.claim(context=context,status='active',expires=self.expiry);generation=7+turn
   level[0]+=1  # Fresh prehold continuity stays within the existing two-count gate.
   session.motor.feedback.raw_snapshot.side_effect=raw
   def stop(expected):
    self.assertEqual(expected,generation);self.counter.write_text(str(expected+1));self.stop.write_text('new End');self.stop.with_suffix('.ack').unlink(missing_ok=True);session.paused=True;session.state='holding'
    held=session.hold_and_acknowledge();return dict(hold_confirmed=held,stop_generation=expected+1)
   with patch('metal_armfarm_worker.time.monotonic',side_effect=lambda:clock[0]),patch('metal_armfarm_worker.time.time',side_effect=lambda:1000.+clock[0]-2000.),patch('metal_armfarm_worker.time.sleep',side_effect=lambda seconds:clock.__setitem__(0,clock[0]+seconds)):
    result=self.fx.owner.rental.stop('left',context,lambda:generation,stop)
    post=normalized()
   self.assertTrue(result['hold_confirmed']);self.assertEqual(session.park_hold_generation,generation+1);self.assertEqual(session.park_confirmation,post['joints_rad']);self.assertEqual(session.origin,fixed_origin)
   self.assertIsNone(session.discrete_park_prehold(generation+1),'Same-generation retry must not grant recertification')
   self.fx.claim(context=context,status='ended',expires=self.expiry);self.old={key:context[key] for key in ('session_id','generation')};self.old['expires_at']=self.expiry
   self.new=dict(context,session_id='successor'+str(turn),generation='generation'+str(turn));self.reserve()
   fixed_raw={motor:(999.99,payload) for motor,(_,payload) in raw().items()};session.motor.feedback.raw_snapshot.side_effect=None;session.motor.feedback.raw_snapshot.return_value=fixed_raw
   self.broker.worker_paused['left']=(self.worker,True);self.broker.states['left']='holding'
   self.assertTrue(self.prepare(expected_stop_generation=generation+1,request_id='successor-prepare'+str(turn))['ok'])
   self.assertEqual(session.state,'fold')
  self.assertEqual(session.motor.target.call_count,3,'Exactly the existing one hold target per End; no added writes')
  self.assertEqual(session.motor.sdk.mock_calls,[])
 def test_holding_unpacked_guard_is_typed_before_sampling_or_writes(self):
  self.session.state='holding';self.session.paused=False;self.session.sample=Mock(side_effect=AssertionError('Must reject before SDK sampling'))
  with self.assertRaises(FoldRequired):self.session.stationary_start_sample(parked_only=True)
  self.session.sample.assert_not_called();self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_certificate_failure_keeps_existing_hold_result_without_anchor_promotion(self):
  session=self.session;session.origin=[*self.sample['joints_rad'],self.sample['gripper']['stroke_mm']];fixed=list(session.origin)
  for mode in ('counter','fault','bounds','corridor','stale'):
   scope,_clock=self.anchor_clock(mode);self.stop.write_text('End Stop');session.origin=list(fixed);session.departure=fold_departure_waypoints(fixed[:6]);session.park_confirmation=list(self.sample['joints_rad']);session.park_hold_generation=None
   if mode=='bounds':session.origin[2]-=.009;session.departure=fold_departure_waypoints(session.origin[:6])
   if mode=='corridor':session.departure=[]
   if mode=='stale':session.motor.feedback.raw_snapshot.side_effect=lambda:{motor:(999.,payload) for motor,(_,payload) in feedback.replies().items()}
   with self.subTest(mode=mode),scope,patch.object(session,'discrete_park_prehold',return_value=list(self.sample['joints_rad'])),patch.object(session,'hold',return_value=True) as hold:
    self.assertTrue(session.hold_and_acknowledge(),'Optional certificate must not change existing confirmed hold result')
   hold.assert_called_once_with()
   if mode=='counter':self.assertEqual(session.park_confirmation,self.sample['joints_rad'],'Old generation cannot clear a new generation phase')
   else:self.assertIsNone(session.park_confirmation)
   self.assertIsNone(session.park_hold_generation);self.assertEqual(session.motor.sdk.mock_calls,[])
 def test_unknown_or_prehold_drift_never_becomes_known_park(self):
  self.session.park_confirmation=None
  self.assertIsNone(self.session.discrete_park_prehold(8))
  self.session.park_confirmation=list(self.sample['joints_rad'])
  raw=copy.deepcopy(self.session.motor.feedback.raw_snapshot.return_value)
  received,payload=raw[3];data=bytearray(payload);data[1:3]=(0x8000+3).to_bytes(2,'big');raw[3]=(received,bytes(data));self.session.motor.feedback.raw_snapshot.return_value=raw
  with self.patches():self.assertIsNone(self.session.discrete_park_prehold(8))
 def overlapping_holds(self,stale_wait=False,late_drift=False,certificate_drift=False,early_failure=False):
  session=self.session;session.feedback_lock=threading.RLock();session.origin=[*self.sample['joints_rad'],self.sample['gripper']['stroke_mm']];session.departure=fold_departure_waypoints(session.origin[:6]);session.park_hold_generation=None
  self.stop.with_suffix('.ack').unlink();local=threading.local();clocks={};level=[0];barrier=threading.Barrier(2);committed=threading.Event();winning=[];captured=[];results=[];errors=[];proof_elapsed=[]
  first_waiting=threading.Event();second_locked=threading.Event();waited=[False];second_sdk=[False];base_lock=threading.RLock()
  def now():return clocks.get(threading.current_thread().name,2000.)
  def sleep(seconds):
   name=threading.current_thread().name;clocks[name]=now()+seconds
   if stale_wait and name=='second' and second_sdk[0]:clocks['first']=clocks.get('first',2000.)+seconds
  class GateLock:
   def __enter__(_self):
    if stale_wait and threading.current_thread().name=='first' and getattr(local,'proof',False) and not waited[0]:
     waited[0]=True;first_waiting.set();self.assertTrue(second_locked.wait(3))
    base_lock.acquire()
    if stale_wait and threading.current_thread().name=='second' and not getattr(local,'proof',False):second_locked.set()
   def __exit__(_self,*_args):base_lock.release()
  session.command_lock=GateLock()
  def raw():
   result={}
   for motor,(_,payload) in feedback.replies().items():
    data=bytearray(payload)
    if motor==3:data[1:3]=(0x8000+level[0]).to_bytes(2,'big')
    result[motor]=(1000.+now()-2000.-.001,bytes(data))
   return result
  def normalized():return normalize_motor_feedback('can0',raw(),feedback.ANGLES,feedback.decode_reply,rentals.BOOT,now=1000.+now()-2000.,monotonic=now())
  def sdk_sample():
   sample=normalized();return [*sample['joints_rad'],sample['gripper']['stroke_mm']],[0.]*7,[0.]*7
  session.motor.feedback.raw_snapshot.side_effect=raw;session.motor.sample=Mock(side_effect=sdk_sample);session.motor.target=Mock(side_effect=lambda _q:level.__setitem__(0,max(3,level[0])))
  def capture(generation):
   value=Session.discrete_park_prehold(session,generation);captured.append(value);return value
  def hold():
   barrier.wait(timeout=3)  # Both predecessors captured under admission before either SDK hold.
   if stale_wait and threading.current_thread().name=='second':self.assertTrue(first_waiting.wait(3));second_sdk[0]=True
   try:return Session.hold(session)
   finally:second_sdk[0]=False
  def confirm(generation,predecessor):
   if threading.current_thread().name=='second':
    self.assertTrue(committed.wait(3))
    if certificate_drift:level[0]+=3
    if early_failure:raise ValueError('Second callback expired before its winner branch')
   local.proof=True;started=now()
   result=Session.confirm_discrete_park_hold(session,generation,predecessor)
   if threading.current_thread().name=='first':winning.append(session.park_confirmation);proof_elapsed.append(now()-started);committed.set()
   return result
  def run():
   try:results.append(session.hold_and_acknowledge())
   except BaseException as exc:errors.append(exc)
  with patch('metal_armfarm_worker.time.monotonic',side_effect=now),patch('metal_armfarm_worker.time.time',side_effect=lambda:1000.+now()-2000.),patch('metal_armfarm_worker.time.sleep',side_effect=sleep),patch.object(session,'discrete_park_prehold',side_effect=capture),patch.object(session,'hold',side_effect=hold),patch.object(session,'confirm_discrete_park_hold',side_effect=confirm):
   threads=[threading.Thread(target=run,name=name) for name in ('first','second')]
   for thread in threads:thread.start()
   for thread in threads:thread.join(4)
   self.assertFalse(any(thread.is_alive() for thread in threads))
  self.assertEqual(errors,[]);self.assertEqual(results,[True,True]);self.assertEqual(len(captured),2);self.assertTrue(all(value is not None for value in captured));self.assertEqual(len(winning),1)
  if certificate_drift:self.assertIsNone(session.park_confirmation,'Conflicting raw drift must discard the winner')
  else:self.assertIs(session.park_confirmation,winning[0],'Second same-generation certificate must preserve the exact winner, never rebase or clear it')
  self.assertEqual(session.park_hold_generation,7);self.assertEqual(session.motor.target.call_count,2);self.assertEqual(session.motor.sdk.mock_calls,[])
  if stale_wait:self.assertTrue(waited[0]);self.assertGreaterEqual(proof_elapsed[0],.6,'Stale window must be recollected after the SDK hold releases command_lock')
  if late_drift:level[0]+=3
  # A callback entering after ACK retains the existing SDK hold, but gets no
  # recertification permission and must not hide a real raw drift.
  with patch('metal_armfarm_worker.time.monotonic',side_effect=now),patch('metal_armfarm_worker.time.time',side_effect=lambda:1000.+now()-2000.),patch('metal_armfarm_worker.time.sleep',side_effect=sleep),patch.object(session,'discrete_park_prehold',side_effect=AssertionError('ACKed Stop cannot capture predecessor')),patch.object(session,'confirm_discrete_park_hold',side_effect=AssertionError('ACKed Stop cannot rebase')):
   self.assertTrue(session.hold_and_acknowledge())
  if late_drift or certificate_drift:self.assertIsNone(session.park_confirmation)
  else:self.assertIs(session.park_confirmation,winning[0])
  self.assertEqual(session.motor.target.call_count,3);self.assertEqual(session.park_hold_generation,7)
 def test_overlapping_same_stop_holds_preserve_first_certified_anchor(self):self.overlapping_holds()
 def test_stale_window_waiting_for_second_sdk_hold_is_recollected(self):self.overlapping_holds(stale_wait=True)
 def test_late_acked_stop_does_not_preserve_park_after_real_raw_drift(self):self.overlapping_holds(late_drift=True)
 def test_conflicting_same_generation_raw_drift_discards_winner(self):self.overlapping_holds(certificate_drift=True)
 def test_early_same_generation_failure_preserves_independently_checked_winner(self):self.overlapping_holds(early_failure=True)
 def test_failed_confirmation_preserves_only_fresh_current_winner(self):
  session=self.session
  for mode in ('healthy','no-winner','short-winner','nan-winner','stale','drift','fault','origin','corridor','lease','no-marker'):
   scope,_clock=self.anchor_clock();_clock[0]+=.02;session.origin=[*self.sample['joints_rad'],self.sample['gripper']['stroke_mm']];session.departure=fold_departure_waypoints(session.origin[:6])
   anchor=list(self.sample['joints_rad']);session.park_confirmation=anchor;session.park_hold_generation=7;session.lease.check.side_effect=None;self.stop.write_text('Stop7')
   if mode=='no-winner':session.park_hold_generation=None
   if mode=='short-winner':anchor.pop()
   if mode=='nan-winner':anchor[2]=float('nan')
   if mode=='stale':session.motor.feedback.raw_snapshot.side_effect=lambda:{motor:(999.,payload) for motor,(_,payload) in feedback.replies().items()}
   if mode=='drift':anchor[2]+=(3*2*6.28/65535)
   if mode=='fault':session.current_monitor.fault='fault'
   if mode=='origin':session.origin[2]+=.01;session.departure=fold_departure_waypoints(session.origin[:6])
   if mode=='corridor':session.departure=[]
   if mode=='lease':session.lease.check.side_effect=ValueError('lease changed')
   if mode=='no-marker':self.stop.unlink()
   with self.subTest(mode=mode),scope,patch('metal_armfarm_worker.print') as logged:
    session.failed_park_hold_confirmation(7,None,'ValueError')
   record=json.loads(logged.call_args.args[0]);self.assertEqual(record['attempt_generation'],7)
   if mode=='healthy':self.assertIs(session.park_confirmation,anchor);self.assertEqual(record['verdict'],'preserved_current_winner')
   else:self.assertIsNone(session.park_confirmation);self.assertEqual(record['verdict'],'cleared')
   self.assertEqual(session.park_hold_generation,7 if mode!='no-winner' else None);self.assertEqual(session.motor.sdk.mock_calls,[])
 def test_old_generation_cleanup_does_not_mutate_pending_new_generation(self):
  session=self.session;scope,_clock=self.anchor_clock();self.stop.write_text('Stop8');self.counter.write_text('8')
  anchor=list(self.sample['joints_rad']);session.park_confirmation=anchor;session.park_hold_generation=None
  session.origin=[*anchor,self.sample['gripper']['stroke_mm']];session.departure=fold_departure_waypoints(anchor)
  with scope,patch('metal_armfarm_worker.print') as logged:
   session.failed_park_hold_confirmation(7,None,'ValueError')
   self.assertIs(session.park_confirmation,anchor);self.assertIsNone(session.park_hold_generation)
   session.confirm_discrete_park_hold(8,anchor)
  self.assertEqual(json.loads(logged.call_args.args[0])['verdict'],'superseded_generation');self.assertEqual(session.park_hold_generation,8)
  self.assertEqual(session.motor.sdk.mock_calls,[])
 def test_late_failure_after_actual_successor_prepare_cannot_mutate_successor(self):
  anchor=self.session.park_confirmation;self.assertTrue(self.prepare()['ok']);binding=self.session.prepared_binding
  with patch('metal_armfarm_worker.print') as logged:self.session.failed_park_hold_confirmation(7,None,'ValueError')
  self.assertIs(self.session.park_confirmation,anchor);self.assertIs(self.session.prepared_binding,binding)
  self.assertEqual(json.loads(logged.call_args.args[0])['verdict'],'superseded_preparation');self.assertFalse(self.stop.exists())
  self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def failed_cleanup_io(self,failure):
  anchor=self.session.park_confirmation
  from metal_armfarm_worker import stop_generation as actual_generation,command_admission as actual_admission
  calls=[0]
  def generation(root,side):
   calls[0]+=1
   if calls[0]==2:raise OSError('one-shot counter read failure')
   return actual_generation(root,side)
  @contextmanager
  def admission(root):
   calls[0]+=1
   if calls[0]==2:raise OSError('one-shot admission inspection failure')
   with actual_admission(root):yield
  target='stop_generation' if failure=='generation' else 'command_admission'
  replacement=generation if failure=='generation' else admission
  self.fx.claim(context=self.new,status='ending',expires=self.expiry)
  with patch.object(self.session,'discrete_park_prehold',return_value=list(self.sample['joints_rad'])),patch.object(self.session,'hold',return_value=True) as hold,patch.object(self.session,'confirm_discrete_park_hold',side_effect=ValueError('expired')),patch('metal_armfarm_worker.'+target,side_effect=replacement):
   self.stop.with_suffix('.ack').unlink()
   result=self.fx.owner.rental.stop('left',self.new,lambda:7,lambda generation:dict(hold_confirmed=self.session.hold_and_acknowledge(),stop_generation=generation))
   self.assertFalse(result['hold_confirmed']);hold.assert_called_once_with()
  self.assertFalse(self.stop.with_suffix('.ack').exists());self.assertIs(self.session.park_confirmation,anchor,'Unavailable fence cannot mutate successor RAM')
  entry=self.fx.owner.rental.state['entries']['left'];self.assertEqual(entry['state'],'blocked');self.assertTrue(entry['quarantined'])
  self.reserve()
  with self.assertRaisesRegex(ValueError,'closeout requires reconciliation'):self.prepare()
  self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_failed_cleanup_generation_read_cannot_acknowledge_unproven_handoff(self):self.failed_cleanup_io('generation')
 def test_failed_cleanup_admission_lock_cannot_acknowledge_unproven_handoff(self):self.failed_cleanup_io('admission')
 def test_owner_diagnostic_write_failure_does_not_change_completed_fence(self):
  scope,clock=self.anchor_clock();clock[0]+=.02;self.stop.write_text('Stop7')
  self.session.origin=[*self.sample['joints_rad'],self.sample['gripper']['stroke_mm']];self.session.departure=fold_departure_waypoints(self.session.origin[:6]);self.session.park_hold_generation=7;anchor=self.session.park_confirmation
  with scope,patch('metal_armfarm_worker.print',side_effect=OSError('stderr unavailable')):
   self.session.failed_park_hold_confirmation(7,None,'ValueError')
  self.assertIs(self.session.park_confirmation,anchor)
 def test_clean_end_pause_cleared_without_sdk_writes_and_proof_is_private(self):
  response=self.prepare();self.assertTrue(response['ok'],response);proof=response['result']
  self.assertEqual(proof['session_id'],'bob');self.assertEqual(proof['expires_at'],1500.);self.assertEqual(proof['stop_generation'],7);self.assertFalse(proof['resume_required']);self.assertEqual(proof['worker_pid'],os.getpid())
  self.assertEqual(proof,json.loads(proof_path(self.broker.root,'left').read_bytes()));self.assertEqual(proof_path(self.broker.root,'left').stat().st_mode&0o777,0o600)
  self.assertFalse(self.session.paused);self.assertFalse(self.stop.exists());self.assertFalse(self.stop.with_suffix('.ack').exists());self.assertEqual(stop_generation(self.broker.root,'left'),7);self.assertEqual(self.session.state,'fold');self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_child_pid_requires_registered_group_and_exact_child_starttime(self):
  self.worker.pid=os.getpid()+1000  # Inject the retained launcher identity.
  self.assertNotEqual(self.worker.pid,os.getpid(),'Fixture must exercise launcher/child distinction')
  with patch('metal_armfarm_bridge.os.getpgid',return_value=self.worker.pid):
   self.assertTrue(self.prepare()['ok'])
  with patch('metal_armfarm_bridge.os.getpgid',return_value=self.worker.pid+1):
   self.assertFalse(self.prepare(request_id='wrong-group')['ok'])
  with patch('metal_armfarm_bridge.os.getpgid',return_value=self.worker.pid),patch('metal_armfarm_bridge._process_starttime',return_value='reused-pid-starttime'):
   self.assertFalse(self.prepare(request_id='reused-child')['ok'])
  self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_failure_diagnostic_is_bounded_owner_metadata_without_payload(self):
  with patch('metal_armfarm_bridge.os.getpgid',return_value=self.worker.pid+1),patch('metal_armfarm_bridge.print') as output:
   self.assertFalse(self.prepare()['ok'])
  record=json.loads(output.call_args.args[0])
  self.assertEqual(record,dict(event='rental_prepare_unconfirmed',stage='proof_identity',exception_type='ValueError',request_id='prepare',proof_pid=os.getpid(),launcher_pid=self.worker.pid))
  self.assertNotIn('bob',json.dumps(record));self.assertNotIn('expires_at',record)
 def test_worker_phase_and_broker_error_code_logs_omit_private_payload(self):
  self.session.motor.recording.provenance['source_revision']='wrong-private-source'
  with patch('metal_armfarm_worker.print') as workerlog,patch('metal_armfarm_bridge.print') as brokerlog:
   response=self.prepare()
  self.assertFalse(response['ok']);record=json.loads(workerlog.call_args.args[0])
  self.assertEqual(record,dict(event='rental_prepare_worker_unconfirmed',stage='worker_identity',exception_type='ValueError',request_id='prepare',worker_pid=os.getpid()))
  self.assertNotIn('wrong-private-source',json.dumps(record));self.assertNotIn('bob',json.dumps(record))
  self.assertEqual(json.loads(brokerlog.call_args.args[0])['worker_error_code'],'preparation_unavailable')
  self.assertEqual(self.session.motor.sdk.mock_calls,[]);self.assertTrue(self.session.paused)
 def test_repeat_verifies_same_context_but_cannot_clear_a_new_stop(self):
  self.assertTrue(self.prepare()['ok']);self.assertTrue(self.prepare(request_id='verify')['ok'])
  self.counter.write_text('8');self.stop.write_text('new stop');self.session.paused=True
  response=self.prepare(request_id='late');self.assertFalse(response['ok']);self.assertTrue(self.session.paused);self.assertEqual(self.stop.read_text(),'new stop');self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_unknown_holding_pose_never_becomes_parked_from_zero_heuristic(self):
  self.session.park_confirmation=None;response=self.prepare();self.assertTrue(response['ok']);self.assertEqual(self.session.state,'holding')
 def test_missing_predecessor_new_stop_or_quarantine_never_dispatches(self):
  for change in ('omitted','new-stop','quarantine'):
   with self.subTest(change=change):
    self.broker._send_worker.reset_mock()
    if change=='new-stop':self.counter.write_text('8')
    if change=='quarantine':self.fx.owner.rental.state['entries']['left']['quarantined']=True;self.fx.owner.rental._save()
    try:response=self.prepare(predecessor=None) if change=='omitted' else self.prepare()
    except ValueError:response={'ok':False}
    self.assertFalse(response['ok']);self.broker._send_worker.assert_not_called();self.counter.write_text('7')
 def test_active_or_blocked_canonical_never_gets_preparation_admission(self):
  for status in ('active','blocked','ended'):
   self.fx.claim(context=self.new,status=status,expires=self.expiry)
   with self.subTest(status=status),self.assertRaises(ValueError):self.fx.admission(self.request())
  self.assertTrue(self.session.paused)
 def test_unhealthy_or_moving_passive_sample_never_clears_markers(self):
  self.session.motor.feedback.raw_snapshot.return_value={}
  response=self.prepare();self.assertFalse(response['ok']);self.assertTrue(self.stop.exists());self.assertTrue(self.session.paused);self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_new_stop_after_worker_ack_removes_proof_and_blocks_ack(self):
  original=self.broker._send_worker.side_effect
  def stop_after(request):
   result=original(request);invalidate(self.broker.root,'left');self.counter.write_text('8');self.stop.write_text('new');return result
  self.broker._send_worker.side_effect=stop_after
  self.assertFalse(self.prepare()['ok']);self.assertFalse(proof_path(self.broker.root,'left').exists())
 def test_old_context_or_worker_change_cannot_publish_prepared(self):
  original=self.broker._send_worker.side_effect
  def replace(request):
   result=original(request);replacement=Mock(pid=self.worker.pid);replacement.poll.return_value=None;self.broker.workers['left']=replacement;return result
  self.broker._send_worker.side_effect=replace;self.assertFalse(self.prepare()['ok'])
 def test_readonly_availability_accepts_only_clean_end_not_manual_stop(self):
  self.ended()
  with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()):
   caps=self.broker.handle(dict(arm='left',operation='capabilities'))['result'];self.assertIs(caps['rental_prepare_available'],True)
   self.counter.write_text('8');caps=self.broker.handle(dict(arm='left',operation='capabilities'))['result'];self.assertIs(caps['rental_prepare_available'],False)
  self.broker._send_worker.assert_not_called()
 def historical_owner_park(self,profile_generation=None,historical_generation=None):
  if profile_generation is not None:
   self.fx.write(self.fx.owner.path,dict(station='emma',mode='dual',generation=profile_generation))
   self.fx.config['profile_generation']=profile_generation;self.fx.write(self.fx.owner.rental.path,self.fx.config)
   self.new['profile_generation']=profile_generation
  self.qualified_owner_enable()
  entry=self.fx.owner.rental.state['entries']['left']
  entry['context']['boot_id']=rentals.OTHER_BOOT;entry['stop_generation']=6
  if historical_generation is not None:entry['context']['profile_generation']=historical_generation
  self.fx.owner.rental._save()
  self.broker._send_worker.reset_mock()
 def assert_historical_owner_park_handoff(self):
  self.ended()
  watch=self.fx.owner.rental.journal.read_bytes()
  owner_files={str(p):p.read_bytes() for p in Path(self.fx.paths['left']).parent.joinpath('owners').iterdir()}
  with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()):
   self.assertEqual(self.broker._preparation_available('left'),(True,None))
  self.assertEqual(self.fx.owner.rental.journal.read_bytes(),watch)
  self.broker._send_worker.assert_not_called()
  self.reserve()
  with patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()):
   response=self.prepare();self.assertTrue(response['ok'])
   anchor=self.broker.owner_prepared_workers['left']
   self.worker.stdout.readline.return_value=json.dumps(dict(response,state='fold',paused=False,owner_prepared=False))
   with self.patches(),patch('metal_armfarm_bridge.select.select',return_value=([self.worker.stdout],[],[])):
    Broker._send_worker(self.broker,self.request())
   self.assertIs(self.broker.owner_prepared_workers['left'],anchor)
   self.assertTrue(self.prepare(request_id='same-successor-retry')['ok'])
  self.assertEqual(self.fx.owner.rental.journal.read_bytes(),watch)
  for p,raw in owner_files.items():self.assertEqual(Path(p).read_bytes(),raw)
  self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_historical_ended_predecessor_owner_park_is_readonly_and_prepares_successor(self):
  self.historical_owner_park();self.assert_historical_owner_park_handoff()
 def test_earlier_profile_ended_predecessor_uses_current_owner_park_without_rewriting_history(self):
  self.historical_owner_park(profile_generation=97,historical_generation=85)
  self.assert_historical_owner_park_handoff()
 def test_historical_predecessor_requires_live_exact_owner_anchor(self):
  self.historical_owner_park();self.assert_historical_predecessor_guards()
 def test_earlier_profile_predecessor_keeps_all_current_owner_and_history_guards(self):
  self.historical_owner_park(profile_generation=97,historical_generation=85)
  self.assert_historical_predecessor_guards()
 def assert_historical_predecessor_guards(self):
  self.ended()
  anchor=self.broker.owner_prepared_workers['left'];entry=copy.deepcopy(self.fx.owner.rental.state['entries']['left'])
  known=copy.deepcopy(self.fx.owner.rental.state['known']);config=copy.deepcopy(self.fx.config)
  owner_path=Path(self.fx.paths['left']).parent/'owners'/(hashlib.sha256(self.old['session_id'].encode()).hexdigest()+'.json')
  immutable=owner_path.read_bytes()
  for bad in ('no_owner','wrong_worker','paused','stop','drift','stale','moving','faulted','profile','quarantined','active_watch','unattempted','changed_owner','regressed_stop','canonical_active','known_authority','known_path','station','immutable_owner','lease_expiry'):
   with self.subTest(bad=bad):
    self.broker.owner_prepared_workers['left']=anchor;self.broker.worker_paused['left']=(self.worker,False)
    self.broker.recovery_required['left']=False;self.counter.write_text('7');self.stop.unlink(missing_ok=True)
    self.fx.owner.rental.state['known']=copy.deepcopy(known);self.fx.write(self.fx.owner.rental.path,config);owner_path.write_bytes(immutable)
    self.fx.owner.rental.state['entries']['left']=copy.deepcopy(entry);self.ended();sample=self.snapshot()
    if bad=='no_owner':self.broker.owner_prepared_workers['left']=None
    elif bad=='wrong_worker':self.broker.owner_prepared_workers['left']=(Mock(),anchor[1])
    elif bad=='paused':self.broker.worker_paused['left']=(self.worker,True)
    elif bad=='stop':self.stop.write_text('Stop')
    elif bad=='drift':sample['joints_rad'][0]+=.01
    elif bad=='stale':sample['fresh']=False
    elif bad=='moving':sample['motors'][0]['velocity_rad_s']=.03
    elif bad=='faulted':self.broker.recovery_required['left']=True
    elif bad=='profile':self.fx.owner.rental.state['entries']['left']['context']['profile_generation']=config['profile_generation']+1
    elif bad=='quarantined':self.fx.owner.rental.state['entries']['left']['quarantined']=True
    elif bad=='active_watch':self.fx.owner.rental.state['entries']['left']['state']='active'
    elif bad=='unattempted':self.fx.owner.rental.state['entries']['left']['stop_attempted']=False
    elif bad=='changed_owner':self.fx.owner.rental.state['entries']['left']['context']['session_id']='another'
    elif bad=='regressed_stop':self.counter.write_text('5')
    elif bad=='canonical_active':self.fx.claim(status='active')
    elif bad=='known_authority':self.fx.owner.rental.state['known']['left']['station_id']='another-station'
    elif bad=='known_path':self.fx.owner.rental.state['known']['left']['path']=self.fx.paths['right']
    elif bad=='station':self.fx.write(self.fx.owner.rental.path,dict(config,station='another-station'))
    elif bad=='immutable_owner':
     changed=json.loads(immutable);changed['generation']='different-generation';self.fx.write(owner_path,changed)
    elif bad=='lease_expiry':self.fx.claim(status='ended',expires=self.old['expires_at']+1)
    self.fx.owner.rental._save()
    with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=sample):
     self.assertFalse(self.broker._preparation_available('left')[0])
  self.broker._send_worker.assert_not_called();self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_earlier_profile_requires_owner_park_even_with_current_boot_and_matching_stop(self):
  self.historical_owner_park(profile_generation=97,historical_generation=85);self.ended()
  entry=self.fx.owner.rental.state['entries']['left'];entry['context']['boot_id']=rentals.BOOT;entry['stop_generation']=7
  self.fx.owner.rental._save();watch=self.fx.owner.rental.journal.read_bytes()
  with self.assertRaises(ValueError):self.fx.owner.rental.prepare_predecessor('left',self.old,7)
  callback=Mock(return_value=True)
  self.fx.owner.rental.prepare_predecessor('left',self.old,7,owner_park=callback)
  callback.assert_called_once_with();self.assertEqual(self.fx.owner.rental.journal.read_bytes(),watch)
 def test_same_context_predecessor_does_not_use_historical_owner_park_fallback(self):
  self.ended();callback=Mock(side_effect=AssertionError('No historical fallback in same context'))
  self.fx.owner.rental.prepare_predecessor('left',self.old,7,owner_park=callback)
  callback.assert_not_called()
 def test_historical_successor_rechecks_owner_park_after_worker_ack(self):
  self.historical_owner_park();self.reserve()
  sample=self.snapshot();send=self.broker._send_worker.side_effect
  def drift(request):
   response=send(request);sample['joints_rad'][0]+=.01;return response
  self.broker._send_worker.side_effect=drift
  with patch.object(self.broker,'_observe_snapshot',side_effect=lambda *a,**kw:copy.deepcopy(sample)):
   self.assertFalse(self.prepare()['ok'])
  self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_historical_predecessor_has_no_wire_bypass_and_strict_default_remains(self):
  self.historical_owner_park();self.ended()
  with self.assertRaises(ValueError):self.fx.owner.rental.prepare_predecessor('left',self.old,7)
  self.reserve()
  self.assertFalse(self.prepare(owner_park=True)['ok'])
  self.broker._send_worker.assert_not_called()
 def test_first_readonly_end_records_a_clean_held_owner_for_next_tenant(self):
  self.fx.owner.rental.journal.unlink(missing_ok=True);self.fx.owner.rental.state=None;self.fx.claim()
  result=self.fx.owner.rental.stop('left',self.fx.context,lambda:7,Mock(return_value=dict(hold_confirmed=True,confirmed=True,stop_generation=8)))
  self.assertTrue(result['hold_confirmed']);entry=self.fx.owner.rental.state['entries']['left'];self.assertEqual(entry['state'],'held');self.assertFalse(entry['quarantined']);self.assertTrue(entry['stop_attempted']);self.assertEqual(entry['context'],self.fx.context)
 def test_first_tenant_without_history_or_pause_can_prepare_but_cannot_omit_history(self):
  self.fx.owner.rental.journal.unlink(missing_ok=True);self.fx.owner.rental.state=None
  oldowner=Path(self.fx.paths['left']).parent/'owners'/(hashlib.sha256(self.fx.context['session_id'].encode()).hexdigest()+'.json');oldowner.unlink();self.stop.unlink();self.stop.with_suffix('.ack').unlink();self.counter.write_text('0');self.session.paused=False;self.broker.worker_paused['left']=(self.worker,False)
  self.assertTrue(self.prepare(predecessor=None,expected_stop_generation=0)['ok'])
 def test_qualified_fresh_owner_enable_with_ended_history_is_available_and_prepares(self):
  self.qualified_owner_enable();self.ended()
  with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()):
   self.assertTrue(self.broker._preparation_available('left')[0])
  self.reserve();self.assertTrue(self.prepare()['ok']);self.assertFalse(self.session.owner_prepared);self.assertEqual(self.session.motor.sdk.mock_calls,[])
 def test_unpaused_alone_without_qualified_owner_enable_is_not_available(self):
  self.stop.unlink();self.stop.with_suffix('.ack').unlink();self.session.paused=False;self.broker.worker_paused['left']=(self.worker,False);self.ended()
  with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()):
   self.assertFalse(self.broker._preparation_available('left')[0])
 def test_known_fault_invalidation_preserves_new_worker_proof(self):
  self.assertTrue(self.prepare()['ok']);path=proof_path(self.broker.root,'left')
  with self.patches():invalidate(self.broker.root,'left',os.getpid()+1)
  self.assertTrue(path.exists());self.session.invalidate_preparation();self.assertFalse(path.exists())
 def test_private_timeout_releases_reservations_and_drains_one_late_reply(self):
  self.broker._send_worker=Broker._send_worker.__get__(self.broker,Broker)
  with self.patches(),patch('metal_armfarm_bridge.select.select',return_value=([],[],[])):
   response=self.prepare()
  self.assertFalse(response['ok']);self.assertEqual(response['error']['code'],'timeout')
  self.assertIs(self.broker.pending_preparations['left'],self.worker);self.assertIsNone(self.broker.motion_owner)
  self.assertTrue(self.broker.locks['left'].acquire(blocking=False));self.broker.locks['left'].release()
  self.assertEqual(self.worker.stdin.write.call_count,1);self.worker.stdout.readline.assert_not_called()
  with patch('metal_armfarm_bridge.select.select',return_value=([],[],[])):
   response=self.broker._send_worker(dict(arm='left',operation='capabilities'))
  self.assertEqual(response['error']['code'],'busy');self.assertEqual(self.worker.stdin.write.call_count,1)
  self.worker.stdout.readline.side_effect=[json.dumps(dict(ok=True,result={'late':'must discard'})),json.dumps(dict(ok=True,state='holding',paused=True,result={'current':True}))]
  with patch('metal_armfarm_bridge.select.select',return_value=([self.worker.stdout],[],[])):
   response=self.broker._send_worker(dict(arm='left',operation='capabilities'))
  self.assertEqual(response['result'],{'current':True});self.assertNotIn('left',self.broker.pending_preparations)
  self.assertEqual(self.worker.stdout.readline.call_count,2);self.assertEqual(self.worker.stdin.write.call_count,2)
 def test_stop_and_prepare_use_mutex_then_admission_without_abba_deadlock(self):
  self.ended();right=dict(self.fx.context,session_id='right',generation='right-generation');self.fx.claim(side='right',context=right)
  self.fx.owner.rental.arm('right',right,'move',0)
  gate=threading.Lock();gate.acquire();stop_waiting=threading.Event();errors=[];results=[]
  @contextmanager
  def admission(_root):
   if threading.current_thread().name=='prepare':
    self.assertTrue(self.fx.owner.rental.mutex._is_owned(),'Preparation acquired admission before rental mutex')
   with gate:yield
  def stopping():
   try:
    def conditional(generation):
     stop_waiting.set()
     with admission(self.broker.root):return dict(hold_confirmed=True,confirmed=True,stop_generation=1)
    results.append(self.fx.owner.rental.stop('right',right,lambda:0,conditional))
   except BaseException as exc:errors.append(exc)
  def preparing():
   try:results.append(self.broker._preparation_available('left'))
   except BaseException as exc:errors.append(exc)
  with self.patches(),patch.object(self.broker,'_observe_snapshot',return_value=self.snapshot()),patch('metal_armfarm_bridge.command_admission',admission):
   stop=threading.Thread(target=stopping,name='stop');prepare=threading.Thread(target=preparing,name='prepare')
   stop.start();self.assertTrue(stop_waiting.wait(1));prepare.start();gate.release();stop.join(2);prepare.join(2)
   self.assertFalse(stop.is_alive());self.assertFalse(prepare.is_alive())
  self.assertEqual(errors,[]);self.assertIn((True,None),results)
 def test_real_worker_proof_write_failure_never_calls_hold_or_sdk(self):
  packet=dict(arm='left',operation=OPERATION,request_id='private-proof-failure',expected_stop_generation=7,
   preparation=dict(self.new,expires_at=self.expiry,source_revision=self.source,predecessor=self.old,lease_path=self.fx.paths['left'],station_id='emma-x0'))
  program='''import json,os,sys,threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import metal_armfarm_worker as w
from metal_armfarm_bridge import _process_starttime
from monitor.metal_can import decode_reply
import test_metal_feedback_recording as f
Original=w.Session
class Fake(Original):
 def __init__(self,side,stop):
  self.side=side;self.stop_path=Path(stop);self.enabled=True;self.paused=True;self.state='holding';self.fault=None;self.current_monitor=SimpleNamespace(fault=None);self.lease=Mock();self.command_lock=threading.RLock();self.limits=[(-180,180)]*6;self.gripper_target_active=False;self.prepared_binding=None;self.park_confirmation=None;self.audio=Mock()
  raw={motor:(999.99,payload) for motor,(_,payload) in f.replies().items()}
  self.motor=SimpleNamespace(bus='can0',feedback=Mock(raw_snapshot=Mock(return_value=raw)),sdk=Mock(),recording=SimpleNamespace(gripper_angles=f.ANGLES,feedback_decoder=decode_reply,provenance=dict(worker_pid=os.getpid(),worker_starttime=_process_starttime(os.getpid()),os_boot_id='11111111-1111-4111-8111-111111111111',source_revision='c'*40)))
  self.hold=Mock(side_effect=AssertionError('Private preparation must never hold/write SDK'))
 def execute(self,request):
  try:return Original._execute(self,request)
  finally:
   self.enabled=False
   assert self.motor.sdk.mock_calls==[]
 def close(self):pass
w.Session=Fake;w.save_prepared=Mock(side_effect=OSError('proof fsync failure'));w.time.time=lambda:1000.;w.time.monotonic=lambda:2000.
w.main()
'''
  result=subprocess.run([sys.executable,'-B','-c',program,'left',str(self.stop)],input=json.dumps(packet)+'\n',text=True,capture_output=True,timeout=10)
  self.assertEqual(result.returncode,0,result.stderr);response=json.loads(result.stdout)
  self.assertEqual(response['error']['code'],'preparation_unavailable');self.assertFalse(response['error']['recoverable']);self.assertTrue(response['paused']);self.assertFalse(proof_path(self.broker.root,'left').exists())
  record=json.loads(result.stderr.strip())
  self.assertEqual(record['event'],'rental_prepare_worker_unconfirmed');self.assertEqual(record['stage'],'proof_write');self.assertEqual(record['exception_type'],'OSError')
  self.assertEqual(record['request_id'],'private-proof-failure');self.assertNotIn('proof fsync failure',result.stderr);self.assertNotIn('expires_at',record)

if __name__=='__main__':unittest.main()
