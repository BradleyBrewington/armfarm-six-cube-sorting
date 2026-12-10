"""Successful Park recommissions measured geometry without actuator retargeting."""
import copy,json,math,threading,unittest
from contextlib import ExitStack
from unittest.mock import Mock,patch
import metal_armfarm_worker as worker
import test_rental_prepare as preparation


class MeasuredParkTests(unittest.TestCase):
 def setUp(self):
  self.fx=preparation.PrepareTests();self.fx.setUp();self.addCleanup(self.fx.doCleanups)
  self.assertTrue(self.fx.prepare()['ok']);self.s=self.fx.session
  self.s.feedback_lock=threading.RLock();self.s.origin=[*self.fx.sample['joints_rad'],self.fx.sample['gripper']['stroke_mm']]
  self.s.departure=worker.fold_departure_waypoints(self.s.origin[:6]);self.s.settings={'fold_deg_s':1.5}
  self.s.guard=Mock();self.s.recover_operating_gripper=Mock();self.s.park_route=Mock(return_value=[[0.]*6]);self.s.motor.recording.set_stage=Mock()
  self.clock=[2000.];self.tick=[86];self.mode='healthy';self.after_route=False
  def raw():
   result={}
   for motor,(_,payload) in preparation.feedback.replies().items():
    data=bytearray(payload)
    if motor==5:data[1:3]=(0x8000+self.tick[0]).to_bytes(2,'big')
    result[motor]=(1000.+self.clock[0]-2000.-.001,bytes(data))
   if self.mode=='stale':result={k:(999.,v[1]) for k,v in result.items()}
   return result
  self.raw=raw;self.s.motor.feedback.raw_snapshot.side_effect=raw
  def sleep(dt):
   self.clock[0]+=dt
   if self.mode=='drift':self.tick[0]+=3
   if self.mode=='stop':self.fx.stop.write_text('Stop during Park commissioning')
   if self.mode=='fault':self.s.current_monitor.fault='fault'
   if self.mode=='counter':self.fx.counter.write_text('8')
   if self.mode=='owner' and self.after_route:self.s.prepared_binding=({'new':'owner'},7)
  self.scope=ExitStack();self.addCleanup(self.scope.close)
  self.scope.enter_context(patch('metal_armfarm_worker.time.monotonic',side_effect=lambda:self.clock[0]))
  self.scope.enter_context(patch('metal_armfarm_worker.time.time',side_effect=lambda:1000.+self.clock[0]-2000.))
  self.scope.enter_context(patch('metal_armfarm_worker.time.sleep',side_effect=sleep))
  self.scope.enter_context(patch.dict(worker.FOLD,{'park_at_nominal_zero':True}))
  def route(*args,**kwargs):
   self.after_route=True
   if self.mode=='route':raise ValueError('Commissioned route rejected')
   if self.mode=='slow-route':self.clock[0]+=2.
  self.s.guard.check_route.side_effect=route
  self.s.stream=Mock(return_value={'reached':True,'endpoint_error_deg':.9498334267386532,'warning':None})

 def park(self):return self.s._execute({'operation':'park'})

 def test_real_park_end_successor_unpack_keeps_measured_commissioned_origin(self):
  result=self.park();origin=tuple(self.s.origin)
  self.assertTrue(result['reached']);self.assertEqual(result['fold_target_deg'],[0.]*6)
  self.assertAlmostEqual(math.degrees(origin[4]),.9498501059615921)
  self.s.stream.assert_called_once_with([[0.]*6],1.5,fold_contact_origin=[0.]*6)
  route=[list(origin[:6])]+self.s.departure
  self.assertEqual(self.s.guard.check_route.call_args_list[0].args,(route,origin[6]))
  self.assertEqual(self.s.guard.check_route.call_args_list[1].args,(route[::-1],origin[6]))
  self.assertEqual(self.s.guard.check_route.call_args_list[0].kwargs,{'fold_release_origin':list(origin[:6])})
  self.assertEqual(self.s.state,'fold');self.assertFalse(self.s.owner_prepared);self.s.motor.recording.set_stage.assert_called_once_with('fold')
  self.assertEqual(self.s.motor.sdk.mock_calls,[])
  def sample():
   value=self.s.passive_park_sample();return [*value['joints_rad'],value['gripper']['stroke_mm']],[0.]*7,[0.]*7
  self.s.motor.sample=Mock(side_effect=sample);self.s.motor.target=Mock()
  context=copy.deepcopy(self.fx.new);self.fx.fx.claim(context=context,status='ending',expires=self.fx.expiry)
  def stop(generation):
   self.fx.counter.write_text(str(generation+1));self.fx.stop.write_text('End');self.fx.stop.with_suffix('.ack').unlink(missing_ok=True);self.s.paused=True;self.s.state='holding'
   return {'hold_confirmed':self.s.hold_and_acknowledge(),'stop_generation':generation+1}
  ended=self.fx.fx.owner.rental.stop('left',context,lambda:7,stop)
  self.assertTrue(ended['hold_confirmed']);self.assertEqual(self.s.park_hold_generation,8);self.assertEqual(self.s.origin,origin)
  self.s.motor.target.assert_called_once();self.assertEqual(self.s.motor.sdk.mock_calls,[])
  self.fx.fx.claim(context=context,status='ended',expires=self.fx.expiry)
  self.fx.old={k:context[k] for k in ('session_id','generation')};self.fx.old['expires_at']=self.fx.expiry
  self.fx.new=dict(context,session_id='charlie',generation='charlie-generation');self.fx.reserve();self.clock[0]=2000.
  self.fx.broker.worker_paused['left']=(self.fx.worker,True)
  self.assertTrue(self.fx.prepare(expected_stop_generation=8)['ok']);self.assertEqual(self.s.state,'fold')
  measured=[*origin];self.s.sample=Mock(side_effect=lambda:(list(measured),[0.]*7))
  def depart(route,speed):measured[:6]=route[-1];return {'reached':True}
  self.s.stream=Mock(side_effect=depart)
  unpacked=self.s._execute({'operation':'unpack'})
  self.assertTrue(unpacked['unpacked']);self.s.stream.assert_called_once_with(self.s.departure,1.5)
  self.assertEqual(self.s.motor.sdk.mock_calls,[])

 def test_failed_qualification_never_publishes_fold_or_owner_enable_provenance(self):
  for mode in ('drift','stale','stop','fault','counter','route','owner'):
   with self.subTest(mode=mode):
    self.mode=mode;self.clock[0]=2000.;self.tick[0]=86;self.after_route=False;self.fx.stop.unlink(missing_ok=True);self.fx.counter.write_text('7');self.s.current_monitor.fault=None
    self.s.prepared_binding=({'old':'owner'},7);old_origin=tuple(self.s.origin);old_departure=copy.deepcopy(self.s.departure);self.s.motor.recording.set_stage.reset_mock()
    with self.assertRaises((ValueError,RuntimeError,worker.Paused)):self.park()
    self.assertEqual(tuple(self.s.origin),old_origin);self.assertEqual(self.s.departure,old_departure)
    self.assertEqual(self.s.state,'holding');self.assertIsNone(self.s.park_confirmation);self.assertFalse(self.s.owner_prepared)
    self.s.motor.recording.set_stage.assert_not_called();self.assertEqual(self.s.motor.sdk.mock_calls,[])

 def test_normal_route_cost_does_not_consume_the_fresh_feedback_budget(self):
  self.mode='slow-route';self.assertTrue(self.park()['reached'])
  self.assertGreater(self.clock[0]-2000.,4.)  # Two existing forward/reverse checks, then fresh window.
  self.assertEqual(self.s.state,'fold');self.assertFalse(self.s.owner_prepared)

 def test_unreached_park_does_not_commission_or_promote_holding(self):
  self.s.stream.return_value={'reached':False};self.s.state='holding'
  self.assertFalse(self.park()['reached']);self.s.guard.check_route.assert_not_called();self.s.motor.recording.set_stage.assert_not_called()

 def test_fresh_sample_crossing_fold_boundary_within_one_count_is_rejected(self):
  step=2*6.28/65535;self.tick[0]=int(math.radians(worker.FOLD['j5_deg'])/step-.5)
  original=self.s.passive_park_sample
  def fresh():
   value=original();value['joints_rad'][4]+=step
   return value
  with patch.object(self.s,'passive_park_sample',side_effect=fresh),self.assertRaisesRegex(worker.FoldRequired,'limit'):
   self.park()
  self.assertEqual(self.s.state,'holding');self.assertIsNone(self.s.park_confirmation);self.s.motor.recording.set_stage.assert_not_called()

 def test_fresh_gripper_quantization_bin_change_does_not_reuse_old_collision_geometry(self):
  original=self.s.passive_park_sample
  def fresh():
   value=original();value['gripper']['stroke_mm']+=1
   return value
  with patch.object(self.s,'passive_park_sample',side_effect=fresh),self.assertRaisesRegex(ValueError,'gripper geometry'):
   self.park()
  self.assertEqual(self.s.state,'holding');self.assertIsNone(self.s.park_confirmation);self.assertFalse(self.s.owner_prepared)
  self.s.motor.recording.set_stage.assert_not_called();self.assertEqual(self.s.motor.sdk.mock_calls,[])

 def test_bounded_owner_origin_evidence_and_failed_logging_do_not_change_receipt(self):
  with patch('metal_armfarm_worker.print') as logged:result=self.park()
  record=json.loads(logged.call_args.args[0]);self.assertEqual(record['event'],'park_origin_commissioned')
  self.assertEqual(record['declared_target_deg'],[0.]*6);self.assertEqual(record['measured_origin_rad'],list(self.s.origin[:6]))
  self.assertTrue(record['guarded_departure']);self.assertEqual(record['stop_generation'],7);self.assertLess(len(logged.call_args.args[0]),1024)
  with patch('metal_armfarm_worker.print',side_effect=OSError('owner stderr unavailable')):again=self.park()
  self.assertEqual(again,result);self.assertEqual(self.s.state,'fold');self.assertFalse(self.s.owner_prepared)
  self.assertEqual(self.s.motor.sdk.mock_calls,[])


if __name__=='__main__':unittest.main()
