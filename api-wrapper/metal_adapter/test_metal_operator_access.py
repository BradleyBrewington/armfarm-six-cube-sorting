"""Hermetic explicit OS-owner operator admission; no arm/SDK/network calls."""
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
from types import SimpleNamespace
import socket
import stat
import struct
import tempfile
import unittest
from unittest.mock import Mock,patch

import metal_operator_access as access
from metal_ownership import StationOwnership
import metal_armfarm_bridge as bridge


class Peer:
 def __init__(self,uid,pid=123):self.uid,self.pid=uid,pid
 def getsockopt(self,*_):return struct.pack('3i',self.pid,self.uid,1000)


class OperatorTests(unittest.TestCase):
 def setUp(self):
  temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
  self.home=Path(temporary.name);profiles=self.home/'armfarm/profiles';profiles.mkdir(parents=True)
  updates=self.home/'armfarm/updates';updates.mkdir();self.update=updates/'lock';self.update.touch(mode=0o600)
  self.owner=StationOwnership(profiles/'ownership.json');self.owner.transition('emma-p2','dual',0)
  self.policy=dict(host='emma-p2',owner_uid=os.getuid(),enabled=True)
  self.auth=patch.object(access,'authorize',return_value=self.policy);self.auth.start();self.addCleanup(self.auth.stop)
 def request(self,operation='plan'):
  return dict(arm='left',operation=operation,operator_access=True)

 def test_normal_operator_excludes_updaters_profile_transitions_and_ordinary_commands(self):
  request=self.request()
  with access.admission(Peer(os.getuid()),request,self.owner):
   self.assertNotIn('operator_access',request)
   with self.assertRaises(BlockingIOError),self.owner.lock(False):pass
   with self.update.open('r')as file:
    with self.assertRaises(BlockingIOError):fcntl.flock(file,fcntl.LOCK_SH|fcntl.LOCK_NB)
  with self.owner.lock(False):pass
  self.assertEqual(self.owner.selection()['mode'],'dual')

 def test_pending_ordinary_work_or_update_rejects_without_wait_or_intent_removal(self):
  for context in ('ordinary','update'):
   with self.subTest(context=context),ExitStack()as stack:
    if context=='ordinary':stack.enter_context(self.owner.lock(False))
    else:
     file=stack.enter_context(self.update.open('r'));fcntl.flock(file,fcntl.LOCK_EX|fcntl.LOCK_NB)
    request=self.request()
    with self.assertRaises(BlockingIOError),access.admission(Peer(os.getuid()),request,self.owner):pass
    self.assertTrue(request['operator_access'])

 def test_all_retained_or_unknown_rental_states_fail_closed_without_release(self):
  for state in ('starting','active','ending','blocked','unknown'):
   with self.subTest(state=state),patch.object(self.owner.rental,'transition',side_effect=ValueError(state))as gate:
    request=self.request()
    with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),request,self.owner):pass
    gate.assert_called_once_with();self.assertTrue(request['operator_access'])
  with self.owner.lock(False):pass

 def test_exact_station_and_dual_profile_required(self):
  for record in (dict(station='emma-p3',mode='dual'),dict(station='emma-p2',mode='quiesced'),dict(station='emma-p2',mode='single-right')):
   with self.subTest(record=record),patch.object(self.owner,'selection',return_value=record):
    with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),self.request(),self.owner):pass

 def test_operator_reuses_active_single_and_pair_profile_boundaries(self):
  for mode in('dual','single-left','single-right','pair','quiesced'):
   for side in('left','right'):
    for operation in('plan','plan_pair','stop_pair','stage_pair','execute_pair','gripper_pair'):
     request=dict(operation=operation,arm=side,operator_access=True)
     eligible=(mode!='quiesced'and(not mode.startswith('single-')or mode=='single-'+side)
        and(operation=='plan'or mode=='pair'))
     with self.subTest(mode=mode,side=side,operation=operation),patch.object(self.owner,'selection',return_value=dict(station='emma-p2',mode=mode)):
      if eligible:
       with access.admission(Peer(os.getuid()),request,self.owner):pass
      else:
       with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),request,self.owner):pass

 def test_x0_accepts_only_commissioned_emma_identity_and_pair_actions_in_pair_mode(self):
  self.policy['host']='emma-x0'
  for station in('emma','emma-x0','emma-p2','emma-p3'):
   for mode in('dual','pair'):
    for operation in('plan','stage_pair','execute_pair','gripper_pair'):
     request=self.request(operation)
     eligible=station=='emma'and(operation=='plan'or mode=='pair')
     with self.subTest(station=station,mode=mode,operation=operation),patch.object(self.owner,'selection',return_value=dict(station=station,mode=mode)):
      if eligible:
       with access.admission(Peer(os.getuid()),request,self.owner):pass
      else:
       with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),request,self.owner):pass
       self.assertTrue(request['operator_access'])
  self.policy['host']='emma-p2'
  with patch.object(self.owner,'selection',return_value=dict(station='emma',mode='pair')):
   with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),self.request('gripper_pair'),self.owner):pass

 def test_p0_requires_exact_station_binding_and_retains_rental_exclusion(self):
  self.policy['host']='emma-p0'
  for station in ('emma-p0','emma','emma-x0','emma-p1','emma-p2','emma-p3'):
   with self.subTest(station=station),patch.object(self.owner,'selection',return_value=dict(station=station,mode='dual')):
    request=self.request()
    if station=='emma-p0':
     with access.admission(Peer(os.getuid()),request,self.owner):pass
     self.assertNotIn('operator_access',request)
    else:
     with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),request,self.owner):pass
     self.assertTrue(request['operator_access'])
  with patch.object(self.owner,'selection',return_value=dict(station='emma-p0',mode='dual')), \
       patch.object(self.owner.rental,'transition',side_effect=ValueError('retained rental')):
   request=self.request()
   with self.assertRaisesRegex(ValueError,'retained rental'),access.admission(Peer(os.getuid()),request,self.owner):pass
   self.assertTrue(request['operator_access'])

 def test_stop_retains_existing_reserved_bypass_and_never_ends_or_erases_rental(self):
  request=self.request('stop')
  with self.owner.lock(True),self.update.open('r')as file,patch.object(self.owner.rental,'transition',side_effect=AssertionError('No ownership mutation')):
   fcntl.flock(file,fcntl.LOCK_EX|fcntl.LOCK_NB)
   with access.admission(Peer(os.getuid()),request,self.owner):pass
  self.assertEqual(request,dict(arm='left',operation='stop'))
  self.assertEqual(self.owner.selection()['mode'],'dual')

 def test_stop_pair_bypasses_locks_held_by_operator_pair_action_without_rental_mutation(self):
  self.policy['host']='emma-x0'
  record=dict(station='emma',mode='pair')
  with patch.object(self.owner,'selection',return_value=record):
   with access.admission(Peer(os.getuid()),self.request('gripper_pair'),self.owner):
    # The action context owns both locks here; a normal admission would fail.
    request=dict(self.request('stop_pair'),expected_stop_generations={'left':7,'right':8})
    with patch.object(self.owner.rental,'transition',side_effect=AssertionError('No rental mutation')):
     with access.admission(Peer(os.getuid()),request,self.owner):pass
    self.assertEqual(request,dict(arm='left',operation='stop_pair',
                                 expected_stop_generations={'left':7,'right':8}))
    with self.assertRaises(BlockingIOError),self.owner.lock(False):pass
    with self.update.open('r')as file:
     with self.assertRaises(BlockingIOError):fcntl.flock(file,fcntl.LOCK_SH|fcntl.LOCK_NB)
  with self.owner.lock(False):pass

 def test_stop_pair_reserved_bypass_rejects_wrong_station_or_inactive_pair(self):
  self.policy['host']='emma-x0'
  for record in(dict(station='emma',mode='dual'),dict(station='emma',mode='quiesced'),
                dict(station='emma-p2',mode='pair'),dict(station='emma-x0',mode='pair')):
   with self.subTest(record=record),self.owner.lock(True),self.update.open('r')as file, \
        patch.object(self.owner,'selection',return_value=record), \
        patch.object(self.owner.rental,'transition',side_effect=AssertionError('No rental mutation')):
    fcntl.flock(file,fcntl.LOCK_EX|fcntl.LOCK_NB)
    request=self.request('stop_pair')
    with self.assertRaises(ValueError),access.admission(Peer(os.getuid()),request,self.owner):pass
    self.assertTrue(request['operator_access'])

 def test_ownership_hook_rejects_protected_service_and_preserves_normal_rules(self):
  request=self.request()
  with patch('metal_ownership.caller_group',return_value=self.owner.rental.group()):
   with self.assertRaisesRegex(ValueError,'Protected service'),self.owner.admit(Peer(os.getuid()),request):pass
  with patch('metal_ownership.caller_group',return_value=Path('/user.slice/operator-session.scope')):
   with self.owner.admit(Peer(os.getuid()),request):pass
   with self.assertRaisesRegex(ValueError,'Calling service'),self.owner.admit(Peer(os.getuid()),dict(operation='plan',arm='left')):pass

 def test_no_fabricated_enable_confirmation_and_no_private_rental_mix(self):
  for request in (dict(arm='left',operation='enable',operator_access=True),dict(arm='left',operation='plan',operator_access=False),dict(arm='left',operation='plan',operator_access=True,_rental={})):
   with self.assertRaises(ValueError):bridge.validate_request(request)
  value=dict(arm='left',operation='enable',operator_access=True,operator_confirmed=True)
  self.assertEqual(bridge.validate_request(value),value)
  value=dict(arm='left',operation='unpack',operator_access=True)
  self.assertEqual(bridge.validate_request(value),value)

 def test_actual_kernel_uid_not_sudo_environment_or_caller_claims(self):
  self.auth.stop()
  policy=dict(owner_uid=1000,enabled=True)
  with patch.object(access.os,'getuid',return_value=1000),patch.dict(os.environ,{'SUDO_UID':'1000','USER':'rbalakit'}):
   self.assertEqual(access.authorize(Peer(1000),policy=policy),policy)
   for peer in (Peer(1001),Peer(0),Peer(1000,pid=0)):
    with self.assertRaises(ValueError):access.authorize(peer,policy=policy)
   with self.assertRaises(ValueError):access.authorize(Peer(1000),policy=dict(policy,enabled=False))

 def test_runtime_closure_and_source_hash_include_authorization_module(self):
  from deployment.metal_release import manifest
  root=Path(__file__).resolve().parents[2]
  self.assertIn('station/metal_adapter/metal_operator_access.py',manifest(root)['files'])
  original=Path.read_bytes
  def read(path):
   if path.exists():return original(path)
   if '..' in path.parts:return b'private-commissioned-fixture'
   raise FileNotFoundError(str(path))
  with patch.object(Path,'read_bytes',read):
   self.assertIn('metal_operator_access.py',bridge.source_hashes())


@unittest.skipUnless(os.geteuid()==0,'root-owned inert filesystem fixture')
class RootPolicyTests(unittest.TestCase):
 def setUp(self):
  temporary=tempfile.TemporaryDirectory(dir='/root');self.addCleanup(temporary.cleanup)
  self.path=Path(temporary.name)/'operator-shell.json'
  self.value=dict(schema=1,host='emma-p2',owner_name='rbalakit',owner_uid=1000,enabled=True,granted_by='explicit-owner-request',granted_at=1000.)
  self.write(self.value)
 def write(self,value):self.path.write_text(json.dumps(value));self.path.chmod(0o644)
 def load(self,host='emma-p2'):
  with patch.object(access.platform,'node',return_value=host),patch.object(access.pwd,'getpwnam',return_value=SimpleNamespace(pw_uid=1000)):
   return access.load_policy(self.path)
 def test_root_owned_exact_policy_and_revocation(self):
  self.assertEqual(self.load(),self.value)
  self.value['enabled']=False;self.write(self.value);self.assertFalse(self.load()['enabled'])
 def test_x0_policy_requires_the_exact_live_host(self):
  self.value['host']='emma-x0';self.write(self.value)
  self.assertEqual(self.load('emma-x0'),self.value)
  for host in('emma-p2','emma-p3','emma-p0','other'):
   with self.subTest(host=host),self.assertRaises(ValueError):self.load(host)
  for policy_host in('emma','emma-p1','other'):
   self.write(dict(self.value,host=policy_host))
   with self.subTest(policy_host=policy_host),self.assertRaises(ValueError):self.load(policy_host)

 def test_p0_root_policy_is_exact_host_bound_and_revocable(self):
  self.value['host']='emma-p0';self.write(self.value)
  self.assertEqual(self.load('emma-p0'),self.value)
  for host in ('emma-x0','emma-p1','emma-p2','emma-p3','emma'):
   with self.subTest(host=host),self.assertRaises(ValueError):self.load(host)
  self.value['enabled']=False;self.write(self.value)
  self.assertFalse(self.load('emma-p0')['enabled'])

 def test_unknown_metadata_wrong_host_account_links_modes_fail_closed(self):
  for change in(dict(host='emma-p3'),dict(owner_uid=1001),dict(enabled=1),dict(schema=True),dict(granted_at=float('nan'))):
   self.write(dict(self.value,**change))
   with self.assertRaises(ValueError):self.load()
  self.write(self.value);self.path.chmod(0o666)
  with self.assertRaises(ValueError):self.load()
  self.path.unlink();self.path.symlink_to('/etc/passwd')
  with self.assertRaises(ValueError):self.load()


if __name__=='__main__':unittest.main()
