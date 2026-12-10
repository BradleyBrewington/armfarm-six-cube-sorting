"""Explicit root opt-in for trusted native-owner interactive operator requests.

This trusts the effective kernel UID after ordinary OS sudo authorization. It
cannot and does not claim to recover the original SSH identity after full sudo.
No SUDO_UID, caller-supplied username, token, socket ACL or cgroup impersonation.
"""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import platform
import pwd
import socket
import stat
import struct
import time

if __package__:
 from .metal_ownership import flock_with_retry
else:
 from metal_ownership import flock_with_retry

POLICY=Path('/etc/armfarm-native/operator-shell.json')
# Exact commissioned host/station bindings; no configurable or blanket aliases.
STATION_IDS={'emma-x0':'emma','emma-p0':'emma-p0','emma-p2':'emma-p2','emma-p3':'emma-p3'}
HOSTS=tuple(STATION_IDS)


def load_policy(path=POLICY):
 for item in(path,*path.parents):
  info=item.lstat()
  if stat.S_ISLNK(info.st_mode)or info.st_uid!=0 or info.st_mode&0o022:
   raise ValueError('Root-controlled operator policy required')
 info=path.stat()
 if not stat.S_ISREG(info.st_mode)or info.st_nlink!=1 or stat.S_IMODE(info.st_mode)!=0o644 or info.st_size>8192:
  raise ValueError('Bounded regular operator policy required')
 def pairs(items):
  value={}
  for key,item in items:
   if key in value:raise ValueError('Duplicate operator policy field')
   value[key]=item
  return value
 value=json.loads(path.read_bytes(),object_pairs_hook=pairs)
 if(type(value)is not dict or set(value)!={'schema','host','owner_name','owner_uid','enabled','granted_by','granted_at'}
    or type(value['schema'])is not int or value['schema']!=1 or value['host']not in HOSTS or value['host']!=platform.node()
    or value['owner_name']!='rbalakit' or type(value['owner_uid'])is not int or value['owner_uid']<=0
    or type(value['enabled'])is not bool or type(value['granted_by'])is not str or not 1<=len(value['granted_by'])<=120
    or type(value['granted_at'])not in(int,float)or not 0<value['granted_at']<10**11):
  raise ValueError('Exact per-host native-owner opt-in required')
 if pwd.getpwnam(value['owner_name']).pw_uid!=value['owner_uid']:raise ValueError('Native owner account changed')
 return value


def authorize(connection,*,policy=None):
 value=load_policy()if policy is None else policy
 pid,uid,_=struct.unpack('3i',connection.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,struct.calcsize('3i')))
 if pid<=0 or uid!=os.getuid()or uid!=value['owner_uid']or value['enabled']is not True:
  raise ValueError('Explicit native-owner operator permission required')
 return value


@contextmanager
def admission(connection,request,ownership):
 value=authorize(connection)
 if request.get('operator_access')is not True or '_rental'in request:raise ValueError('Separate explicit owner operator intent required')
 # The ordinary Stop path is deliberately reserved and lock-free. It is an
 # explicit emergency hold, not lease termination or permission to erase owners.
 if request['operation']=='stop':
  request.pop('operator_access');yield;return
 if request['operation']=='stop_pair':
  # An operator pair action holds the normal locks until its receipt is final.
  # Read the atomically replaced profile without waiting on the action we stop.
  record=ownership.selection()
  if record['station']!=STATION_IDS.get(value['host']):
   raise ValueError('Operator request belongs to another physical station')
  if record['mode']!='pair':raise ValueError('Pair operation requires the active pair profile')
  request.pop('operator_access');yield;return
 if request['operation'] in ('observe','capabilities','telemetry'):
  record=ownership.selection()
  if record['station']!=STATION_IDS.get(value['host']):
   raise ValueError('Operator request belongs to another physical station')
  request.pop('operator_access');yield;return
 path=ownership.path.parent.parent/'updates/lock'
 fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK)
 try:
  info=os.fstat(fd)
  if not stat.S_ISREG(info.st_mode)or info.st_uid!=os.getuid()or info.st_nlink!=1 or info.st_mode&0o022:
   raise ValueError('Existing owner-controlled updater lock required')
  flock_with_retry(fd,fcntl.LOCK_EX)
  with ownership.lock(True):
   record=ownership.selection()
   side=request['arm'];mode=record['mode']
   if record['station']!=STATION_IDS.get(value['host']):
    raise ValueError('Operator request belongs to another physical station')
   operation=request['operation']
   if operation in('plan_pair','stop_pair','stage_pair','execute_pair','gripper_pair')and mode!='pair':
    raise ValueError('Pair operation requires the active pair profile')
   if mode=='quiesced'or mode.startswith('single-')and mode!='single-'+side:
    raise ValueError('Operator request is outside the active physical profile')
   ownership.rental.transition()  # No active/starting/ending/blocked/unknown leases.
   request.pop('operator_access')
   yield
 finally:os.close(fd)
