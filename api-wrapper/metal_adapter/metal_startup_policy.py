"""Station-owned clean-start enable authorization and durable fault latch.

No SDK, controller, task, or reasoning imports. Evidence is supplied by the
native broker after its ordinary identity/calibration/ownership checks.
"""
import contextlib
import fcntl
import json
import math
import os
from pathlib import Path
import platform
import re
import stat
import tempfile
from uuid import uuid4

STATIONS=('emma-x0','emma-p0','emma-p1','emma-p2','emma-p3')
REQUIRED=('identity_healthy','calibration_healthy','feedback_fresh','stationary',
          'motors_disabled','no_owners','no_reset','no_recovery','no_emergency_stop',
          'clean_history')


@contextlib.contextmanager
def update_guard(home):
    """Exclude updater AND delegated lease claims using their existing lock."""
    path=Path(home)/'armfarm/updates/lock'
    fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK)
    try:
        info=os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or info.st_nlink!=1 or info.st_mode&0o022:raise ValueError('Owned updater lock required')
        # Canonical HardwareAuthority.claim holds this same file SH until its
        # STARTING lease is durable. EX closes the check-to-enable lease race.
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield
    finally:os.close(fd)


def _read(path):
    if path.is_symlink():raise ValueError('Linked startup policy metadata')
    fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK)
    with os.fdopen(fd,'rb') as stream:
        info=os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid() or info.st_nlink!=1
                or stat.S_IMODE(info.st_mode)!=0o600 or info.st_size>8192):raise ValueError('Private startup policy metadata required')
        def pairs(items):
            result={}
            for key,value in items:
                if key in result:raise ValueError('Duplicate startup policy metadata')
                result[key]=value
            return result
        return json.loads(stream.read(8193),object_pairs_hook=pairs)


class StartupPolicy:
    def __init__(self,root,arm,*,station=None):
        self.root=Path(root);self.arm=arm;self.station=station or platform.node()
        if arm not in ('left','right') or self.station not in STATIONS:raise ValueError('Exact station/arm required')
        self.path=self.root/('clean-startup-'+arm+'.json')

    def _parents(self):
        for item in (self.root,*self.root.parents):
            if item==self.root and not item.exists() and not item.is_symlink():continue
            info=item.lstat()
            if item.is_symlink() or info.st_mode&0o022:raise ValueError('Startup metadata parent is not controlled')
            if item==Path.home():break
        if self.root.exists() and (self.root.stat().st_uid!=os.getuid() or stat.S_IMODE(self.root.stat().st_mode)!=0o700):raise ValueError('Startup metadata directory must be private to station owner')

    @contextlib.contextmanager
    def lock(self):
        self._parents()
        try:self.root.mkdir(mode=0o700)
        except FileExistsError:pass
        else:
            directory=os.open(self.root.parent,os.O_RDONLY|os.O_DIRECTORY)
            try:os.fsync(directory)
            finally:os.close(directory)
        self._parents();path=self.path.with_suffix('.lock')
        fd=os.open(path,os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600)
        try:
            info=os.fstat(fd)
            if info.st_uid!=os.getuid() or info.st_nlink!=1 or stat.S_IMODE(info.st_mode)!=0o600:raise ValueError('Private startup lock required')
            fcntl.flock(fd,fcntl.LOCK_EX)
            yield
        finally:os.close(fd)

    def load(self):
        self._parents()
        try:value=_read(self.path)
        except FileNotFoundError:return None
        if (type(value) is not dict or set(value)!={'schema','station','arm','phase','reason','attempt','hardware_identity'}
                or value['schema']!=1 or value['station']!=self.station or value['arm']!=self.arm
                or value['phase'] not in ('clean','pending','running','latched')
                or value['reason'] not in ('clean','startup_pending','enabled','fault','interrupted','emergency_stop')
                or type(value['attempt']) is not str or len(value['attempt']) not in (0,32)
                or type(value['hardware_identity']) is not str or value['hardware_identity']!='' and re.fullmatch('[0-9a-f]{64}',value['hardware_identity']) is None):
            raise ValueError('Unknown startup policy state')
        return value

    def save(self,phase,reason,attempt='',hardware_identity=''):
        record=dict(schema=1,station=self.station,arm=self.arm,phase=phase,reason=reason,attempt=attempt,hardware_identity=hardware_identity)
        fd,name=tempfile.mkstemp(dir=self.root,prefix='.startup-')
        try:
            with os.fdopen(fd,'w') as stream:
                json.dump(record,stream,allow_nan=False);stream.flush();os.fsync(stream.fileno())
            os.replace(name,self.path)
            directory=os.open(self.root,os.O_RDONLY|os.O_DIRECTORY)
            try:os.fsync(directory)
            finally:os.close(directory)
        finally:Path(name).unlink(missing_ok=True)
        return record

    @staticmethod
    def evidence_ok(evidence):
        return (type(evidence) is dict and all(evidence.get(key) is True for key in REQUIRED)
                and type(evidence.get('hardware_identity')) is str and re.fullmatch('[0-9a-f]{64}',evidence['hardware_identity']) is not None
                and type(evidence.get('sample_age_seconds')) in (int,float)
                and math.isfinite(evidence['sample_age_seconds']) and 0<=evidence['sample_age_seconds']<=.25)

    def check(self,evidence):
        try:
            config=self.root/'clean-startup-config.json'
            if config.exists() or config.is_symlink():
                value=_read(config)
                if type(value) is not dict or set(value)!={'auto_enable_clean_startup'} or type(value['auto_enable_clean_startup']) is not bool:raise ValueError('Invalid clean startup configuration')
                if not value['auto_enable_clean_startup']:return dict(eligible=False,reason='disabled_by_owner')
            # Absent config defaults to the operator-requested clean startup policy.
            state=self.load()
            if state is not None and state['phase']!='clean':return dict(eligible=False,reason=state['reason'])
            if state is not None and state['hardware_identity'] and type(evidence) is dict and 'hardware_identity' in evidence and state['hardware_identity']!=evidence['hardware_identity']:
                return dict(eligible=False,reason='hardware_identity_changed')
            return dict(eligible=self.evidence_ok(evidence),reason='clean' if self.evidence_ok(evidence) else 'incomplete_evidence')
        except (OSError,ValueError,TypeError):return dict(eligible=False,reason='unknown_metadata')

    def begin(self,evidence):
        with self.lock():
            decision=self.check(evidence)
            if not decision['eligible']:raise ValueError('Clean startup blocked: '+decision['reason'])
            return self.save('pending','startup_pending',uuid4().hex,evidence['hardware_identity'])['attempt']

    def complete(self,attempt):
        with self.lock():
            state=self.load()
            if state is None or state['phase']!='pending' or state['attempt']!=attempt:raise ValueError('Startup attempt changed')
            self.save('running','enabled',attempt,state['hardware_identity'])

    def fault(self,reason='fault'):
        if reason not in ('fault','interrupted','emergency_stop'):raise ValueError('Unknown fault classification')
        with self.lock():
            state=self.load()
            self.save('latched',reason,hardware_identity='' if state is None else state['hardware_identity'])

    def clean_disabled(self):
        """Normal verified disable preserves a pre-existing fault/unknown latch."""
        with self.lock():
            state=self.load()
            if state is None or state['phase'] in ('clean','running'):self.save('clean','clean',hardware_identity='' if state is None else state['hardware_identity'])

    def operator_recovered(self,evidence,*,operator_confirmed):
        """Called only by the normal explicit reset after fresh disabled checks."""
        if operator_confirmed is not True or not self.evidence_ok(evidence):raise ValueError('Verified explicit operator recovery required')
        with self.lock():self.save('clean','clean',hardware_identity=evidence['hardware_identity'])
