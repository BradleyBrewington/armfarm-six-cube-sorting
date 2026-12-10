"""Opt-in protected service delegation and a broker-owned lease watchdog.

Only operator-selected canonical lease files are read. The watchdog never
initializes hardware or edits those leases. Its only actuator-facing dependency
is an injected conditional stop callback for an already admitted lease.

Delegation ``station`` names the native ownership profile (for example emma);
``station_id`` names the canonical physical station (for example emma-x0).
Those identities are deliberately validated against different authorities.
"""
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import stat
import tempfile
import threading
import time
from uuid import UUID
from protected_rental.lease_renewal import effective_owner


SERVICE = 'armfarm-protected-station.service'
READS = frozenset(('observe', 'capabilities', 'telemetry', 'camera_frame', 'project_pixel'))
MOTIONS = frozenset(('move', 'gripper', 'park', 'unpack'))
ACTIONS = MOTIONS | {'plan'}
ALLOWED = READS | ACTIONS | {'stop', '_rental_prepare'}
CONTEXT = frozenset(('session_id', 'generation', 'profile_generation', 'boot_id'))
BUSY = frozenset(('starting', 'active', 'ending', 'blocked'))


class RentalDenied(ValueError):
    pass


def ident(value):
    return isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}', value)


def boot_id():
    return str(UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip()))


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def controlled(path, *, missing=False):
    path = Path(path)
    if not path.is_absolute() or '..' in path.parts:
        raise ValueError('Rental authority paths must be absolute without traversal')
    for part in (path, *path.parents):
        if part.is_symlink(): raise ValueError('Rental authority paths must not contain links')
        if part.exists():
            info = part.stat()
            if info.st_uid not in (0, os.getuid()): raise ValueError('Rental authority has an unknown owner')
            if info.st_mode & 0o022 and not (part == Path('/tmp') and info.st_mode & stat.S_ISVTX):
                raise ValueError('Rental authority must not be group/world writable')
    if not missing and not path.is_file(): raise ValueError('Rental authority is unavailable')
    return path


def read_json(path):
    path = controlled(path)
    if path.stat().st_size > 65536: raise ValueError('Rental authority exceeds its bound')
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result: raise ValueError('Duplicate rental authority field')
            result[key] = value
        return result
    return json.loads(path.read_bytes(), object_pairs_hook=pairs,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite authority value')))


def atomic(path, value):
    controlled(path, missing=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as output:
        temporary = Path(output.name)
        try:
            output.write(encode(value)); output.flush(); os.fsync(output.fileno())
        except BaseException:
            temporary.unlink(missing_ok=True); raise
    temporary.chmod(0o600)
    os.replace(temporary, path)
    descriptor = os.open(path.parent, os.O_DIRECTORY)
    try: os.fsync(descriptor)
    finally: os.close(descriptor)


class RentalAdmission:
    def __init__(self, guard, arm, context, operation):
        self.guard, self.arm = guard, arm
        self.context, self.operation = deepcopy(context), operation

    def check(self):
        try: return self.guard.validate(self.arm, self.context, self.operation)
        except (ValueError, OSError): raise RentalDenied('Rental lease or authority is no longer admissible') from None

    def arm_watchdog(self, expected_stop_generation):
        try: self.guard.arm(self.arm, self.context, self.operation, expected_stop_generation)
        except (ValueError, OSError): raise RentalDenied('Rental watch registration is not confirmed') from None

    def uncertain(self):
        self.guard.uncertain(self.arm, self.context)

    def stop(self, current_generation, conditional_stop):
        try: return self.guard.stop(self.arm, self.context, current_generation, conditional_stop)
        except (ValueError, OSError):
            self.uncertain()
            raise RentalDenied('Rental stop requires ownership reconciliation') from None


class RentalGuard:
    """Every profile selector discovers the same adjacent operator authority.

    Watch registration and conditional stop decisions share a process mutex.
    A late watchdog snapshot therefore cannot replace or stop a newly registered
    lease. Native stop-generation comparison supplies a second independent fence.
    """
    def __init__(self, owner_path, selection, *, clock=time.time, boot=boot_id):
        self.path = Path(owner_path).absolute().with_name('rental-delegation.json')
        self.journal = self.path.with_name('rental-watchdog.json')
        self.selection, self.clock, self.boot = selection, clock, boot
        self.mutex = threading.RLock()
        self.state = None
        self.invalid = False
        self.writer = False

    def config(self):
        if not self.path.exists() and not self.path.is_symlink(): return None
        controlled(self.path, missing=True)
        value = read_json(self.path)
        if (type(value) is not dict or set(value) != {'version', 'station', 'station_id', 'boot_id', 'profile_generation', 'service', 'leases'}
                or type(value['version']) is not int or value['version'] != 1 or value['service'] != SERVICE
                or not isinstance(value['station'], str) or not re.fullmatch('[a-z0-9][a-z0-9-]{0,55}', value['station'])
                or not isinstance(value['station_id'], str) or not re.fullmatch('[a-z0-9][a-z0-9-]{0,55}', value['station_id'])
                or type(value['profile_generation']) is not int or value['profile_generation'] < 1
                or type(value['leases']) is not dict or not value['leases'] or set(value['leases']) - {'left', 'right'}):
            raise ValueError('Invalid rental delegation')
        if not isinstance(value['boot_id'], str) or str(UUID(value['boot_id'])) != value['boot_id']:
            raise ValueError('Invalid rental boot identity')
        for side, name in value['leases'].items():
            if not isinstance(name, str): raise ValueError('Invalid canonical lease path')
            path = controlled(name, missing=True)
            if path.name != 'lease.json' or path.parent.name != side:
                raise ValueError('Rental lease path must select its fixed canonical side')
        return value

    def _lease(self, station_id, arm, name):
        path = controlled(name, missing=True)
        if not path.exists():
            history = path.parent / 'owners'
            if history.exists() and any(history.iterdir()):
                raise ValueError('A previously used canonical lease is missing')
            return None  # Explicitly configured side, before its first claim.
        value = read_json(path)
        required = {'station_id', 'arm', 'session_id', 'generation', 'expires_at', 'status'}
        if (type(value) is not dict or not required <= set(value) or set(value) - required - {'expiry_attempted'}
                or value['station_id'] != station_id or value['arm'] != arm
                or not ident(value['session_id']) or not ident(value['generation'])
                or not finite(value['expires_at']) or value['status'] not in BUSY | {'ended'}
                or 'expiry_attempted' in value and type(value['expiry_attempted']) is not bool):
            raise ValueError('Invalid canonical rental ownership')
        return value

    def _state(self, *, readonly=False):
        try:
            if self.journal.exists() or self.journal.is_symlink():
                controlled(self.journal)
                value = read_json(self.journal)
            else:
                value = dict(version=1, known={}, entries={})
            if (type(value) is not dict or set(value) != {'version', 'known', 'entries'} or value['version'] != 1
                    or type(value['known']) is not dict or type(value['entries']) is not dict
                    or set(value['known']) - {'left', 'right'} or set(value['entries']) - {'left', 'right'}):
                raise ValueError('Invalid native rental watch journal')
            for side, known in value['known'].items():
                if type(known) is not dict or set(known) != {'station_id', 'path'} or not ident(known['station_id']):
                    raise ValueError('Invalid remembered rental authority')
                path = controlled(known['path'], missing=True)
                if path.name != 'lease.json' or path.parent.name != side: raise ValueError('Invalid remembered side')
            for side, entry in value['entries'].items():
                if (type(entry) is not dict or set(entry) != {'context', 'stop_generation', 'expires_at', 'state', 'quarantined', 'stop_attempted'}
                        or type(entry['context']) is not dict or set(entry['context']) != CONTEXT
                        or not ident(entry['context']['session_id']) or not ident(entry['context']['generation'])
                        or type(entry['context']['profile_generation']) is not int or entry['context']['profile_generation'] < 1
                        or not isinstance(entry['context']['boot_id'], str)
                        or str(UUID(entry['context']['boot_id'])) != entry['context']['boot_id']
                        or type(entry['stop_generation']) is not int or entry['stop_generation'] < 0
                        or not finite(entry['expires_at']) or entry['state'] not in ('active', 'held', 'blocked')
                        or type(entry['quarantined']) is not bool or type(entry['stop_attempted']) is not bool
                        or side not in value['known']):
                    raise ValueError('Invalid native rental watch entry')
            if self.writer and self.state is not None and encode(value) != encode(self.state):
                raise ValueError('Rental watch journal changed outside the broker')
            if readonly:
                if self.invalid: raise ValueError('Rental watch journal needs reconciliation')
                return value
            if not self.writer:
                # Profile selectors are readers, not the broker's watch writer.
                # They must see legitimate new receipts from the running broker.
                self.state = value; self.invalid = False
            elif self.state is None:
                self.state = value
            if self.invalid: raise ValueError('Rental watch journal needs reconciliation')
            return self.state
        except Exception:
            if not readonly:
                self.invalid = True
                if self.state is None: self.state = dict(version=1, known={}, entries={})
            raise ValueError('Rental watch journal needs reconciliation') from None

    def _save(self):
        self.writer = True
        try:
            atomic(self.journal, self.state)
            self.invalid = False
        except Exception:
            self.invalid = True
            for entry in self.state['entries'].values(): entry['quarantined'] = True
            raise

    def _remember(self, config):
        state = self._state()
        known = {side: dict(station_id=config['station_id'], path=name) for side, name in config['leases'].items()}
        # Do not silently replace the authority of an unresolved older watch.
        for side, previous in state['known'].items():
            if side in known and known[side] != previous:
                entry = state['entries'].get(side)
                lease = self._lease(previous['station_id'], side, previous['path'])
                if lease is None and entry: raise ValueError('Previously admitted canonical ownership is missing')
                if lease and lease['status'] != 'ended' or entry and (entry['state'] == 'active' or entry['quarantined']):
                    raise ValueError('Previous canonical rental authority is unresolved')
        merged = {**state['known'], **known}
        if merged != state['known']:
            state['known'] = merged; self._save()

    @staticmethod
    def group():
        uid = os.getuid()
        return PurePosixPath(f'/user.slice/user-{uid}.slice/user@{uid}.service/app.slice') / SERVICE

    def validate(self, arm, context, operation):
        if operation not in ALLOWED or type(context) is not dict or set(context) != CONTEXT:
            raise ValueError('Rental context or operation is not permitted')
        if not ident(context['session_id']) or not ident(context['generation']): raise ValueError('Invalid rental lease identity')
        config = self.config()
        if config is None or arm not in config['leases']: raise ValueError('Rental service has no delegation')
        selected = self.selection()
        if selected['station'] != config['station']: raise ValueError('Rental station identity changed')
        lease = self._lease(config['station_id'], arm, config['leases'][arm])
        if not lease or any(lease[key] != context[key] for key in ('session_id', 'generation')):
            raise ValueError('Rental request does not own the canonical side')
        if (type(context['profile_generation']) is not int or context['profile_generation'] != config['profile_generation']
                or context['boot_id'] != config['boot_id']):
            raise ValueError('Rental context does not match its configured authority')
        if operation == 'stop':
            if lease['status'] not in BUSY: raise ValueError('Rental stop has no retained owner')
            return config, lease
        if (context['boot_id'] != self.boot() or context['profile_generation'] != selected['generation']
                or selected['mode'] not in ('dual', 'single-' + arm)
                or lease['status'] != ('starting' if operation == '_rental_prepare' else 'active')
                or not finite(self.clock()) or lease['expires_at'] <= self.clock()):
            raise ValueError('Rental lease, boot or profile is not active')
        with self.mutex:
            state = self._state()
            entry = state['entries'].get(arm)
            if entry and entry['quarantined'] and operation not in READS:
                raise ValueError('Native rental closeout requires reconciliation')
        return config, lease

    def prepare_predecessor(self, arm, predecessor, generation, *, owner_park=None, successor=None):
        """Read-only clean predecessor proof, called under native admission."""
        if type(generation) is not int or generation < 0:
            raise ValueError('Exact preparation Stop generation required')
        config = self.config(); selected = self.selection()
        if (config is None or arm not in config['leases'] or config['boot_id'] != self.boot()
                or selected['station'] != config['station'] or selected['generation'] != config['profile_generation']
                or selected['mode'] not in ('dual', 'single-' + arm)):
            raise ValueError('Preparation authority changed')
        with self.mutex:
            state = self._state(); entry = state['entries'].get(arm)
            if predecessor is None:
                if entry is not None:
                    raise ValueError('Known predecessor cannot be omitted')
                return
            if (type(predecessor) is not dict or set(predecessor) != {'session_id', 'generation', 'expires_at'}
                    or not ident(predecessor['session_id']) or not ident(predecessor['generation'])
                    or not finite(predecessor['expires_at']) or entry is None
                    or entry['state'] != 'held' or entry['quarantined'] or not entry['stop_attempted']
                    or entry['expires_at'] != predecessor['expires_at']
                    or any(entry['context'][key] != predecessor[key] for key in ('session_id', 'generation'))
                    or entry['context']['profile_generation'] > config['profile_generation']
                    or state['known'].get(arm) != dict(station_id=config['station_id'],path=config['leases'][arm])):
                raise ValueError('No exact clean held predecessor')
            owner = Path(config['leases'][arm]).parent / 'owners' / (hashlib.sha256(predecessor['session_id'].encode()).hexdigest() + '.json')
            original = read_json(owner)
            expected = dict(station_id=config['station_id'], arm=arm, **predecessor)
            if effective_owner(owner.parent.parent, original, predecessor['expires_at']) != expected:
                raise ValueError('Immutable predecessor ownership proof differs')
            if (entry['context']['profile_generation'] < config['profile_generation']
                    or entry['context']['boot_id'] != config['boot_id'] or entry['stop_generation'] != generation):
                # A fresh owner-enabled worker can replace an ended historical
                # hold across an earlier profile/boot, never its lease/history.
                # Only the broker supplies this
                # local callback; no request field can attest to a live park.
                lease = self._lease(config['station_id'], arm, config['leases'][arm])
                if successor is None:
                    clean_authority = (lease is not None and lease['status'] == 'ended'
                        and all(lease[key] == predecessor[key] for key in ('session_id','generation','expires_at')))
                else:
                    clean_authority = (lease is not None and lease['status'] == 'starting'
                        and all(lease[key] == successor[key] for key in ('session_id','generation','expires_at'))
                        and lease['session_id'] != predecessor['session_id'])
                if (not clean_authority or generation < entry['stop_generation']
                        or not callable(owner_park) or owner_park() is not True):
                    raise ValueError('Historical predecessor requires a current owner-prepared park')

    def reconcile_ended_hold(self, arm, generation, *, held_proof):
        """Broker-only metadata repair; never changes canonical ownership/history.

        The callback is a live broker attestation, not a request field. It is
        repeated immediately before publishing the new watchdog generation.
        """
        with self.mutex:
            config = self.config(); selected = self.selection()
            if (config is None or arm not in config['leases'] or config['boot_id'] != self.boot()
                    or selected['station'] != config['station'] or selected['generation'] != config['profile_generation']
                    or selected['mode'] not in ('dual', 'single-' + arm)):
                raise ValueError('Ended handoff authority changed')
            state = self._state(); entry = state['entries'].get(arm)
            lease = self._lease(config['station_id'], arm, config['leases'][arm])
            if (lease is None or lease['status'] != 'ended' or entry is None
                    or entry['state'] != 'held' or entry['quarantined'] or not entry['stop_attempted']
                    or entry['context']['boot_id'] != config['boot_id']
                    or entry['context']['profile_generation'] != config['profile_generation']
                    or type(generation) is not int or generation < entry['stop_generation']):
                raise ValueError('Only a clean ended current-boot held predecessor can reconcile')
            predecessor = {key:lease[key] for key in ('session_id','generation','expires_at')}
            # Reuse every ordinary immutable owner/context/path check. Supplying
            # the recorded generation keeps the special parked successor path out.
            self.prepare_predecessor(arm, predecessor, entry['stop_generation'])
            if not callable(held_proof) or held_proof() is not True:
                raise ValueError('Current broker-owned Stop hold is unconfirmed')
            previous = entry['stop_generation']
            if previous != generation:
                entry['stop_generation'] = generation
                self._save()
            return dict(changed=previous != generation, previous_stop_generation=previous,
                        stop_generation=generation)

    def prepare(self, arm, context, expires_at, predecessor, generation, *, owner_park=None):
        config, lease = self.validate(arm, context, '_rental_prepare')
        if not finite(expires_at) or lease['expires_at'] != expires_at:
            raise ValueError('New canonical preparation deadline changed')
        owners = Path(config['leases'][arm]).parent / 'owners'
        current = owners / (hashlib.sha256(context['session_id'].encode()).hexdigest() + '.json')
        if read_json(current) != dict(station_id=config['station_id'],arm=arm,
                session_id=context['session_id'],generation=context['generation'],expires_at=expires_at):
            raise ValueError('Immutable new ownership proof differs')
        if predecessor is None and any(path != current for path in owners.iterdir()):
            raise ValueError('First-tenant preparation cannot omit prior ownership history')
        self.prepare_predecessor(arm, predecessor, generation, owner_park=owner_park,
                                 successor=dict(context, expires_at=expires_at))
        return config, lease

    def admission(self, arm, context, operation):
        self.validate(arm, context, operation)
        return RentalAdmission(self, arm, context, operation)

    def profile(self):
        """Sanitized, current delegation contract; never a hardware readiness claim."""
        try:
            config = self.config()
            if config is None: return None
            selected = self.selection()
            if (selected['station'] != config['station'] or selected['generation'] != config['profile_generation']
                    or config['boot_id'] != self.boot() or selected['mode'] not in ('dual', 'single-left', 'single-right')):
                return None
            arms = sorted(side for side in config['leases'] if selected['mode'] in ('dual', 'single-' + side))
            if not arms: return None
            with self.mutex:
                try:
                    state = self._state(readonly=True)
                    blocked = sorted(side for side in config['leases']
                                     if state['entries'].get(side, {}).get('quarantined', False))
                except (ValueError, OSError, KeyError, TypeError):
                    blocked = sorted(config['leases'])
            return dict(protocol_version=1, profile_generation=selected['generation'], boot_id=config['boot_id'],
                        arms=arms, blocked_arms=blocked)
        except (ValueError, OSError, KeyError, TypeError):
            return None

    def legacy(self, arm, operation):
        with self.mutex:
            config = self.config(); state = self._state()
            sides = set(config['leases']) if config else set()
            for side, known in state['known'].items():
                lease = self._lease(known['station_id'], side, known['path'])
                entry = state['entries'].get(side)
                if lease is None and entry: raise ValueError('Previously admitted canonical ownership is missing')
                if lease and lease['status'] != 'ended' or entry and (entry['state'] == 'active' or entry['quarantined']): sides.add(side)
            if arm in sides or operation in ('plan_pair', 'stage_pair', 'execute_pair', 'stop_pair') and sides:
                raise ValueError('This physical side is delegated to the protected service')

    def transition(self):
        with self.mutex:
            config = self.config(); state = self._state()
            known = dict(state['known'])
            if config: known.update({side: dict(station_id=config['station_id'], path=name) for side, name in config['leases'].items()})
            for side, item in known.items():
                lease = self._lease(item['station_id'], side, item['path'])
                entry = state['entries'].get(side)
                if lease is None and entry: raise ValueError('Previously admitted canonical ownership is missing')
                if lease and lease['status'] != 'ended' or entry and (entry['state'] == 'active' or entry['quarantined']):
                    raise ValueError('Reconcile canonical rental ownership before profile transition')

    def arm(self, arm, context, operation, expected_stop_generation):
        if type(expected_stop_generation) is not int or expected_stop_generation < 0:
            raise ValueError('Rental actions require an explicit native stop generation')
        with self.mutex:
            config, lease = self.validate(arm, context, operation)
            self._remember(config)
            previous = self.state['entries'].get(arm)
            owner = Path(config['leases'][arm]).parent / 'owners' / (hashlib.sha256(lease['session_id'].encode()).hexdigest() + '.json')
            if owner.exists():
                proof = effective_owner(owner.parent.parent, read_json(owner), lease['expires_at'])
                if proof != {key:lease[key] for key in ('station_id','arm','session_id','generation','expires_at')}:
                    raise ValueError('Immutable rental owner proof differs')
            if previous and previous['context'] == context and previous['expires_at'] != lease['expires_at']:
                if lease['expires_at'] < previous['expires_at']:
                    raise ValueError('Lease deadline regressed')
                if not owner.exists():
                    raise ValueError('Renewal lost its immutable owner proof')
            if previous and previous['context'] != context and (previous['state'] != 'held' or previous['quarantined']):
                raise ValueError('Previous admitted rental is not confirmed held')
            self.state['entries'][arm] = dict(context=deepcopy(context), stop_generation=expected_stop_generation,
                expires_at=lease['expires_at'], state='active', quarantined=False, stop_attempted=False)
            self._save()  # No worker dispatch can occur without this durable registration.

    def note_stop(self, arm, context, response):
        if not response.get('ok') or response.get('result', {}).get('hold_confirmed') is not True: return
        generation = response['result'].get('stop_generation')
        if type(generation) is not int or generation < 0: return
        with self.mutex:
            try: self._state()
            except ValueError: pass
            entry = self.state['entries'].get(arm)
            if entry is None or entry['context'] != context: return
            entry.update(state='held', stop_generation=generation, quarantined=False, stop_attempted=True)
            self._save()

    def stop(self, arm, context, current_generation, conditional_stop):
        """Final owner check and stop fence share the watch-registration mutex."""
        with self.mutex:
            config, lease = self.validate(arm, context, 'stop')
            verified = True
            try: state = self._state()
            except ValueError:
                verified = False
                state = self.state
                if not state or arm not in state['entries']:
                    raise ValueError('Cannot identify the admitted native rental owner')
            entry = state['entries'].get(arm)
            handoff = entry is not None and entry['context'] != context
            register = entry is None or handoff
            if handoff:
                selected = self.selection()
                if (not verified or entry['state'] != 'held' or entry['quarantined']
                        or not entry['stop_attempted']
                        or state['known'].get(arm) != dict(station_id=config['station_id'],path=config['leases'][arm])
                        or context['boot_id'] != self.boot()
                        or selected['generation'] != context['profile_generation']
                        or selected['mode'] not in ('dual','single-' + arm)):
                    raise ValueError('A different unresolved rental owns this native side')
            generation = current_generation()
            if type(generation) is not int or generation < 0:
                raise ValueError('Native stop generation is unavailable')
            if handoff and generation < entry['stop_generation']:
                raise ValueError('Native stop generation regressed behind the held predecessor')
            journal_error = False
            if register:
                # A new lease may End before issuing any motion. Its exclusively
                # held predecessor is not the current canonical owner. Register
                # the actual owner under the SAME mutex as final Stop fencing.
                state['entries'][arm] = dict(context=deepcopy(context),stop_generation=generation,
                    expires_at=lease['expires_at'],state='active',quarantined=False,stop_attempted=False)
                try:
                    state['known'][arm] = dict(station_id=config['station_id'],path=config['leases'][arm])
                    self._save()
                except Exception:journal_error=True
            self.validate(arm,context,'stop')
            try:result = conditional_stop(generation)
            except Exception:
                if register:
                    state['entries'][arm].update(state='blocked',quarantined=True,stop_attempted=True)
                    try:self._save()
                    except Exception:pass
                raise
            if journal_error:
                # A failed journal must not suppress this known owner's Stop,
                # or turn its successful hold into an unproven clean handoff.
                state['entries'][arm].update(state='blocked',quarantined=True,stop_attempted=True)
                try:self._save()
                except Exception:pass
                raise ValueError('Native Stop attempted; rental handoff journal requires reconciliation')
            if register and (not isinstance(result,dict) or result.get('hold_confirmed') is not True):
                state['entries'][arm].update(state='blocked',quarantined=True,stop_attempted=True)
                self._save()
            # Do not let a later registration race an old successful ACK update.
            self.note_stop(arm, context, dict(ok=True, result=result))
            return result

    def uncertain(self, arm, context):
        with self.mutex:
            try: self._state()
            except ValueError: pass
            entry = self.state['entries'].get(arm)
            if entry and entry['context'] == context and entry['state'] == 'active':
                entry['quarantined'] = True
                try: self._save()
                except OSError: pass

    def owner_recovered(self, arm, request, response):
        if (request['operation'] not in ('disable', 'reset_broker', 'super_reset') or response.get('ok') is not True
                or response.get('result', {}).get('disabled') is not True): return
        with self.mutex:
            try: self._state()
            except ValueError: pass
            entry = self.state['entries'].get(arm)
            if entry:
                entry.update(state='held', quarantined=False, stop_attempted=True); self._save()

    def step(self, stop_once):
        """One metadata-only scan; stop only previously admitted expired/unknown work."""
        with self.mutex:
            bad = False
            try:
                config = self.config()
                self._state()
                if config: self._remember(config)
            except Exception:
                bad = True; config = None
                if self.state is None: self.state = dict(version=1, known={}, entries={})
            for arm, entry in self.state['entries'].items():
                if entry['state'] != 'active' or entry['stop_attempted']: continue
                try:
                    if bad or config is None: raise ValueError('Rental authority unavailable')
                    _, lease = self.validate(arm, entry['context'], 'move')
                    if lease['expires_at'] != entry['expires_at']:
                        owner = Path(config['leases'][arm]).parent / 'owners' / (hashlib.sha256(lease['session_id'].encode()).hexdigest() + '.json')
                        if lease['expires_at'] < entry['expires_at']:
                            raise ValueError('Lease deadline regressed')
                        proof = effective_owner(owner.parent.parent, read_json(owner), lease['expires_at'])
                        if proof != {key:lease[key] for key in ('station_id','arm','session_id','generation','expires_at')}:
                            raise ValueError('Immutable rental owner proof differs')
                        entry['expires_at'] = lease['expires_at']; self._save()
                    continue
                except Exception:
                    pass
                entry.update(state='blocked', quarantined=True, stop_attempted=True)
                try: self._save()
                except Exception: pass  # An unavailable journal must not suppress the stop.
                try:
                    # Caller must compare this generation atomically before
                    # changing a stop marker. Never take the normal motion lock.
                    result = stop_once(arm, entry['stop_generation'])
                    if isinstance(result, dict) and result.get('confirmed') is True:
                        entry['state'] = 'held'
                except Exception:
                    pass
                try: self._save()
                except Exception: pass
