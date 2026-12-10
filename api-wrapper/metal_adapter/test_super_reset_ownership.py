"""Authenticated reset admission shares the canonical lease exclusion lock."""
import fcntl
import os
from pathlib import Path, PurePosixPath
import tempfile
import unittest
from unittest.mock import Mock, patch

from metal_ownership import StationOwnership


class SuperResetOwnershipTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name) / 'armfarm'
        (root / 'profiles').mkdir(parents=True)
        (root / 'updates').mkdir(mode=0o700)
        self.updater = root / 'updates/lock'
        self.updater.touch(mode=0o600)
        self.owner = StationOwnership(root / 'profiles/ownership.json')
        self.owner.transition('trial', 'dual', 0)
        self.request = dict(operation='super_reset', arm='left')
        self.parent = PurePosixPath(f'/user.slice/user-{os.getuid()}.slice/user@{os.getuid()}.service/app.slice')

    def test_monitor_holds_updater_exclusively_and_profile_until_reset_finishes(self):
        group = self.parent / 'armfarm-monitor-trial-left.service'
        with patch('metal_ownership.caller_group', return_value=group), \
                patch.object(self.owner.rental, 'legacy') as legacy:
            with self.owner.admit(None, self.request):
                with self.updater.open('r') as other:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(other, fcntl.LOCK_SH | fcntl.LOCK_NB)
                with self.assertRaises(BlockingIOError):
                    with self.owner.lock(True):
                        pass
            legacy.assert_not_called()
        with self.updater.open('r') as other:
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_existing_lease_admission_blocks_reset_before_profile_admission(self):
        with self.updater.open('r') as lease:
            fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
            with patch.object(self.owner, 'lock') as profile:
                with self.assertRaises(BlockingIOError):
                    with self.owner.admit(None, self.request):
                        pass
                profile.assert_not_called()

    def test_agent_protected_service_and_wrong_member_cannot_reset(self):
        groups = ('armfarm-agent-trial-left.service', 'armfarm-monitor-trial-right.service', 'unrelated.service')
        for name in groups:
            with self.subTest(name=name), patch('metal_ownership.caller_group', return_value=self.parent/name):
                with self.assertRaises(ValueError):
                    with self.owner.admit(None, self.request):
                        pass

    def test_linked_or_writable_update_lock_is_rejected(self):
        self.updater.chmod(0o664)
        with self.assertRaises(ValueError):
            with self.owner.admit(None, self.request):
                pass
        self.updater.chmod(0o600)
        alias = self.updater.with_name('alias')
        os.link(self.updater, alias)
        with self.assertRaises(ValueError):
            with self.owner.admit(None, self.request):
                pass
