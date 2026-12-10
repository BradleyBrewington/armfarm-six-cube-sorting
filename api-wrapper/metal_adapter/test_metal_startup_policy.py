"""Inert clean-start authorization, durable fault history and crash fencing."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from metal_startup_policy import REQUIRED,StartupPolicy


class PolicyTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup)
        self.home=Path(temp.name);self.root=self.home/'native';self.root.mkdir(mode=0o700)
        home=patch('metal_startup_policy.Path.home',return_value=self.home);home.start();self.addCleanup(home.stop)
        self.policy=StartupPolicy(self.root,'left',station='emma-p1')
        self.evidence=dict.fromkeys(REQUIRED,True);self.evidence.update(sample_age_seconds=.01,hardware_identity='a'*64)

    def test_default_fresh_install_requires_every_explicit_actual_evidence_field(self):
        self.assertTrue(self.policy.check(self.evidence)['eligible'])
        self.assertFalse(self.policy.path.exists())
        for key in REQUIRED:
            missing=dict(self.evidence);missing.pop(key)
            self.assertFalse(self.policy.check(missing)['eligible'],key)
            missing[key]=1
            self.assertFalse(self.policy.check(missing)['eligible'],key)
        for age in (None,True,-1,.251,float('nan'),float('inf')):
            self.assertFalse(self.policy.check(dict(self.evidence,sample_age_seconds=age))['eligible'])

    def test_pending_before_enable_fences_process_crash_reboot_and_update(self):
        token=self.policy.begin(self.evidence)
        self.assertEqual(self.policy.path.stat().st_mode&0o777,0o600)
        state=json.loads(self.policy.path.read_text());self.assertEqual(state['phase'],'pending')
        restarted=StartupPolicy(self.root,'left',station='emma-p1')
        self.assertFalse(restarted.check(self.evidence)['eligible'])
        with self.assertRaises(ValueError):restarted.begin(self.evidence)
        self.policy.complete(token)
        self.assertFalse(restarted.check(self.evidence)['eligible'])

    def test_fault_and_emergency_latches_survive_normal_disable_and_new_process(self):
        for reason in ('fault','emergency_stop','interrupted'):
            self.policy.fault(reason);self.policy.clean_disabled()
            self.assertEqual(StartupPolicy(self.root,'left',station='emma-p1').check(self.evidence),dict(eligible=False,reason=reason))
            with self.assertRaises(ValueError):self.policy.operator_recovered(self.evidence,operator_confirmed=False)
            self.policy.operator_recovered(self.evidence,operator_confirmed=True)
            self.assertTrue(self.policy.check(self.evidence)['eligible'])

    def test_only_normal_verified_disable_marks_successful_running_session_clean(self):
        token=self.policy.begin(self.evidence)
        with self.assertRaises(ValueError):self.policy.complete('0'*32)
        self.policy.complete(token);self.policy.clean_disabled()
        self.assertTrue(self.policy.check(self.evidence)['eligible'])

    def test_unreadable_foreign_or_linked_metadata_is_unknown_and_never_auto_repaired(self):
        self.policy.path.write_text('bad');self.policy.path.chmod(0o600)
        self.assertFalse(self.policy.check(self.evidence)['eligible'])
        self.policy.operator_recovered(self.evidence,operator_confirmed=True)
        self.assertFalse(StartupPolicy(self.root,'left',station='emma-p0').check(self.evidence)['eligible'])
        self.policy.path.chmod(0o644)
        self.assertFalse(self.policy.check(self.evidence)['eligible'])
        self.policy.path.unlink();self.policy.path.symlink_to(self.home/'absent')
        self.assertFalse(self.policy.check(self.evidence)['eligible'])

    def test_explicit_owner_opt_out_and_invalid_config_fail_closed(self):
        config=self.root/'clean-startup-config.json';config.write_text('{"auto_enable_clean_startup":false}');config.chmod(0o600)
        self.assertEqual(self.policy.check(self.evidence)['reason'],'disabled_by_owner')
        config.write_text('{"auto_enable_clean_startup":1}')
        self.assertFalse(self.policy.check(self.evidence)['eligible'])

    def test_source_update_does_not_clear_fault_or_changed_hardware_identity(self):
        token=self.policy.begin(self.evidence);self.policy.complete(token);self.policy.clean_disabled()
        changed=dict(self.evidence,hardware_identity='b'*64)
        self.assertFalse(self.policy.check(changed)['eligible'])
        self.policy.fault()
        self.assertFalse(self.policy.check(changed)['eligible'])
        self.policy.operator_recovered(changed,operator_confirmed=True)
        self.assertTrue(self.policy.check(changed)['eligible'])


if __name__=='__main__':unittest.main()
