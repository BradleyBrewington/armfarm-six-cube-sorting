"""Delayed mocked HTTP responses cannot write after owner evidence shutdown."""
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from metal_evidence import Evidence


class EvidenceShutdownTests(unittest.TestCase):
    def test_delayed_telemetry_is_ignored_after_evidence_has_stopped(self):
        evidence=Evidence.__new__(Evidence)
        evidence.lock=threading.RLock();evidence.stop_event=threading.Event();evidence.db=Mock()
        evidence.stop_event.set()
        evidence.telemetry(dict(sample_monotonic_time_second=1,sample_unix_time_second=2))
        evidence.db.execute.assert_not_called();evidence.db.commit.assert_not_called()

    def test_delayed_success_and_failure_skip_all_database_writes_after_stop(self):
        for failure in (False, True):
            with self.subTest(failure=failure):
                evidence=Evidence.__new__(Evidence)
                evidence.root=Path('/unused-owner-fixture')
                evidence.lock=threading.RLock();evidence.stop_event=threading.Event()
                evidence.db=Mock();evidence.latest={};evidence.status={}
                entered,release=threading.Event(),threading.Event()
                response=Mock()
                def read(_):
                    entered.set()
                    self.assertTrue(release.wait(2))
                    if failure:raise OSError('Delayed HTTP failure after close')
                    return b'\xff\xd8raw-camera-bytes\xff\xd9'
                response.read.side_effect=read
                opener=Mock();opener.open.return_value.__enter__=Mock(return_value=response)
                opener.open.return_value.__exit__=Mock(return_value=False)
                thread=threading.Thread(target=evidence.capture,args=('overhead','http://fixture.invalid/frame'),daemon=True)
                # Simulate the existing bounded join timing out, then a slow
                # fetch finishing only AFTER stop has closed SQLite.
                evidence.capture_threads=[Mock()]
                with patch('metal_evidence.build_opener',return_value=opener), \
                        patch('metal_evidence.shutil.disk_usage',return_value=Mock(free=2*1024**3)):
                    thread.start();self.assertTrue(entered.wait(2))
                    evidence.stop();evidence.db.close.assert_called_once_with()
                    release.set();thread.join(2)
                self.assertFalse(thread.is_alive())
                evidence.db.execute.assert_not_called();evidence.db.commit.assert_not_called()
                self.assertEqual(evidence.latest,{})


if __name__=='__main__':unittest.main()
