"""Offline storage/timeline tests; no cameras or CAN opened."""
import tempfile, unittest
from pathlib import Path
from metal_evidence import Evidence, read_evidence

class EvidenceTests(unittest.TestCase):
    def test_timeline_gaps_and_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);e=Evidence(root,'boot')
            e.telemetry(dict(sample_monotonic_time_second=10.,sample_unix_time_second=100.))
            e.db.execute('INSERT INTO frames(camera,request_monotonic_s,receive_monotonic_s,receive_unix_s,jpeg) VALUES (?,?,?,?,?)',('pi',9.9,10.,100.,b'jpeg'))
            e.db.commit();e.db.close()
            e=Evidence(root,'boot')
            self.assertEqual(read_evidence(root,'boot')['frames'],{'pi':1})
            self.assertIsNone(read_evidence(root,'boot',9.,'pi'))
            self.assertEqual(read_evidence(root,'boot',10.5,'pi')[1],b'jpeg')
            self.assertIsNone(read_evidence(root,'boot',11.1,'pi'))
            self.assertFalse(read_evidence(root,'boot',10.5)['stale'])
            self.assertTrue(read_evidence(root,'boot',12.)['stale'])
            self.assertEqual(e.db.execute('PRAGMA integrity_check').fetchone()[0],'ok')
            e.db.close()

if __name__=='__main__':unittest.main()
