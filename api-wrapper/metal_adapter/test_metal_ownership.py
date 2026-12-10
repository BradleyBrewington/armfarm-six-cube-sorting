import os
from pathlib import Path, PurePosixPath
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import uuid

from metal_ownership import caller_group, StationOwnership


class OwnershipTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.record = StationOwnership(Path(tmp.name) / "owner.json")
        self.station = "trial-" + uuid.uuid4().hex[:12]

    def test_transition_waits_for_admitted_work_and_revokes_old_owner(self):
        record = self.record
        record.transition(self.station, "dual", 0)
        uid = os.getuid()
        group = PurePosixPath(f"/user.slice/user-{uid}.slice/user@{uid}.service/app.slice")
        with patch("metal_ownership.caller_group", return_value=group / f"armfarm-agent-{self.station}-left.service"):
            with self.assertRaises(ValueError), record.admit(None, dict(operation="stop_pair", arm="left")):
                pass
            with record.admit(None, dict(operation="move", arm="left")):
                with self.assertRaises(BlockingIOError):
                    record.transition(self.station, "quiesced", 1)
            with self.assertRaises(ValueError), record.admit(None, dict(operation="move", arm="right")):
                pass
            record.transition(self.station, "quiesced", 1)
            with record.admit(None, dict(operation="stop", arm="right")):
                pass
            record.transition(self.station, "pair", 2)
            with self.assertRaises(ValueError), record.admit(None, dict(operation="move", arm="left")):
                pass
            with self.assertRaises(ValueError):
                record.transition(self.station, "quiesced", 1)

    def test_paired_execution_requires_pair_mode_and_its_own_service(self):
        uid = os.getuid()
        parent = PurePosixPath(f"/user.slice/user-{uid}.slice/user@{uid}.service/app.slice")
        for mode in ("dual", "single-left", "single-right", "quiesced", "pair"):
            record = StationOwnership(self.record.path.with_name(mode + ".json"))
            record.transition(self.station, mode, 0)
            for slot in ("left", "right", "single-left", "single-right", "pair"):
                service = parent / f"armfarm-agent-{self.station}-{slot}.service"
                for operation in ("execute_pair", "gripper_pair"):
                    with self.subTest(mode=mode, slot=slot, operation=operation), patch("metal_ownership.caller_group", return_value=service):
                        admission = record.admit(None, dict(arm="left", operation=operation))
                        if mode == slot == "pair":
                            with admission, self.assertRaises(BlockingIOError):
                                record.transition(self.station, "quiesced", 1)
                        else:
                            with self.assertRaises(ValueError), admission:
                                pass

    @unittest.skipUnless(os.getenv("TEST_METAL_SYSTEMD") == "1", "requires Linux user systemd")
    def test_real_systemd_peer_can_address_both_members(self):
        self.record.transition(self.station, "pair", 0)
        unit = "armfarm-agent-" + self.station + "-pair.service"
        endpoint = str(self.record.path.parent / "test.sock")
        with socket.socket(socket.AF_UNIX) as server:
            server.bind(endpoint)
            server.listen()
            server.settimeout(8)
            code = ("import socket,sys; c=socket.socket(socket.AF_UNIX); "
                    "c.connect(sys.argv[1]); assert c.recv(1)==b'Y'")
            process = subprocess.Popen(["systemd-run", "--user", "--wait", "--collect", "--quiet",
                                        "--unit", unit, sys.executable, "-c", code, endpoint])
            try:
                client, _ = server.accept()
                with client:
                    self.assertEqual(caller_group(client).name, unit)
                    for side in ("left", "right"):
                        with self.record.admit(client, dict(arm=side, operation="move")):
                            pass
                    with self.assertRaises(ValueError), self.record.admit(client, dict(arm="left", operation="enable")):
                        pass
                    with self.record.admit(client, dict(arm="left", operation="execute_pair")):
                        pass
                    client.sendall(b"Y")
                self.assertEqual(process.wait(timeout=8), 0)
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=8)
