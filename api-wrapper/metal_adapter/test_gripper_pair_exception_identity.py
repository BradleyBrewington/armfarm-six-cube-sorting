"""Software-only regression for a worker launched as __main__, with fake I/O."""
import ast
import contextlib
from pathlib import Path
import types
import unittest
from unittest.mock import Mock, patch

import metal_armfarm_worker as imported_worker


class ScriptWorkerHoldIdentity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(imported_worker.__file__)
        tree = ast.parse(path.read_text(), filename=str(path))
        # Load the real script definitions with their real __main__ identity,
        # removing only the entrypoint so this test can never open hardware.
        tree.body = [node for node in tree.body if not (
            isinstance(node, ast.If)
            and isinstance(node.test, ast.Compare)
            and isinstance(node.test.left, ast.Name)
            and node.test.left.id == '__name__')]
        cls.worker = types.ModuleType('__main__')
        cls.worker.__file__ = str(path)
        exec(compile(tree, str(path), 'exec'), cls.worker.__dict__)

    def interrupted(self, *, held=True, acknowledged=True):
        worker = self.worker
        session = worker.Session.__new__(worker.Session)
        session.lease = Mock()
        session.hold_and_acknowledge = Mock(return_value=held)
        session.stop_acknowledged = Mock(return_value=acknowledged)
        request = dict(operation='_run_gripper_pair_member', arm='left',
                       stage_id='test', preview_sha256='digest', pair_channel='fake',
                       broker_pid=1, opening=.5,
                       stop_generations={'left': 0, 'right': 0})
        with patch.dict(worker.Session.execute.__globals__,
                        connect_to_broker=lambda *args, **kwargs: contextlib.nullcontext(Mock())), \
             patch('metal_gripper_pair.receive_worker_command', side_effect=ValueError('test interruption')), \
             patch('metal_gripper_pair.transmit'):
            try:
                session.execute(request)
            except RuntimeError as exc:
                return session, exc
        self.fail('Interrupted routine returned success')

    def test_confirmed_hold_uses_the_running_script_paused_hierarchy(self):
        self.assertIsNot(self.worker.PairHoldAcknowledged, imported_worker.PairHoldAcknowledged)
        session, exc = self.interrupted()
        self.assertIs(type(exc), self.worker.PairHoldAcknowledged)
        self.assertIsInstance(exc, self.worker.Paused)
        self.assertNotIsInstance(exc, imported_worker.Paused)
        self.assertTrue(session.paused)
        session.hold_and_acknowledge.assert_called_once()
        session.stop_acknowledged.assert_called_once()

    def test_missing_hold_or_acknowledgement_remains_an_unconfirmed_fault(self):
        for held, acknowledged in ((False, True), (True, False)):
            with self.subTest(held=held, acknowledged=acknowledged):
                session, exc = self.interrupted(held=held, acknowledged=acknowledged)
                self.assertIs(type(exc), RuntimeError)
                self.assertNotIsInstance(exc, self.worker.Paused)


if __name__ == '__main__':
    unittest.main()
