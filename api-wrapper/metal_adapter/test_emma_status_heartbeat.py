import json
from pathlib import Path
import tempfile
import unittest

from emma_status_heartbeat import active_arms, latest_update, message, short_update


class HeartbeatTests(unittest.TestCase):
    def test_only_activated_unpaused_arms_speak(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for side in ('left', 'right'):
                state = root / f'emma-{side}' / 'state'
                state.mkdir(parents=True)
                (state / 'status.json').write_text(json.dumps({
                    'phase': 'agent', 'activation_id': side}))
            self.assertEqual(active_arms(root), ['left', 'right'])
            (root / 'emma-left' / 'state' / 'PAUSED').touch()
            self.assertEqual(active_arms(root), ['right'])
            (root / 'emma-right' / 'state' / 'status.json').write_text(
                json.dumps({'phase': 'waiting_for_hardware', 'activation_id': 'right'}))
            self.assertEqual(active_arms(root), [])

    def test_one_shared_message_fits_voice_limit(self):
        for active, owner in ((['left', 'right'], 'left'),
                              (['left', 'right'], None), (['left'], None)):
            for minute in range(6):
                spoken = message(active, owner, minute)
                self.assertLessEqual(len(spoken), 100)
                self.assertLessEqual(len(spoken.split()), 17)
        self.assertIsNone(message([], None))

    def test_speaks_fresh_agent_observation_once(self):
        update = 'The jaws closed in front of the die. I’ll shift toward its center before retrying.'
        spoken = message(['left', 'right'], None, 0, {'left': update}, {})
        self.assertEqual(spoken, 'Left: ' + update)
        import hashlib
        previous = {'left': hashlib.sha256(update.encode()).hexdigest()}
        self.assertNotEqual(message(['left', 'right'], None, 0, {'left': update}, previous), spoken)

    def test_reads_latest_agent_message_from_current_run(self):
        with tempfile.TemporaryDirectory() as temporary:
            runs = Path(temporary) / 'emma-left' / 'state' / 'runs' / 'run-1'
            runs.mkdir(parents=True)
            (runs / 'events.jsonl').write_text('\n'.join(json.dumps(item) for item in [
                {'type': 'item.completed', 'item': {'type': 'agent_message', 'text': 'First note.'}},
                {'type': 'item.completed', 'item': {'type': 'command_execution', 'text': 'Ignore'}},
                {'type': 'item.completed', 'item': {'type': 'agent_message', 'text': 'New note.'}},
            ]))
            self.assertEqual(latest_update('left', Path(temporary)), 'New note.')
            self.assertEqual(short_update('left', 'A short observation. I’ll retry.'),
                             'Left: A short observation. I’ll retry.')


if __name__ == '__main__':
    unittest.main()
