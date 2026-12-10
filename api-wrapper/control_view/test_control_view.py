import copy
import contextlib
import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from arm_control import run, _operation, main, prepare, JournalAfterExecutionError
from control_view import compact_response

def observed():
    return {'arm': 'left', 'session_state': 'parked', 'fresh': True,
            'stop_generation': 8, 'resume_required': False, 'warnings': [],
            'motors': [{'id': i, 'name': f'J{i}', 'connected': True, 'status': 1, 'faults': []}
                       for i in range(1, 8)],
            'adapter_source_sha256': {'large': 'a'*64}}


def previewed():
    return {'arm': 'left', 'operation': 'nudge_plan', 'ok': True,
            'result': {'target': {'position_mm': [100., 200., 300.], 'frame': 'wood'},
                       'start_rad': [0.] * 6,
                       'route': [[0., 0., math.radians(50), 0., 0., 0.],
                                 [0., 0., math.radians(5), 0., 0., 0.]]}}


class ControlViewTests(unittest.TestCase):
    def test_option_values_are_not_mistaken_for_operations(self):
        self.assertEqual(_operation(['--contract-operation', 'plan', 'contract']), 'contract')
        self.assertEqual(_operation(['--request-id', 'observe', 'move', '--xyz', '1', '2', '3']), 'move')
        self.assertEqual(_operation(['--arm=right', '--operator', 'observe']), 'observe')

    def test_observation_retains_decisions_not_provenance(self):
        value = {'arm': 'left', 'operation': 'observe', 'ok': True, 'result': observed()}
        value['result']['joints_deg'] = [0., -5., 5., 0., 20., 0.]
        original = copy.deepcopy(value)
        result = compact_response(value)
        self.assertEqual(value, original)
        self.assertEqual(result['enabled_motors'], 7)
        self.assertEqual(result['state'], 'parked')
        self.assertEqual(result['stop_generation'], 8)
        self.assertTrue(result['fresh'])
        self.assertNotIn('adapter_source_sha256', json.dumps(result))
        self.assertNotIn('joints_deg', result)
        self.assertEqual(compact_response(value, positions=True)['joints_deg'], value['result']['joints_deg'])

    def test_incomplete_stale_and_malformed_feedback_never_looks_enabled(self):
        cases = []
        value = observed(); value['fresh'] = False; cases.append(value)
        value = observed(); del value['fresh']; cases.append(value)
        value = observed(); value['motors'].pop(); cases.append(value)
        value = observed(); value['motors'][0]['id'] = 2; cases.append(value)
        value = observed(); value['motors'][0]['connected'] = False; cases.append(value)
        value = observed(); value['motors'][0]['status'] = True; cases.append(value)
        for value in cases:
            with self.subTest(value=value):
                self.assertIsNone(compact_response(value, 'observe')['enabled_motors'])

    def test_mixed_enabled_state_is_counted_and_faults_remain_visible(self):
        value = observed(); value['motors'][0]['status'] = 0
        self.assertEqual(compact_response(value, 'observe')['enabled_motors'], 6)
        value['motors'][1].update(status=8, faults=['overcurrent'], current_a=9.4, temperature_c=90)
        value['warnings'] = ['peer feedback lost']
        value['broker_reset'] = {'needed': True, 'reason': 'interrupted'}
        result = compact_response(value, 'observe')
        self.assertEqual(result['motor_faults'][0]['faults'], ['overcurrent'])
        self.assertEqual(result['warnings'], value['warnings'])
        self.assertTrue(result['broker_reset']['needed'])

    def test_preview_does_not_hide_large_intermediate_departure(self):
        value = previewed()
        result = compact_response(value)
        self.assertEqual(result['route']['waypoints'], 2)
        self.assertTrue(result['route']['extra_travel'])
        self.assertGreater(result['route']['max_joint_excursion_deg'][2], 49)
        self.assertEqual(result['target'], value['result']['target'])

    def test_successful_move_keeps_verified_outcome(self):
        value = {'arm': 'left', 'operation': 'move', 'ok': True, 'request_id': 'move-example',
                 'result': {'state': 'holding', 'reached': True, 'endpoint_error_deg': .2,
                            'target': {'position_mm': [100., 200., 300.]}}}
        result = compact_response(value)
        self.assertTrue(result['ok'])
        self.assertTrue(result['reached'])
        self.assertEqual(result['state'], 'holding')
        self.assertEqual(result['endpoint_error_deg'], value['result']['endpoint_error_deg'])
        self.assertNotIn('target', result)
        self.assertEqual(result['request_id'], 'move-example')

    def test_help_does_not_read_station_files_or_launch_a_child(self):
        for args in ([], ['--help'], ['-h'], ['--view-help']):
            with self.subTest(args=args), patch('sys.argv', ['arm-control', *args]), \
                    patch('arm_control.prepare', side_effect=AssertionError('station read')), \
                    patch('arm_control.subprocess.run', side_effect=AssertionError('dispatch')), \
                    contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(main(), 0)
                self.assertIn('sudo -u rbalakit', output.getvalue())

    def test_prepare_uses_owner_home_and_preserves_native_arguments(self):
        with tempfile.TemporaryDirectory() as directory:
            owner = Path(directory)
            release = owner / 'armfarm/releases/example'
            client = release / 'station/workspace/tools/arm_client.py'
            client.parent.mkdir(parents=True)
            client.write_text('# fake native client\n')
            receipt = owner / 'armfarm/updates/installed.json'
            receipt.parent.mkdir(parents=True)
            receipt.write_text(json.dumps({'path': str(release)}))
            settings = owner / 'armfarm/stations/emma-p2-right/settings.json'
            settings.parent.mkdir(parents=True)
            settings.write_text(json.dumps({'arm': {'side': 'right'}}))
            args = ['--operator', '--arm', 'right', '--positions', 'observe']
            from types import SimpleNamespace
            with patch('arm_control.Path.home', return_value=owner), \
                    patch('arm_control.os.uname', return_value=SimpleNamespace(nodename='emma-p2'), create=True), \
                    patch.dict(os.environ, {}, clear=True):
                argv, operation, side, full, positions = prepare(args)
            self.assertEqual(argv, [sys.executable, '-B', str(client), '--settings', str(settings),
                                    '--operator', '--arm', 'right', 'observe'])
            self.assertEqual((operation, side, full, positions), ('observe', 'right', False, True))

    def test_compound_failure_does_not_become_success(self):
        value = {'planned': True, 'executed': False, 'outcome_unknown': True,
                 'error': {'code': 'transport', 'message': 'connection lost', 'request_id': 'same-id'}}
        result = compact_response(value, 'nudge', 'left')
        self.assertFalse(result['executed'])
        self.assertTrue(result['outcome_unknown'])
        self.assertEqual(result['error'], value['error'])

    def test_stop_acknowledgement_is_distinct_from_requested(self):
        value = {'ok': True, 'arm': 'left', 'operation': 'stop',
                 'result': {'requested': True, 'hold_confirmed': False, 'stop_generation': 9}}
        result = compact_response(value)
        self.assertTrue(result['requested'])
        self.assertFalse(result['hold_confirmed'])
        self.assertEqual(result['stop_generation'], 9)

    def test_unknown_operation_and_malformed_route_are_preserved(self):
        value = {'new_protocol': {'anything': [1, 2, 3]}}
        self.assertEqual(compact_response(value, 'future_operation'), value)
        preview = {'route': [[1, 2], ['unknown']], 'target': {'position_mm': [1, 2, 3]}}
        self.assertEqual(compact_response(preview, 'plan')['route'], preview['route'])

    def test_cli_journals_exact_reply_and_never_changes_or_retries_command(self):
        with tempfile.TemporaryDirectory() as directory:
            marker = Path(directory)/'calls.txt'
            child = Path(directory)/'native_fake.py'
            child.write_text('import pathlib,sys\npathlib.Path(sys.argv[1]).open("a").write("once\\n")\n'
                             'print('+repr(json.dumps(observed()))+')\nprint("native warning",file=sys.stderr)\n')
            argv = [sys.executable, str(child), str(marker), '--request-id', 'stable', '--operator']
            stdout, stderr, code = run(argv, 'observe', 'left', log_dir=Path(directory)/'logs')
            self.assertEqual(code, 0)
            self.assertEqual(marker.read_text(), 'once\n')
            self.assertIn('native warning', stderr)
            self.assertEqual(json.loads(stdout)['enabled_motors'], 7)
            journal = next((Path(directory)/'logs').glob('*.jsonl'))
            events = [json.loads(line) for line in journal.read_text().splitlines()]
            self.assertEqual(events[0]['argv'], argv)
            self.assertEqual(events[1]['stdout'], json.dumps(observed())+os.linesep)
            self.assertEqual(events[1]['stderr'], 'native warning'+os.linesep)
            if os.name == 'posix':
                self.assertEqual(journal.stat().st_mode & 0o777, 0o600)

    def test_journal_failure_prevents_dispatch(self):
        with tempfile.TemporaryDirectory() as directory:
            blocked = Path(directory) / 'not-a-directory'
            blocked.write_text('occupied')
            with patch('arm_control.subprocess.run') as child:
                with self.assertRaises(OSError):
                    run(['native'], 'move', 'left', log_dir=blocked)
                child.assert_not_called()

    def test_receipt_write_failure_after_dispatch_reports_unknown_without_retry(self):
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as directory:
            real_open = Path.open
            def fail_result_write(path, *args, **kwargs):
                journal = real_open(path, *args, **kwargs)
                original_write = journal.write
                def write(value):
                    if json.loads(value)['event'] == 'result':
                        raise OSError('simulated disk failure')
                    return original_write(value)
                journal.write = write
                return journal
            child_result = SimpleNamespace(stdout=b'{"reached":true}\n', stderr=b'', returncode=0)
            with patch('arm_control.Path.open', fail_result_write), \
                    patch('arm_control.subprocess.run', return_value=child_result) as child:
                with self.assertRaises(JournalAfterExecutionError):
                    run(['native'], 'move', 'left', log_dir=directory)
                child.assert_called_once_with(['native'], capture_output=True)
            with patch('sys.argv', ['arm-control', 'move']), \
                    patch('arm_control.prepare', return_value=(['native'], 'move', 'left', False, False)), \
                    patch('arm_control.run', side_effect=JournalAfterExecutionError('disk failure')), \
                    contextlib.redirect_stderr(io.StringIO()) as output:
                self.assertEqual(main(), 1)
            self.assertTrue(json.loads(output.getvalue())['outcome_unknown'])

    def test_full_mode_preserves_native_streams(self):
        with tempfile.TemporaryDirectory() as directory:
            stdout, stderr, code = run([sys.executable, '-c', 'import sys;print("RAW");print("ERR",file=sys.stderr)'],
                                      'observe', 'left', full=True, log_dir=directory)
            self.assertEqual((stdout, stderr, code), ('RAW'+os.linesep, 'ERR'+os.linesep, 0))

    def test_zero_exit_native_action_failure_becomes_nonzero_and_keeps_error(self):
        value = {'planned': True, 'executed': False, 'outcome_unknown': True,
                 'error': {'code': 'transport', 'message': 'lost reply'}}
        with tempfile.TemporaryDirectory() as directory:
            stdout, stderr, code = run([sys.executable, '-c', 'print('+repr(json.dumps(value))+')'],
                                      'nudge', 'left', log_dir=directory)
            self.assertEqual(code, 1)
            self.assertEqual(stdout, '')
            result = json.loads(stderr)
            self.assertTrue(result['outcome_unknown'])
            self.assertFalse(result['executed'])
            self.assertEqual(result['error'], value['error'])
            self.assertTrue(Path(result['log']).is_file())

    def test_unknown_outcome_alone_is_nonzero(self):
        with tempfile.TemporaryDirectory() as directory:
            stdout, stderr, code = run([sys.executable, '-c',
                                       'print(\'{"outcome_unknown":true,"request_id":"same-id"}\')'],
                                      'move', 'left', log_dir=directory)
            self.assertEqual((stdout, code), ('', 1))
            self.assertTrue(json.loads(stderr)['outcome_unknown'])
            self.assertEqual(json.loads(stderr)['request_id'], 'same-id')


if __name__ == '__main__':
    unittest.main()
