"""Solver rejection evidence only: no SDK or hardware commands."""
import json
from types import SimpleNamespace
import unittest

from metal_armfarm_worker import vendor_ik_error


class IkDiagnosticTests(unittest.TestCase):
    def report(self, code, stderr, stdout=''):
        error = vendor_ik_error(SimpleNamespace(returncode=code, stderr=stderr, stdout=stdout))
        self.assertIsInstance(error, ValueError)
        return json.loads(str(error).split('solver_report=', 1)[1])

    def test_actual_solver_causes_are_preserved_without_inventing_joint_details(self):
        for reason in ('No IK solution within solver timeout',
                       'IK rejected: outside SDK command limits (would be clamped)',
                       'IK residual exceeds verification tolerance'):
            report = self.report(2, 'REJECTED: ' + reason + '\n')
            self.assertEqual(report['solver_stderr'], 'REJECTED: ' + reason)
            self.assertEqual(report['solver_exit_code'], 2)
            self.assertFalse(report['solution_record_present'])
            self.assertNotIn('limiting_joint', report)

    def test_missing_solution_with_zero_exit_does_not_invent_a_solver_reason(self):
        report = self.report(0, '', 'seed_Link6_pose_m_rad [1,2,3]')
        self.assertEqual(report['solver_stderr'], '')
        self.assertEqual(report['solver_exit_code'], 0)
        self.assertFalse(report['solution_record_present'])

    def test_diagnostic_is_bounded_and_json_escapes_solver_text(self):
        report = self.report(2, 'bad "value"\n' + 'x' * 600,
                             'solution_joint_rad [0,0,0,0,0,0]')
        self.assertEqual(len(report['solver_stderr']), 512)
        self.assertTrue(report['solver_stderr_truncated'])
        self.assertTrue(report['solution_record_present'])


if __name__ == '__main__':
    unittest.main()
