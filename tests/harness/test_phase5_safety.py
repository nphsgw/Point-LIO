import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'eval'))
from phase4_safety import check_stress


class StressChecks(unittest.TestCase):
    def test_rejection_requires_specific_exit_and_reason(self):
        reason = 'invalid format: truncated PLIN payload'
        check_stress('truncated', {'exit': 1}, reason)
        for status, log in [(0, reason), (1, 'panic'), (101, reason)]:
            with self.assertRaises(ValueError):
                check_stress('truncated', {'exit': status}, log)

    def test_trace_and_pose_coverage(self):
        trace = dict(diverged=False, nonfinite_records=0, trace_error=None,
                     abnormal_end=False, terminal_reason=0, records_checked=1)
        result = dict(exit=0, nonfinite=0, jump=False, poses=1, trace=trace)
        check_stress('control', result, '')
        for field, value in [('diverged', True), ('nonfinite_records', 1),
                             ('terminal_reason', 2), ('trace_error', 'incomplete'),
                             ('records_checked', 0)]:
            with self.assertRaises(ValueError):
                check_stress('control', dict(result, trace={**trace, field: value}), '')
        for field, value in [('nonfinite', 1), ('jump', True), ('poses', 0), ('exit', 1)]:
            with self.assertRaises(ValueError):
                check_stress('control', {**result, field: value}, '')
        check_stress('eof-initializing', dict(result, poses=0, trace=dict(trace, records_checked=0)), '')


if __name__ == '__main__':
    unittest.main()
