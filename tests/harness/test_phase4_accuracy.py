import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
import phase4_accuracy as accuracy
from rpe_seconds import Pose, Trajectory


class ReportTests(unittest.TestCase):
    def test_refuse_incomplete_or_modified(self):
        with TemporaryDirectory() as d, patch.object(accuracy, 'replay') as replay:
            out = Path(d)
            replay.return_value = dict(dataset=accuracy.MATHS, scheduled_complete=False)
            with self.assertRaisesRegex(ValueError, 'completed'):
                accuracy.report(out)
            replay.return_value.update(scheduled_complete=True, python='3.12.11')
            (out/'summary.json').write_text('{"python":"3.12.3"}')
            with self.assertRaisesRegex(ValueError, 'differs'):
                accuracy.report(out)

    def test_wrong_archive(self):
        with TemporaryDirectory() as d:
            data = Path(d)
            (data/'flatwall').mkdir()
            (data/'flatwall/gt.tar.gz').write_bytes(b'bad')
            with self.assertRaisesRegex(ValueError, 'checksum'):
                accuracy.reference('glim-flatwall-01', data)

    def test_denominator(self):
        summary = dict(python='3.12.11', mode='pilot', dataset=accuracy.MATHS, scheduled_complete=True,
                       sequence=[dict(group=0)] + [
                           dict(group=1, variant=v, status='failed' if v == 'B' else 'ok',
                                error='exit' if v == 'B' else None, divergent=v == 'B',
                                outcome='abnormal_exit' if v == 'B' else 'finished')
                           for v in 'ABC'])
        ref = Trajectory(Pose(i*100_000_000, (i, i%2, 0), (1, 0, 0, 0)) for i in range(21))
        with TemporaryDirectory() as d, patch.object(accuracy, 'replay', return_value=summary), \
                patch.object(accuracy, 'reference', return_value=(ref, 'digest')):
            out = Path(d)
            (out/'summary.json').write_text(json.dumps(dict(summary, python='3.12.3')))
            for v in 'AC':
                folder = out/(v+'-1')
                folder.mkdir()
                (folder/'traj.tum').write_text(''.join(
                    f'{i/10} {i} {i%2} 0 0 0 0 1\n' for i in range(21)))
            report = accuracy.report(out)
            self.assertEqual(report['mode'], 'pilot')
            self.assertEqual(report['measured_python'], '3.12.3')
            self.assertEqual(report['replay_python'], '3.12.11')
            a, b, c = report['attempts']
            self.assertEqual(b['reason'], 'exit')
            self.assertTrue(b['divergent'])
            self.assertEqual(a['accuracy']['ate_pairs'], 21)
            self.assertEqual(c['accuracy']['rpe_1s']['pairs'], 11)


if __name__ == '__main__':
    unittest.main()
