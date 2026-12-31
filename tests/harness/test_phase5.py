import sys
import unittest
import json
from tempfile import TemporaryDirectory
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
import phase4_clock as clock


class Phase5Tests(unittest.TestCase):
    def test_order_and_paired_metrics(self):
        runs = list(clock.schedule('variable', 'CD'))
        self.assertEqual(runs[:2], [(0, 'C'), (0, 'D')])
        self.assertEqual(len(runs), 22)
        self.assertEqual(''.join(v for g, v in runs if g), 'CDDC' * 5)
        rows = [dict(variant=v, group=g, status='ok', started=True, divergent=False,
                     metrics={key: g * (2 if v == 'C' else 1) for key in clock.METRICS})
                for g, v in runs if g]
        report = clock.summarize(rows, 'CD')
        self.assertEqual(report['groups'], list(range(1, 11)))
        self.assertEqual(report['missing'], [])
        for key in clock.METRICS:
            self.assertEqual(report[key]['D/C']['interval'], [0.5, 0.5])
        rows[2].update(status='failed', divergent=True)
        report = clock.summarize(rows, 'CD')
        self.assertEqual(report['attempts']['D']['divergent'], 1)
        self.assertEqual(report['groups'], [1] + list(range(3, 11)))
        self.assertIsNone(report['max_rss_kib']['D/C']['interval'])

    def test_mismatched_baselines_and_missing_attempts(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out/'environment.json').write_text(json.dumps(
                dict(sensor='test', variants='CD', mode='variable')))
            for v in 'CD':
                folder = out/(v+'-0')
                folder.mkdir()
                for name in ('traj.tum', 'odom.bin', 'cloud.bin', 'cloud_frames.txt'):
                    (folder/name).write_bytes(b'x')
            path = out/'D-0'/'traj.tum'
            path.write_bytes(b'y')
            self.assertFalse(clock.check_outputs(out, save=True))
            report = clock.replay(out)
            self.assertFalse(report['outputs_match'])
            self.assertFalse(report['scheduled_complete'])
            self.assertEqual(len(report['missing_runs']), 22)
            self.assertEqual(report['groups'], [])
            path.write_bytes(b'x')
            self.assertFalse(clock.check_outputs(out))
            self.assertTrue(clock.check_outputs(out, save=True))
            self.assertTrue(clock.check_outputs(out))
            path.write_bytes(b'y')
            self.assertFalse(clock.check_outputs(out))

    def test_rust_commands(self):
        a = SimpleNamespace(cpu=2, input='in', root=Path('build'), config='ncd-maths-hard',
                            sensor='ouster-nc-quad-easy', image='fixed', mode='variable')
        base = clock.command(a, 'out', 'D', 0, None)
        self.assertIn('build/D:/binset:ro', base)
        self.assertEqual(base[-3:], [a.sensor, 'off', '0'])
        timed = clock.command(a, 'out', 'D', 1, dict(low=1, high=2))
        self.assertEqual(timed[-2:], ['--rust-sensor', a.sensor])


if __name__ == '__main__':
    unittest.main()
