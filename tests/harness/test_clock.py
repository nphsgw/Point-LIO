import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
import phase4_clock as clock
import run_phase4_external as batch


class ClockTests(unittest.TestCase):
    def setUp(self):
        self.rows = [dict(group=g, variant=v, status='ok', started=True, divergent=False,
                          metrics={'frame_ms_p50': {'A': 10, 'B': 8, 'C': 8}[v]})
                     for g, v in clock.schedule('variable') if g]

    def test_schedule(self):
        self.assertEqual(len(list(clock.schedule('pilot'))), 6)
        for mode in ('variable', 'fixed'):
            rows = list(clock.schedule(mode))
            self.assertEqual(len(rows), 33)
            self.assertEqual(rows[:3], [(0, x) for x in 'ABC'])
            self.assertEqual([''.join(v for g, v in rows if g == i) for i in range(1, 11)],
                             'ABC CBA BCA ACB CAB BAC ABC BCA CAB CBA'.split())

    def test_interval(self):
        result = clock.summarize(self.rows)['frame_ms_p50']
        self.assertEqual(result['B/A']['interval'], [0.8, 0.8])
        self.assertEqual(result['C/B']['interval'], [1, 1])
        self.assertEqual(result['C']['sd'], 0)
        self.assertAlmostEqual(clock.quantile([1, 3], .95), 2.9)
        self.assertAlmostEqual(clock.quantile([1, 3], .99), 2.98)

    def test_pairing(self):
        for r in self.rows:
            if r['variant'] == 'A':
                r['metrics']['frame_ms_p50'] = r['group']
            if r['variant'] == 'B':
                r['metrics']['frame_ms_p50'] = 2 * r['group']
        self.assertEqual(clock.summarize(self.rows)['frame_ms_p50']['B/A']['interval'], [2, 2])

    def test_incomplete(self):
        self.rows[2].update(status='failed', divergent=True)
        result = clock.summarize(self.rows)
        self.assertEqual(result['frame_ms_p50']['B/A']['n'], 9)
        self.assertIsNone(result['frame_ms_p50']['B/A']['interval'])
        self.assertEqual(result['attempts']['C']['divergent'], 1)
        self.rows[2].update(status='mismatch', divergent=False)
        self.assertEqual(clock.summarize(self.rows)['frame_ms_p50']['A']['n'], 9)

    def test_zero(self):
        self.rows[1]['metrics']['frame_ms_p50'] = 0
        result = clock.summarize(self.rows)['frame_ms_p50']
        self.assertEqual(result['B/A']['n'], 10)
        self.assertEqual(result['C/B']['n'], 9)

    def test_controls(self):
        initial = dict(low=100, high=500, governor='powersave')
        clock.check('variable', initial, initial)
        with self.assertRaises(ValueError):
            clock.check('fixed', initial, initial)
        with self.assertRaises(ValueError):
            clock.check('variable', initial, dict(initial, governor='performance'))
        with TemporaryDirectory() as d:
            self.assertIsNone(clock.read(Path(d) / 'missing'))
            path = Path(d) / 'traj.tum'
            path.write_text('0 0 0 0 0 0 0 1\n1 10 0 0 0 0 0 1\n')
            self.assertFalse(clock.jumped(path))
            with path.open('a') as f:
                f.write('2 21 0 0 0 0 0 1\n')
            self.assertTrue(clock.jumped(path))


    def test_markers(self):
        import struct
        with TemporaryDirectory() as d:
            path = Path(d)
            row = {'group': 1}
            clock.recover(path, row)
            self.assertEqual(row['outcome'], 'not_started')
            (path/'child.started').touch()
            clock.recover(path, row)
            self.assertEqual(row['outcome'], 'unknown')
            (path/'child.exit').write_text('1')
            clock.recover(path, row)
            self.assertTrue(row['divergent'])
            (path/'child.exit').write_text('0')
            (path/'odom.bin').write_bytes(b''.join(struct.pack('<II7d36d', 0, 0, x, *([0]*42))
                                                   for x in [0., 10.00000000001]))
            clock.recover(path, row)
            self.assertTrue(row['divergent'])

    def test_timing_loss(self):
        import profile_offline
        import json
        import sys
        with TemporaryDirectory() as d:
            root = Path(d)
            fake = root / 'fake.py'
            fake.write_text("import pathlib,sys; (pathlib.Path(sys.argv[2])/'traj.tum').touch()")
            out = root / 'out'
            profile_offline.measure(sys.executable, fake, 'config', out, 'pilot', 1, 2,
                                    track_child=True)
            result = json.loads((out/'performance.json').read_text())
            self.assertIn('timing_error', result)
            self.assertGreater(result['max_rss_kib'], 0)
            self.assertNotIn('frame_ms_p50', result)

    def test_monitor(self):
        self.assertEqual(clock.cpu_ids('0-2,4'), {0, 1, 2, 4})
        with TemporaryDirectory() as d:
            p = Path(d)/'run.jsonl'
            p.write_text('{"khz":"100","temp_mC":null,"ticks_total_idle":{"cpu2":[100,10]}}\n'
                         '{"khz":"300","temp_mC":"50000","ticks_total_idle":{"cpu2":[200,30]}}\n')
            summary = clock.monitor_summary(p)
            self.assertEqual(summary['khz']['median'], 200)
            self.assertEqual(summary['temp_mC']['missing'], 1)
            self.assertAlmostEqual(summary['busy_percent']['cpu2'], 80)

    def test_flags(self):
        for v, count, line, bad in [('A', 12, '/usr/bin/c++ -O3 -c foo.cpp', '-ffast-math'),
                                    ('C', 8, 'rustc --crate-name x -C opt-level=3', 'opt-level=2')]:
            log = (line+'\n')*count
            self.assertEqual(clock.flags(v, log)['commands'], count)
            with self.assertRaisesRegex(ValueError, 'unexpected compilation flags'):
                clock.flags(v, log.replace(line, line+' '+bad, 1))
        with TemporaryDirectory() as d:
            p = Path(d)
            (p/'build.sha256').write_text('0'*64+'  timed\n')
            with self.assertRaises(ValueError):
                clock.verify_build(p, 'A', 'image')

    def test_malformed_digest(self):
        import hashlib
        with TemporaryDirectory() as d:
            root = Path(d)
            (root/'config').mkdir()
            lines = []
            for file in ('baseline', 'timed', 'build.log', 'build.meta', 'instrumentation.patch',
                         'config/avia-quick-shack.yaml', 'config/ouster-nc-quad-easy.yaml'):
                (root/file).touch()
                digest = hashlib.sha256(b'').hexdigest() if file != 'timed' else '#'+'0'*63
                lines.append(digest+'  '+file+'\n')
            (root/'build.sha256').write_text(''.join(lines))
            for bad in ('#', 'Z'):
                (root/'build.sha256').write_text(''.join(lines).replace('#', bad))
                with self.assertRaisesRegex(ValueError, 'malformed build manifest'):
                    clock.verify_build(root, 'A', 'image')

    def test_output_mismatch(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        import json
        import sys
        with TemporaryDirectory() as d:
            root = Path(d)
            (root/'A-0').mkdir()
            (root/'A-0/traj.tum').write_text('expected')
            a = SimpleNamespace(cpu=2, mode='pilot', out=root)
            fake = [sys.executable, '-c', """
from pathlib import Path
import sys
root = Path(sys.argv[1])
for name, text in [('child.started', ''), ('child.exit','0'), ('odom.bin',''),
                   ('traj.tum','corrupt'), ('performance.json','{}')]:
    (root/name).write_text(text)
""", str(root/'A-1')]
            initial = dict(siblings='2,14')
            with patch.object(clock, 'command', return_value=fake), \
                    patch.object(clock, 'controls', return_value=initial):
                with self.assertRaisesRegex(ValueError, 'mismatch'):
                    clock.execute(a, initial, None, 1, 'A', 1)
            clock.dump(root/'environment.json', dict(mode='pilot', sensor='fake'))
            replay = clock.replay(root)
            self.assertEqual(replay['groups'], [])
            self.assertEqual(replay['sequence'][0]['status'], 'mismatch')
            self.assertEqual(replay['attempts']['A']['started'], 1)

    def test_input_mismatch(self):
        from unittest.mock import patch
        import json
        import sys
        with TemporaryDirectory() as d:
            root = Path(d)
            src = root/'data/slamrun-input'
            src.mkdir(parents=True)
            (src/'avia-quick-shack.plin').write_text('wrong')
            argv = ['test', 'run', '2', d, 'avia-quick-shack', str(root/'out'), 'pilot']
            with patch.object(Path, 'home', return_value=root), patch.object(sys, 'argv', argv), \
                    patch.object(clock, 'controls', return_value={}):
                with self.assertRaises(clock.subprocess.CalledProcessError):
                    clock.main()
            self.assertEqual(json.loads((root/'out/preflight.json').read_text())['status'], 'failed')
            self.assertFalse((root/'out/A-0').exists())

    def test_three_variants_ten_blocks(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        import sys
        with TemporaryDirectory() as d:
            root = Path(d)
            clock.dump(root/'environment.json', dict(mode='variable', sensor='synthetic'))
            a = SimpleNamespace(cpu=2, mode='variable', out=root)
            fake = """
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
for f in ('traj.tum', 'cloud.bin', 'cloud_frames.txt', 'params.txt', 'child.started', 'odom.bin'):
    (root/f).touch()
(root/'child.exit').write_text('0')
(root/'performance.json').write_text(json.dumps(dict(frame_ms_p50=10 if root.name[0]=='A' else 8,
                                                    cpu_percent=90)))
"""
            initial = dict(siblings='2,14')
            with patch.object(clock, 'command', side_effect=lambda a,r,*_: [sys.executable,'-c',fake,str(r)]), \
                    patch.object(clock, 'controls', return_value=initial):
                for i, (g, v) in enumerate(clock.schedule(a.mode)):
                    clock.execute(a, initial, None, g, v, i % 3 + 1)
            report = clock.replay(root)
            self.assertEqual(report, clock.replay(root))
            self.assertEqual(report['frame_ms_p50']['B/A']['interval'], [0.8, 0.8])
            self.assertEqual(report['sequence'][3]['ratios']['frame_ms_p50']['C/B'], 1)
            self.assertEqual(report['cpu_percent']['C-B']['median'], 0)
            (root/'C-10/child.exit').unlink()
            report = clock.replay(root)
            self.assertEqual(report['attempts']['C']['unknown'], 1)
            self.assertEqual(report['frame_ms_p50']['B/A']['n'], 9)


class ExternalTests(unittest.TestCase):
    def test_batch(self):
        with TemporaryDirectory() as d, patch.object(batch.subprocess, 'run') as run:
            out = Path(d)/'results'
            batch.launch(2, 'flat', 'maths', out, 'variable')
            self.assertEqual(run.call_count, 18)
            for i, call in enumerate(run.call_args_list):
                cmd = call.args[0]
                self.assertTrue(call.kwargs['check'])
                self.assertEqual(cmd[-1], 'check' if i < 9 else 'variable')
                self.assertEqual(cmd[-3], clock.EXTERNAL[i % 9])
                self.assertEqual(cmd[-4], 'maths' if i % 9 == 8 else 'flat')
                self.assertEqual(Path(cmd[-2]).parent, out/'checks' if i < 9 else out)
            with self.assertRaises(FileExistsError):
                batch.launch(2, 'flat', 'maths', out, 'variable')

    def test_batch_stops_before_trials_on_last_preflight_failure(self):
        failure = clock.subprocess.CalledProcessError(1, 'check')
        with TemporaryDirectory() as d, patch.object(batch.subprocess, 'run',
                                                      side_effect=[None]*8+[failure]) as run:
            with self.assertRaises(clock.subprocess.CalledProcessError):
                batch.launch(2, 'flat', 'maths', Path(d)/'results', 'pilot')
            self.assertEqual(run.call_count, 9)
            self.assertTrue(all(c.args[0][-1] == 'check' for c in run.call_args_list))

    def test_routing(self):
        self.assertEqual(len(set(clock.EXTERNAL)), 9)
        for dataset in clock.EXTERNAL:
            maths = dataset == 'ncd-maths-hard'
            sensor = 'ouster-nc-quad-easy' if maths else 'avia-quick-shack'
            config = dataset if maths else 'avia-quick-shack'
            a = SimpleNamespace(action='external', dataset=dataset, root=Path('/build'),
                                cpu=2, mode='variable', image='fixed')
            a.input = clock.select_input(a)
            self.assertEqual(str(a.input), f'phase4-4d6d13b/{dataset}.plin')
            for g, v in clock.schedule(a.mode):
                cmd = clock.command(a, Path('/run'), v, g, dict(low=1, high=2))
                self.assertIn(f'{a.input}:/input:ro', cmd)
                if v == 'C':
                    self.assertIn(sensor, cmd)
                if g or v != 'C':
                    self.assertIn(f'/binset/config/{config}.yaml', cmd)

    def test_wrong_build_kind(self):
        with TemporaryDirectory() as d:
            root = Path(d)
            common = ['build.meta', 'build.log', 'instrumentation.patch', 'baseline', 'timed']
            for dataset, files in [(clock.MATHS, ['config/avia-quick-shack.yaml',
                                                 'config/ouster-nc-quad-easy.yaml']),
                                   (clock.EXTERNAL[0], ['config/ncd-maths-hard.yaml',
                                                        'calibration.patch'])]:
                (root/'build.sha256').write_text(''.join('0'*64+'  '+name+'\n'
                                                         for name in common+files))
                with self.assertRaisesRegex(ValueError, 'unexpected build manifest'):
                    clock.verify_build(root, 'A', 'image', dataset)

    def test_calibration_pin_survives_regenerated_manifest(self):
        import hashlib
        with TemporaryDirectory() as d:
            root = Path(d)
            (root/'config').mkdir()
            files = ['build.meta', 'build.log', 'instrumentation.patch', 'baseline', 'timed',
                     'config/ncd-maths-hard.yaml', 'calibration.patch']
            for name in files:
                (root/name).touch()
            config = root/'config/ncd-maths-hard.yaml'
            config.write_text('test configuration')
            (root/'calibration.patch').write_text('wrong patch')
            (root/'build.sha256').write_text(''.join(
                hashlib.sha256((root/name).read_bytes()).hexdigest()+'  '+name+'\n'
                for name in files))
            with self.assertRaisesRegex(ValueError, 'unexpected config/'):
                clock.verify_build(root, 'C', 'image', clock.MATHS)
            with patch.object(clock, 'MATHS_CONFIG', hashlib.sha256(config.read_bytes()).hexdigest()):
                with self.assertRaisesRegex(ValueError, 'unexpected calibration.patch'):
                    clock.verify_build(root, 'C', 'image', clock.MATHS)

    def test_bad_external_input(self):
        with TemporaryDirectory() as d:
            root = Path(d)
            a = SimpleNamespace(action='external', dataset=clock.MATHS, root=root)
            path = root/'data/slamrun-input'/clock.select_input(a)
            path.parent.mkdir(parents=True)
            path.write_bytes(b'wrong')
            with patch.object(Path, 'home', return_value=root), patch.object(clock, 'verify_build') as build:
                with self.assertRaises(clock.subprocess.CalledProcessError):
                    clock.preflight(a)
                build.assert_not_called()

    def test_abnormal_estimator_vs_infrastructure(self):
        with TemporaryDirectory() as d:
            root = Path(d)
            a = SimpleNamespace(cpu=2, mode='variable', out=root, dataset=clock.MATHS)
            clock.dump(root/'environment.json', dict(mode=a.mode, sensor='ouster-nc-quad-easy',
                                                     config=clock.MATHS, dataset=a.dataset))
            initial = dict(siblings='2,14')
            fake = [sys.executable, '-c', """
from pathlib import Path
import sys
p = Path(sys.argv[1])
(p/'child.started').touch()
(p/'child.exit').write_text('-6')
sys.exit(1)
""", str(root/'B-1')]
            with patch.object(clock, 'controls', return_value=initial), patch.object(
                    clock, 'command', side_effect=[fake, ['false']]):
                clock.execute(a, initial, None, 1, 'B', 2)
                with self.assertRaisesRegex(RuntimeError, 'failed execution'):
                    clock.execute(a, initial, None, 1, 'C', 3)
            report = clock.replay(root)
            self.assertFalse(report['scheduled_complete'])
            self.assertEqual(report['attempts']['B']['started'], 1)
            self.assertEqual(report['attempts']['B']['divergent'], 1)
            self.assertEqual(report['attempts']['C']['not_started'], 1)
            self.assertEqual(report['groups'], [])


if __name__ == '__main__':
    unittest.main()
