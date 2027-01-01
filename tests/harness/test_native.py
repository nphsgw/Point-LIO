import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))


class Native(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_external(self):
        import native_build as b
        for p in [Path('relative'), Path.cwd() / 'new', self.root]:
            with self.assertRaises((ValueError, FileExistsError)):
                b.new_output(p)

    def test_id_and_input(self):
        import native_build as b
        data = self.root/'input'
        data.write_bytes(b'bad')
        with self.assertRaises(ValueError):
            b.validate('unknown', data, data)
        with self.assertRaisesRegex(ValueError, 'input'):
            b.validate('avia-quick-shack', data, Path('eval/config/canonical/avia-quick-shack.yaml'))
        with self.assertRaisesRegex(ValueError, 'config'):
            b.validate('avia-quick-shack', data, data)

    def test_paths(self):
        import native_build as b
        main = Path('rust/pointlio-event-loop/src/main.rs').read_text()
        result = b.paths(main)
        self.assertIn('NATIVE_INPUT', result)
        self.assertIn('NATIVE_OUTPUT', result)
        self.assertIn('"/input"', result)
        self.assertIn('"/out"', result)
        with self.assertRaises(ValueError):
            b.paths(result)

    def test_build_swap(self):
        import native_build as b
        (self.root/'timed').write_bytes(b'timed')
        m = b.hashes(self.root, ['timed'])
        (self.root/'timed').write_bytes(b'baseline')
        with self.assertRaises(ValueError):
            b.verify(self.root, m)

    def test_incomplete_manifest_and_replaced_binary(self):
        import native_build as b
        for name in ['baseline','timed','build.log','paths.patch','instrumentation.patch']:
            (self.root/name).write_text(name)
        m = b.hashes(self.root,['baseline','timed','build.log','paths.patch','instrumentation.patch'])
        b.verify_variant(self.root,'N',m)
        with self.assertRaises(ValueError):
            b.verify_variant(self.root,'N',dict(m,other=m['timed']))
        del m['timed']
        (self.root/'timed').write_text('different')
        with self.assertRaises(ValueError):
            b.verify_variant(self.root,'N',m)

    def test_change_after_preflight(self):
        import native_perf as n
        from unittest.mock import patch
        data = self.root/'input.plin'
        binary = self.root/'timed'
        for p in (data,binary):
            p.write_bytes(b'original')
        for p in (data,binary):
            fixed = n.identities([data,binary])
            def swap(*args):
                new = self.root/'other'
                new.write_bytes(b'replaced')
                new.replace(p)
            with patch.object(n,'measure',side_effect=swap) as mock:
                with self.assertRaisesRegex(ValueError,'changed'):
                    n.guarded_measure(fixed)
                mock.assert_called_once()
                with self.assertRaisesRegex(ValueError,'changed'):
                    n.guarded_measure(fixed)
                mock.assert_called_once()

    def test_order(self):
        import native_perf as n
        for variants in [('D0','P','H','N'), ('D0','P','N')]:
            rows = n.orders(variants)
            self.assertEqual(len(rows), len(variants)*2)
            for column in zip(*rows):
                self.assertEqual(sorted(column), sorted(variants*2))
            with self.assertRaises(ValueError):
                n.check_order(rows, rows[::-1][1:] + rows[:1])

    def test_output(self):
        import native_perf as n
        for name in n.FILES:
            (self.root/name).write_bytes(b'original')
        expected = n.outputs(self.root)
        (self.root/'cloud.bin').write_bytes(b'originaL')
        with self.assertRaises(ValueError):
            n.compare(self.root, expected)

    def test_missing_monitor(self):
        import native_perf as n
        path = self.root/'monitor'
        path.write_text('{}\n{}\n')
        with self.assertRaises(ValueError):
            n.monitor(path)

    def test_missing_frame(self):
        import native_perf as n
        path = self.root/'profile-frames.tsv'
        path.write_text('synced_frames\t12\n11\t0.1\t0.2\t0.3\n')
        with self.assertRaises(ValueError):
            n.frame_summary(path, 1)

    def test_minimax(self):
        import native_perf as n
        self.assertEqual(n.choose([dict(N=1,L=.9,T=.8,TL=.9),dict(N=1,L=.9,T=1.1,TL=.9)]),'L')
        with self.assertRaises(ValueError):
            n.choose([dict(N=1)])

    def test_bias(self):
        import native_perf as n
        self.assertFalse(n.accept([.8,1.01]*5,[1]*10,[1]*10))
        self.assertTrue(n.accept([.94]*10,[1]*10,[1]*10))
        self.assertFalse(n.accept([.94]*9,[1]*10,[1]*10))


    def test_ancestor_settings_and_flags(self):
        import native_build as b
        cfg = self.root/'.cargo'
        cfg.mkdir()
        (cfg/'config.toml').write_text('[profile.release]\ncodegen-units=1')
        with self.assertRaises(ValueError):
            b.isolated(self.root/'a')
        for flag in ('-Clto=fat','-C codegen-units=1','-Ctarget-cpu=native'):
            with self.assertRaises(ValueError):
                b.check_flags('N', ('rustc --crate-name example -C opt-level=3 '+flag+'\n')*8)

    def test_aggregate_rejects_damage(self):
        import native_perf as n
        import json
        v = 'D0'
        policy = {'low':1,'high':2}
        def replay():
            return n.series(self.root,self.root,'avia-quick-shack',(v,),[(v,)],policy,None,None,True)
        for g in (0,1):
            out = self.root/f'{g}-D0'
            out.mkdir()
            (out/'traj.tum').write_text('0 0 0 0 0 0 0 1\n')
            (out/'odom.bin').write_bytes(bytes(352))
            (out/'cloud.bin').write_bytes(bytes(32))
            (out/'cloud_frames.txt').write_text('0 0 1\n')
            (out/'profile-frames.tsv').write_text('synced_frames\t11\n11\t0.1\t0.2\t0.3\n')
            (out/'child.started').touch()
            (out/'child.exit').write_text('0')
            metrics = dict.fromkeys(n.KEYS, 1)
            metrics.update(mode='variable',min_khz=1,max_khz=2)
            metrics.update(n.frame_summary(out/'profile-frames.tsv',1))
            n.clock.dump(out/'performance.json', metrics)
            n.clock.dump(out.with_suffix('.log'), metrics)
            path = out.with_suffix('.jsonl')
            start = (1+g*3)*10**9
            samples = [dict(time_ns=start+i*10**9,khz='1',temp_mC='1',loadavg='1',
                            ticks_total_idle={c:[100*i,0] for c in ('cpu2','cpu14')}) for i in range(3)]
            path.write_text(''.join(json.dumps(r)+'\n' for r in samples))
            row = dict(group=g,variant=v,pos=0,exit=0,before=policy,after=policy,
                       start=start,end=start+2*10**9,sensor='avia-quick-shack',
                       hashes=n.outputs(out),monitor=n.monitor(path),
                       command=n.command(self.root,'avia-quick-shack',v,bool(g),out,policy))
            n.clock.dump(out.with_suffix('.json'),row)
        replay()
        for bad in (bytes(16),bytes(28)+bytes.fromhex('0000c07f')):
            for g in (0,1):
                trial = self.root/f'{g}-D0'
                (trial/'cloud.bin').write_bytes(bad)
                meta = n.load(trial.with_suffix('.json'))
                meta['hashes'] = n.outputs(trial)
                n.clock.dump(trial.with_suffix('.json'),meta)
            with self.assertRaises(ValueError):
                replay()
        for g in (0,1):
            trial = self.root/f'{g}-D0'
            (trial/'cloud.bin').write_bytes(bytes(32))
            meta = n.load(trial.with_suffix('.json'))
            meta['hashes'] = n.outputs(trial)
            n.clock.dump(trial.with_suffix('.json'),meta)
        n.clock.dump(out/'performance.json', dict(metrics,wall_s=2))
        with self.assertRaises(ValueError):
            replay()
        n.clock.dump(out/'performance.json', metrics)
        for file, bad in [('cloud.bin',bytes(31)+b'a'),('profile-frames.tsv',b'synced_frames\t11\n')]:
            old = (out/file).read_bytes()
            (out/file).write_bytes(bad)
            with self.assertRaises(ValueError):
                replay()
            (out/file).write_bytes(old)
        for key,val in [('start',0),('pos',1),('command',['other'])]:
            n.clock.dump(out.with_suffix('.json'), dict(row,**{key:val}))
            with self.assertRaises(ValueError):
                replay()
        n.clock.dump(out.with_suffix('.json'),row)
        del samples[1]['ticks_total_idle']['cpu14']
        path.write_text(''.join(json.dumps(r)+'\n' for r in samples))
        with self.assertRaises(ValueError):
            replay()

    def test_fresh_parent(self):
        import native_perf as n
        # Run the same parent entry point twice. The second child is tiny.
        import subprocess as sp
        import json
        for i,code in enumerate(('x=bytearray(48*1024*1024); sum(range(5000000))','pass')):
            child = self.root/f'child{i}'
            child.write_text('#!/usr/bin/python3\n'+code+'\n')
            child.chmod(0o700)
            out = self.root/f'out{i}'
            sp.run(n.PARENT+['measure',child,'input','config',out,'--mode','pilot','--min-khz','1',
                            '--max-khz','1','--rust-sensor','avia-quick-shack','--track-child'],
                   check=True,stdout=sp.DEVNULL)
            data = json.loads((out/'performance.json').read_text())
            usage = data['cpu_percent']*data['wall_s']
            if i == 0:
                self.assertGreater(data['max_rss_kib'],48000)
                previous = usage
            else:
                self.assertLess(data['max_rss_kib'],24000)
                self.assertLess(usage,previous)


if __name__ == '__main__':
    unittest.main()
