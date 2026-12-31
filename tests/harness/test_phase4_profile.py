import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'eval'))
import profile_offline as profile
import maths_calibration
sys.path.pop(0)


class Phase4Test(unittest.TestCase):
    def test_maths_calibration(self):
        config = 'eval/config/canonical/ouster-nc-quad-easy.yaml'
        mapping = 'rust/pointlio-event-loop/src/mapping.rs'
        for variant in 'ABC':
            with self.subTest(variant=variant), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                out = root / 'export'
                out.mkdir()
                for name in ([config, mapping] if variant == 'C' else [config]):
                    path = root / name
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_bytes(subprocess.check_output(
                        ['git', 'show', variant + '-v1:' + name], cwd=REPO))
                original = (root / config).read_text()
                if variant == 'C':
                    rust = (root / mapping).read_text()
                maths_calibration.prepare(root, out, variant)
                self.assertEqual((root / config).read_text(), original)
                expected = original.replace('  extrinsic_T:\n' + '  - 0.0\n' * 3,
                                            '  extrinsic_T:\n  - 0.014\n  - -0.012\n  - -0.015\n')
                self.assertNotEqual(expected, original)
                self.assertEqual((out / 'config/ncd-maths-hard.yaml').read_text(), expected)
                patch = (out / 'calibration.patch').read_text()
                self.assertIn('+++ b/' + config, patch)
                self.assertEqual(mapping in patch, variant == 'C')
                if variant == 'C':
                    changed = (root / mapping).read_text()
                    self.assertEqual(changed.count('[0.014, -0.012, -0.015]'), 1)
                    self.assertEqual(changed.replace('[0.014, -0.012, -0.015]', '[0.; 3]'), rust)
                    with self.assertRaises(ValueError):
                        maths_calibration.prepare(root, out, variant)

    def test_tagged_instrumentation(self):
        for tag in ('A-v1', 'B-v1', 'C-v1'):
            with self.subTest(tag=tag), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                files = ['rust/pointlio-event-loop/src/front.rs', 'rust/pointlio-event-loop/src/lib.rs'] if tag == 'C-v1' else ['src/laserMapping.cpp', 'src/offline_main.cpp']
                for file in files:
                    p = root / file
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_bytes(subprocess.check_output(['git', 'show', tag+':'+file], cwd=REPO))
                if tag == 'C-v1':
                    profile.instrument_rust(root)
                else:
                    profile.instrument(root)
                self.assertIn('profile-frames.tsv', p.read_text())
                with self.assertRaises(ValueError):
                    (profile.instrument_rust if tag == 'C-v1' else profile.instrument)(root)

    def test_clock_restore(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            lo, hi = [root / ('scaling_'+x+'_freq') for x in ('min', 'max')]
            lo.write_text('100')
            hi.write_text('500')
            with self.assertRaisesRegex(RuntimeError, 'injected'):
                with profile.fixed_frequency(root, 300):
                    self.assertEqual((lo.read_text(), hi.read_text()), ('300', '300'))
                    raise RuntimeError('injected')
            self.assertEqual((lo.read_text(), hi.read_text()), ('100', '500'))
            with self.assertRaises(ValueError):
                with profile.fixed_frequency(root, 999):
                    self.fail('out-of-range clock accepted')


if __name__ == '__main__':
    unittest.main()
