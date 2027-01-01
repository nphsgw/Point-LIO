import sys
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
import native_external as ext
import native_perf as perf


class External(unittest.TestCase):
    def test_mapping(self):
        for name in [f'glim-flatwall-{i:02}' for i in range(1, 9)] + ['ncd-maths-hard']:
            maths = name == 'ncd-maths-hard'
            sensor = 'ouster-nc-quad-easy' if maths else 'avia-quick-shack'
            config = name if maths else sensor
            for variant in ('D0', 'TL'):
                cmd = perf.command(Path('/build'), name, variant, True, Path('/out'), dict(low=1, high=2))
                self.assertIn(sensor, cmd)
                self.assertIn('/config/'+config+'.yaml', ' '.join(cmd))
                self.assertIn('/phase4-4d6d13b/'+name+'.plin', ' '.join(cmd))

    def test_source(self):
        expected_names = [f"glim-flatwall-{i:02}" for i in range(1, 9)] + ["ncd-maths-hard"]
        self.assertEqual(ext.clock.EXTERNAL, expected_names)
        for name in ext.clock.EXTERNAL:
            expected = 'special' if name == 'ncd-maths-hard' else 'dev'
            self.assertEqual(ext.source('dev', 'special', name), expected)

    def test_math_linkers(self):
        root = Path('/special')
        with patch('subprocess.check_output', return_value='Linker: LLD 23') as read:
            self.assertEqual(set(ext.math_linkers(root)),
                             {str(root/v/k) for v in ('D0','TL') for k in ('baseline','timed')})
            self.assertEqual(read.call_count, 4)
            read.return_value = 'unknown'
            with self.assertRaises(ValueError):
                ext.math_linkers(root)

    def test_thresholds(self):
        for key in ('wall_s', 'frame_ms_p95', 'max_rss_kib'):
            ratios = dict.fromkeys(('wall_s', 'frame_ms_p95', 'max_rss_kib'), [1.05]*10)
            self.assertTrue(ext.screen(ratios))
            ratios[key] = [1.051]*10
            self.assertFalse(ext.screen(ratios))

    def test_order_bias(self):
        self.assertFalse(ext.screen(dict(wall_s=[.94,1.02]*5, frame_ms_p95=[1]*10, max_rss_kib=[1]*10)))


if __name__ == '__main__':
    unittest.main()
