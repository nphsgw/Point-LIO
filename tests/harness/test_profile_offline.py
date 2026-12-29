from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
from profile_offline import frame_summary
sys.path.pop(0)


class ProfileOfflineTests(unittest.TestCase):
    def test_warmup_is_excluded_and_counts_are_verified(self):
        with tempfile.TemporaryDirectory() as directory:
            samples = Path(directory) / 'profile-frames.tsv'
            samples.write_text('synced_frames\t12\n' +
                               ''.join(f'{frame}\t1\t1\t1\n' for frame in range(5, 11)) +
                               '11\t0.001\t0.001\t0.001\n12\t0.003\t0.001\t0.003\n')
            result = frame_summary(samples, 8)
            self.assertEqual(result['frames'], 8)
            self.assertEqual(result['measured_frames'], 2)
            self.assertEqual(result['synced_frames'], 12)
            self.assertAlmostEqual(result['frame_ms_p50'], 5.0)
            self.assertAlmostEqual(result['frame_ms_p95'], 6.8)
            self.assertAlmostEqual(result['frame_ms_p99'], 6.96)
            with self.assertRaisesRegex(ValueError, 'frame count'):
                frame_summary(samples, 9)

    def test_bad_sample_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            samples = Path(directory) / 'profile-frames.tsv'
            samples.write_text('synced_frames\t11\n11\t0.001\t0.001\tnan\n')
            with self.assertRaisesRegex(ValueError, 'finite'):
                frame_summary(samples, 1)

    def test_missing_post_warmup_frame_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            samples = Path(directory) / 'profile-frames.tsv'
            for index in (11, 12, 14):
                with self.subTest(index=index):
                    samples.write_text(f'synced_frames\t12\n{index}\t0.001\t0.001\t0.001\n')
                    with self.assertRaisesRegex(ValueError, 'synchronized frame'):
                        frame_summary(samples, 1)
            for count in (12, 13):
                with self.subTest(count=count, indices=(11, 13)):
                    samples.write_text(f'synced_frames\t{count}\n11\t0.001\t0.001\t0.001\n'
                                       '13\t0.001\t0.001\t0.001\n')
                    with self.assertRaisesRegex(ValueError, 'synchronized frame'):
                        frame_summary(samples, 2)


if __name__ == '__main__':
    unittest.main()
