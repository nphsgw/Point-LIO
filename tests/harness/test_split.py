"""ROS integration tests for split recordings. Run in the fixed noetic image."""
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import rosbag
import rospy
from sensor_msgs.msg import Imu, PointCloud2

ROOT = Path(__file__).resolve().parents[2]


class SplitTest(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.config = self.root / 'config.yaml'
        self.config.write_text('common: {lid_topic: /lid, imu_topic: /imu}')
        self.first = self.bag('first', [(1, 7), (2, 4), (2, 3)])

    def bag(self, name, events):
        path = self.root / name
        with rosbag.Bag(str(path), 'w') as bag:
            for stamp, seq in events:
                msg = Imu() if seq % 2 else PointCloud2()
                msg.header.seq = seq
                msg.header.stamp = rospy.Time(seq)
                bag.write('/imu' if seq % 2 else '/lid', msg, rospy.Time(stamp))
        return path

    def extract(self, name, first, *parts):
        target = self.root / name
        args = [sys.executable, str(ROOT / 'eval/extract_input.py'), first, self.config, target]
        for part in parts:
            args.extend(['--append-bag', part])
        return subprocess.run(args, capture_output=True, text=True), target

    def test_ties_and_header_reversal(self):
        extra = [(2, 1), (3, 6)]
        second = self.bag('second', extra)
        one, x = self.extract('one', self.first)
        two, y = self.extract('two', self.first, second)
        for p in [one, two]:
            self.assertEqual(p.returncode, 0, p.stderr)
        # The reader can break same-time ties across topics differently in a
        # rewritten bag. Preserve each original reader's order, then file order.
        result = y.read_bytes()
        self.assertEqual(result[:x.stat().st_size], x.read_bytes())
        offset = x.stat().st_size
        for stamp, seq in extra:
            kind, sec, ns, header, hns, size = struct.unpack_from('<B3xIIIII', result, offset)
            self.assertEqual((kind, sec, ns, header, hns), (1 if seq % 2 else 2, stamp, 0, seq, 0))
            offset += 24 + size
        self.assertEqual(offset, len(result))

    def test_reject(self):
        for events, why in [([(1, 1)], 'backwards'), ([(2, 5), (2, 4)], 'duplicate'),
                            ([], 'empty')]:
            with self.subTest(events=events):
                proc, target = self.extract(why, self.first, self.bag('second', events))
                self.assertNotEqual(proc.returncode, 0)
                self.assertIn(why, proc.stderr)
                self.assertFalse(target.exists())

    def test_keep_existing(self):
        out = self.root / 'existing'
        out.write_bytes(b'keep')
        proc, _ = self.extract(out.name, self.first, self.bag('tail', [(3, 2)]))
        self.assertNotEqual(proc.returncode, 0)
        self.assertEqual(out.read_bytes(), b'keep')
