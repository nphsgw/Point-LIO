#!/usr/bin/env python3
"""bag から LiDAR と IMU を取り出し、ハーネスの入力ファイルを書く(形式は docs/harness-input-format.md)。

ペイロードは bag に記録された ROS1 のシリアライズのまま書く。並びは bag の記録時刻の順(rosbag の読み出し順)。
使い方(Docker 内): extract_input.py <bag> <正準設定 YAML> <出力ファイル> [--append-bag <次のbag> ...]
"""
import argparse
import os
import tempfile
import struct
import sys

import rosbag
import yaml

KIND = {"sensor_msgs/Imu": 1, "sensor_msgs/PointCloud2": 2, "livox_ros_driver/CustomMsg": 3}
MD5 = {"sensor_msgs/Imu": "6a62c6daae103f4ff57a132d6f95cec2",
       "sensor_msgs/PointCloud2": "1158d486dd51d683ce2f1be655c3c181",
       "livox_ros_driver/CustomMsg": "e4d6829bdfe657cb6c21a746c86b21a6"}
HEAD = struct.Struct("<B3xIIIII")


def records(paths, lid, imu):
    last = None
    tail = set()
    for path in paths:
        boundary = last
        previous = tail.copy()
        seen = False
        with rosbag.Bag(path) as bag:
            for topic, raw, t in bag.read_messages(topics=[lid, imu], raw=True):
                datatype, data, md5, _, _ = raw
                if datatype not in KIND or md5 != MD5[datatype]:
                    sys.exit("unexpected type on %s: %s %s" % (topic, datatype, md5))
                if (topic == imu) != (datatype == "sensor_msgs/Imu"):
                    sys.exit("topic %s has type %s" % (topic, datatype))
                seen = True
                stamp = (t.secs, t.nsecs)
                if last is not None and stamp < last:
                    sys.exit("bag time goes backwards in %s" % path)
                data = bytes(data)
                if stamp != last:
                    tail.clear()
                if stamp == boundary and (topic, data) in previous:
                    sys.exit("duplicate at bag boundary in %s" % path)
                tail.add((topic, data))
                last = stamp
                yield datatype, data, t
        if not seen:
            sys.exit("empty selection in %s" % path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("config")
    parser.add_argument("out")
    parser.add_argument("--append-bag", action="append", default=[])
    args = parser.parse_args()
    with open(args.config) as f:
        common = yaml.safe_load(f)["common"]
    lid, imu = common["lid_topic"], common["imu_topic"]
    counts = {}
    if os.path.lexists(args.out):
        sys.exit("output already exists")
    with tempfile.NamedTemporaryFile(dir=os.path.dirname(os.path.abspath(args.out))) as f:
        f.write(b"PLIOIN01" + struct.pack("<II", 1, 0))
        for datatype, data, t in records([args.bag] + args.append_bag, lid, imu):
            st_sec, st_nsec = struct.unpack_from("<II", data, 4)
            f.write(HEAD.pack(KIND[datatype], t.secs, t.nsecs, st_sec, st_nsec, len(data)))
            f.write(data)
            counts[datatype] = counts.get(datatype, 0) + 1
        if len(counts) != 2 or "sensor_msgs/Imu" not in counts:
            sys.exit("expected LiDAR and IMU messages, got %s" % counts)
        f.flush()
        os.link(f.name, args.out)
    print(" ".join("%s=%d" % kv for kv in sorted(counts.items())))


if __name__ == "__main__":
    main()
