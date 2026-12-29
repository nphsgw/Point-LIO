#!/usr/bin/env python3
"""Contract tests for tests/ivox/compare_ivox_golden.py."""
from __future__ import annotations

from pathlib import Path
import struct
import tempfile
import unittest

import compare_ivox_golden as cmp_ivox


def pack_file(cid: int, records: list[tuple[bytes, bytes]], magic: bytes = cmp_ivox.MAGIC, ver: int = cmp_ivox.VERSION) -> bytes:
    parts = [magic, struct.pack("<III", ver, cid, len(records))]
    for inp, out in records:
        parts.append(struct.pack("<I", len(inp)))
        parts.append(inp)
        parts.append(struct.pack("<I", len(out)))
        parts.append(out)
    return b"".join(parts)


def make_fixture(root: Path) -> None:
    root.mkdir(parents=True, exist_ok=True)
    out1 = struct.pack("<IIIQI", 2, 1, 2, 0x123456789ABCDEF0, 1) + struct.pack("<I", 0)
    (root / "ivox_add_lru.bin").write_bytes(pack_file(1, [(b"in1", out1)]))
    out2 = (
        struct.pack("<IBI", 1, 1, 1)
        + struct.pack("<ffffId", 1.0, 2.0, 3.0, 4.0, 0, 0.25)
        + struct.pack("<BIdBd", 0, 0, 0.0, 1, 25.0)
    )
    (root / "ivox_knn.bin").write_bytes(pack_file(2, [(b"in2", out2)]))
    out3 = struct.pack("<Iffff", 1, 1.5, -2.5, 3.5, 10.0)
    (root / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)]))
    out4 = struct.pack("<IIffffBIIIQ", 1, 1, 1.0, 2.0, 3.0, 4.0, 1, 0, 1, 0, 0xCAFEBABE)
    (root / "s3c_init_map.bin").write_bytes(pack_file(4, [(b"in4", out4)]))
    out5 = struct.pack("<IIIIIIQ", 1, 1, 0, 0, 1, 0, 0xDEADBEEF)
    (root / "s8_map_incremental.bin").write_bytes(pack_file(5, [(b"in5", out5)]))


class CompareIvoxGoldenTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name) / "base"
        self.cand = Path(self.tmp.name) / "cand"
        make_fixture(self.base)
        make_fixture(self.cand)

    def test_exact_match_passes(self):
        self.assertEqual(cmp_ivox.main([str(self.base), str(self.cand)]), 0)

    def test_f32_1ulp_diff_fails(self):
        bits = struct.unpack("<I", struct.pack("<f", 1.5))[0] + 1
        bad = struct.unpack("<f", struct.pack("<I", bits))[0]
        out3 = struct.pack("<Iffff", 1, bad, -2.5, 3.5, 10.0)
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)]))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 1)

    def test_f32_neg_zero_vs_pos_zero_fails(self):
        out_pos = struct.pack("<Iffff", 1, 0.0, 1.0, 2.0, 3.0)
        out_neg = struct.pack("<Iffff", 1, -0.0, 1.0, 2.0, 3.0)
        (self.base / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out_pos)]))
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out_neg)]))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 1)

    def test_f64_1ulp_diff_fails(self):
        bits = struct.unpack("<Q", struct.pack("<d", 0.25))[0] + 1
        bad = struct.unpack("<d", struct.pack("<Q", bits))[0]
        out2 = (
            struct.pack("<IBI", 1, 1, 1)
            + struct.pack("<ffffId", 1.0, 2.0, 3.0, 4.0, 0, bad)
            + struct.pack("<BIdBd", 0, 0, 0.0, 1, 25.0)
        )
        (self.cand / "ivox_knn.bin").write_bytes(pack_file(2, [(b"in2", out2)]))
        self.assertEqual(cmp_ivox.main(["--component", "ivox_knn", str(self.base), str(self.cand)]), 1)

    def test_discrete_diff_fails(self):
        out5 = struct.pack("<IIIIIIQ", 1, 1, 0, 0, 2, 0, 0xDEADBEEF)
        (self.cand / "s8_map_incremental.bin").write_bytes(pack_file(5, [(b"in5", out5)]))
        self.assertEqual(cmp_ivox.main(["--component", "s8_map_incremental", str(self.base), str(self.cand)]), 1)

    def test_nan_exits_2(self):
        out3 = struct.pack("<Iffff", 1, float("nan"), -2.5, 3.5, 10.0)
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)]))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)

    def test_inf_exits_2(self):
        out2 = (
            struct.pack("<IBI", 1, 1, 1)
            + struct.pack("<ffffId", 1.0, 2.0, 3.0, 4.0, 0, 0.25)
            + struct.pack("<BIdBd", 0, 0, 0.0, 1, float("inf"))
        )
        (self.cand / "ivox_knn.bin").write_bytes(pack_file(2, [(b"in2", out2)]))
        self.assertEqual(cmp_ivox.main(["--component", "ivox_knn", str(self.base), str(self.cand)]), 2)

    def test_input_mismatch_exits_2(self):
        out1 = struct.pack("<IIIQI", 2, 1, 2, 0x123456789ABCDEF0, 1) + struct.pack("<I", 0)
        (self.cand / "ivox_add_lru.bin").write_bytes(pack_file(1, [(b"DIFF", out1)]))
        self.assertEqual(cmp_ivox.main(["--component", "ivox_add_lru", str(self.base), str(self.cand)]), 2)

    def test_bad_magic_version_cid_bool_trunc_trailing_empty_exit_2(self):
        out3 = struct.pack("<Iffff", 1, 1.5, -2.5, 3.5, 10.0)
        # Bad magic
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)], magic=b"BADMAGIC"))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Bad version
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)], ver=2))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Bad component id
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(4, [(b"in3", out3)]))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Truncated file
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)])[:-2])
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Trailing bytes
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3)]) + b"\x00")
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Record count mismatch
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, [(b"in3", out3), (b"in3", out3)]))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Empty component (0 records)
        (self.base / "point_body_to_world.bin").write_bytes(pack_file(3, []))
        (self.cand / "point_body_to_world.bin").write_bytes(pack_file(3, []))
        self.assertEqual(cmp_ivox.main(["--component", "point_body_to_world", str(self.base), str(self.cand)]), 2)
        # Invalid bool byte
        bad_bool = (
            struct.pack("<IBI", 1, 2, 1)
            + struct.pack("<ffffId", 1.0, 2.0, 3.0, 4.0, 0, 0.25)
            + struct.pack("<BIdBd", 0, 0, 0.0, 1, 25.0)
        )
        (self.cand / "ivox_knn.bin").write_bytes(pack_file(2, [(b"in2", bad_bool)]))
        self.assertEqual(cmp_ivox.main(["--component", "ivox_knn", str(self.base), str(self.cand)]), 2)


if __name__ == "__main__":
    unittest.main()
