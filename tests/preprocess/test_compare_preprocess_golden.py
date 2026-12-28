#!/usr/bin/env python3
"""Contract tests for compare_preprocess_golden.py."""
import hashlib
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare_preprocess_golden as cmp_pre


def encode_file(comp_id, records):
    buf = bytearray(struct.pack("<8sIII", b"PLPREG01", 1, comp_id, len(records)))
    for inp, out in records:
        buf.extend(struct.pack("<I", len(inp)))
        buf.extend(inp)
        buf.extend(struct.pack("<I", len(out)))
        buf.extend(out)
    return bytes(buf)


def write_dir(path, files):
    path.mkdir(parents=True, exist_ok=True)
    lines = []
    for name in cmp_pre.COMPONENTS:
        data = files[name]
        (path / (name + ".bin")).write_bytes(data)
        lines.append(f"{hashlib.sha256(data).hexdigest()}  {name}.bin")
    (path / "SHA256SUMS").write_text("\n".join(lines) + "\n")


def rot_x(theta):
    c, s = math.cos(theta), math.sin(theta)
    return (1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)


def bump_f32_ulp(val, ulps):
    bits, = struct.unpack("<I", struct.pack("<f", val))
    return struct.unpack("<f", struct.pack("<I", bits + ulps))[0]


def make_fixture():
    s2a_in = struct.pack("<iiddI", 6, 1, 0.5, 100.0, 1) + b"\x00" * 19
    s2a_out = struct.pack("<I5fI", 1, 1.0, 2.0, 3.0, 10.0, 0.5, 0)
    s2b_in = struct.pack("<fBI5f", 0.5, 1, 1, 1.0, 2.0, 3.0, 10.0, 0.5)
    s2b_out = struct.pack("<I5fII I", 1, 1.0, 2.0, 3.0, 10.0, 0.5, 1, 1, 0)
    s3a_in = struct.pack("<Bi6dI", 1, 1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)
    s3a_out = struct.pack("<6dBiB", 0.1, -0.2, 9.81, 0.01, -0.02, 0.03, 0, 50, 1)
    s3b_in = struct.pack("<7d", 0.0, 0.0, 9.81, 0.0, 0.0, -9.81, 9.81)
    s3b_out = struct.pack("<B9d3d", 2, *rot_x(0.3), 0.0, 2.9, 9.37)
    return {
        "s2a_avia": [(s2a_in, s2a_out)],
        "s2a_ouster": [(struct.pack("<iiddI", 1, 3, 4.0, 100.0, 1) + b"\x00" * 29, s2a_out)],
        "s2b_downsample": [(s2b_in, s2b_out)],
        "s3a_imu_init": [(s3a_in, s3a_out)],
        "s3b_init_attitude": [(s3b_in, s3b_out)],
    }


def run_cli(base_dir, cand_dir):
    script = Path(__file__).resolve().parent / "compare_preprocess_golden.py"
    return subprocess.run([sys.executable, "-B", str(script), str(base_dir), str(cand_dir)],
                          capture_output=True, text=True)


class ComparePreprocessGoldenTest(unittest.TestCase):
    def run_case(self, mutate_fn):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            base_recs = make_fixture()
            cand_recs = make_fixture()
            mutate_fn(base_recs, cand_recs)
            write_dir(root / "base", {k: encode_file(cmp_pre.COMPONENTS[k], v) for k, v in base_recs.items()})
            write_dir(root / "cand", {k: encode_file(cmp_pre.COMPONENTS[k], v) for k, v in cand_recs.items()})
            return run_cli(root / "base", root / "cand")

    def test_exact_pass(self):
        r = self.run_case(lambda b, c: None)
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)

    def test_s2a_and_s2b_reject_f32_ulp_and_negative_zero(self):
        for comp in ("s2a_avia", "s2a_ouster", "s2b_downsample"):
            with self.subTest(comp=comp, mode="4ulp"):
                def mut(b, c, comp=comp):
                    inp, out = c[comp][0]
                    vals = list(struct.unpack_from("<5f", out, 4))
                    vals[3] = bump_f32_ulp(vals[3], 4)
                    c[comp][0] = (inp, out[:4] + struct.pack("<5f", *vals) + out[24:])
                r = self.run_case(mut)
                self.assertEqual(r.returncode, 1, r.stdout)
                self.assertIn(f"FAIL {comp}", r.stdout)
            with self.subTest(comp=comp, mode="1ulp"):
                def mut(b, c, comp=comp):
                    inp, out = c[comp][0]
                    vals = list(struct.unpack_from("<5f", out, 4))
                    vals[0] = bump_f32_ulp(vals[0], 1)
                    c[comp][0] = (inp, out[:4] + struct.pack("<5f", *vals) + out[24:])
                r = self.run_case(mut)
                self.assertEqual(r.returncode, 1, r.stdout)
            with self.subTest(comp=comp, mode="neg_zero"):
                def mut(b, c, comp=comp):
                    bi, bo = b[comp][0]
                    ci, co = c[comp][0]
                    b[comp][0] = (bi, bo[:4] + struct.pack("<f", 0.0) + bo[8:])
                    c[comp][0] = (ci, co[:4] + struct.pack("<f", -0.0) + co[8:])
                r = self.run_case(mut)
                self.assertEqual(r.returncode, 1, r.stdout)

    def test_discrete_mismatches_fail(self):
        def s2a_idx(b, c):
            inp, out = c["s2a_avia"][0]
            c["s2a_avia"][0] = (inp, out[:24] + struct.pack("<I", 1))
        def s2b_seq(b, c):
            inp, out = c["s2b_downsample"][0]
            c["s2b_downsample"][0] = (inp, out[:28] + struct.pack("<I", 2) + out[32:])
        def s2b_assign(b, c):
            inp, out = c["s2b_downsample"][0]
            c["s2b_downsample"][0] = (inp, out[:-4] + struct.pack("<I", 0xFFFFFFFF))
        def s3a_n(b, c):
            inp, out = c["s3a_imu_init"][0]
            c["s3a_imu_init"][0] = (inp, out[:49] + struct.pack("<i", 51) + out[53:])
        def s3a_need(b, c):
            inp, out = c["s3a_imu_init"][0]
            c["s3a_imu_init"][0] = (inp, out[:53] + bytes([0]))
        def s3b_branch(b, c):
            inp, out = c["s3b_init_attitude"][0]
            c["s3b_init_attitude"][0] = (inp, bytes([0]) + out[1:])
        for fn in (s2a_idx, s2b_seq, s2b_assign, s3a_n, s3a_need, s3b_branch):
            with self.subTest(fn=fn.__name__):
                self.assertEqual(self.run_case(fn).returncode, 1)

    def test_s3a_and_s3b_tolerances(self):
        u = 2.0 ** -53
        # S3a: within 10u passes; 200u and 1e-9 fail.
        def s3a_ok(b, c):
            inp, out = c["s3a_imu_init"][0]
            vals = list(struct.unpack_from("<6d", out, 0))
            vals[2] += 10 * u * abs(vals[2])
            c["s3a_imu_init"][0] = (inp, struct.pack("<6d", *vals) + out[48:])
        self.assertEqual(self.run_case(s3a_ok).returncode, 0)

        for mult in (200 * u, 1e-9):
            def s3a_bad(b, c, mult=mult):
                inp, out = c["s3a_imu_init"][0]
                vals = list(struct.unpack_from("<6d", out, 0))
                vals[2] += mult * abs(vals[2])
                c["s3a_imu_init"][0] = (inp, struct.pack("<6d", *vals) + out[48:])
            self.assertEqual(self.run_case(s3a_bad).returncode, 1)

        # S3b: rot perturbation 10u passes; 1e-9 rad fails; acc 1e-9 fails.
        def s3b_rot_ok(b, c):
            inp, out = c["s3b_init_attitude"][0]
            c["s3b_init_attitude"][0] = (inp, out[:1] + struct.pack("<9d", *rot_x(0.3 + 10 * u)) + out[73:])
        self.assertEqual(self.run_case(s3b_rot_ok).returncode, 0)

        def s3b_rot_bad(b, c):
            inp, out = c["s3b_init_attitude"][0]
            c["s3b_init_attitude"][0] = (inp, out[:1] + struct.pack("<9d", *rot_x(0.3 + 1e-9)) + out[73:])
        self.assertEqual(self.run_case(s3b_rot_bad).returncode, 1)

        def s3b_acc_bad(b, c):
            inp, out = c["s3b_init_attitude"][0]
            acc = list(struct.unpack_from("<3d", out, 73))
            acc[2] += 1e-9 * abs(acc[2])
            c["s3b_init_attitude"][0] = (inp, out[:73] + struct.pack("<3d", *acc))
        self.assertEqual(self.run_case(s3b_acc_bad).returncode, 1)

    def test_s3b_rejects_reflection_pi_diff_and_non_orthogonal(self):
        # BL-009 regression: b_rot = diag(1,-1,-1) vs c_rot = -I (reflection, det = -1).
        def mirror_vs_pi(b, c):
            bi, bo = b["s3b_init_attitude"][0]
            ci, co = c["s3b_init_attitude"][0]
            b_rot = (1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)
            c_rot = (-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)
            b["s3b_init_attitude"][0] = (bi, bytes([1]) + struct.pack("<9d", *b_rot) + bo[73:])
            c["s3b_init_attitude"][0] = (ci, bytes([1]) + struct.pack("<9d", *c_rot) + co[73:])
        r = self.run_case(mirror_vs_pi)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("non_rotation", r.stdout)

        # b_rot = I vs c_rot = diag(1,-1,-1) (180-deg difference, k_norm == 0, c == -1).
        def pi_diff(b, c):
            bi, bo = b["s3b_init_attitude"][0]
            ci, co = c["s3b_init_attitude"][0]
            b_rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
            c_rot = (1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)
            b["s3b_init_attitude"][0] = (bi, bytes([0]) + struct.pack("<9d", *b_rot) + bo[73:])
            c["s3b_init_attitude"][0] = (ci, bytes([0]) + struct.pack("<9d", *c_rot) + co[73:])
        r = self.run_case(pi_diff)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)

        # Non-orthogonal candidate matrix (+1e-9 on one entry).
        def non_ortho(b, c):
            inp, out = c["s3b_init_attitude"][0]
            rot = list(struct.unpack_from("<9d", out, 1))
            rot[0] += 1e-9
            c["s3b_init_attitude"][0] = (inp, out[:1] + struct.pack("<9d", *rot) + out[73:])
        r = self.run_case(non_ortho)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("non_rotation", r.stdout)

    def test_nonfinite_and_manifest_errors_exit_2(self):
        for comp in cmp_pre.COMPONENTS:
            for bad in (float("nan"), float("inf")):
                with self.subTest(comp=comp, bad=bad):
                    def mut(b, c, comp=comp, bad=bad):
                        inp, out = c[comp][0]
                        if comp in ("s2a_avia", "s2a_ouster", "s2b_downsample"):
                            c[comp][0] = (inp, out[:4] + struct.pack("<f", bad) + out[8:])
                        elif comp == "s3a_imu_init":
                            c[comp][0] = (inp, struct.pack("<d", bad) + out[8:])
                        else:
                            c[comp][0] = (inp, out[:1] + struct.pack("<d", bad) + out[9:])
                    self.assertEqual(self.run_case(mut).returncode, 2)

        def input_diff(b, c):
            inp, out = c["s2a_avia"][0]
            c["s2a_avia"][0] = (b"\x01" + inp[1:], out)
        self.assertEqual(self.run_case(input_diff).returncode, 2)

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            recs = make_fixture()
            files = {k: encode_file(cmp_pre.COMPONENTS[k], v) for k, v in recs.items()}
            write_dir(root / "base", files)
            write_dir(root / "cand", files)
            (root / "base" / "SHA256SUMS").write_text("0" * 64 + "  s2a_avia.bin\n")
            self.assertEqual(run_cli(root / "base", root / "cand").returncode, 2)


if __name__ == "__main__":
    unittest.main()
