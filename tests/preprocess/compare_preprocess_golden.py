#!/usr/bin/env python3
"""Compare two PLPREG01 v1 directories using docs/preprocess-tolerance-proposal.md.

Usage: python3 -B tests/preprocess/compare_preprocess_golden.py BASELINE CANDIDATE
Exit 0: all pass, 1: mismatch, 2: invalid/missing/non-finite data.
The baseline directory must contain a valid SHA256SUMS manifest.
"""
import argparse
import hashlib
import math
from pathlib import Path
import struct
import sys

U = 2.0 ** -53
R64 = 64.0 * U
COMPONENTS = {
    "s2a_avia": 1,
    "s2a_ouster": 2,
    "s2b_downsample": 3,
    "s3a_imu_init": 4,
    "s3b_init_attitude": 5,
}
MAGIC = b"PLPREG01"


def verify_manifest(directory):
    manifest = directory / "SHA256SUMS"
    if not manifest.is_file():
        raise ValueError(f"{manifest}: missing SHA256SUMS")
    entries = {}
    for line in manifest.read_text().splitlines():
        parts = line.split()
        if len(parts) != 2:
            raise ValueError(f"{manifest}: invalid line")
        digest, name = parts
        if name in entries:
            raise ValueError(f"{manifest}: duplicate entry {name}")
        entries[name] = digest
    expected = {name + ".bin" for name in COMPONENTS}
    if set(entries) != expected:
        raise ValueError("manifest must list exactly the 5 preprocess components")
    for name, digest in entries.items():
        path = directory / name
        if not path.is_file():
            raise ValueError(f"missing {path}")
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"SHA256 mismatch: {name}")


def read_records(path, expected_id):
    data = path.read_bytes()
    if len(data) < 20:
        raise ValueError(f"{path}: truncated header")
    magic, version, comp_id, count = struct.unpack_from("<8sIII", data, 0)
    if magic != MAGIC or version != 1 or comp_id != expected_id or count == 0:
        raise ValueError(f"{path}: invalid header/schema or empty records")
    off = 20
    records = []
    for _ in range(count):
        if off + 4 > len(data):
            raise ValueError(f"{path}: truncated input length")
        in_len, = struct.unpack_from("<I", data, off)
        off += 4
        if off + in_len + 4 > len(data):
            raise ValueError(f"{path}: truncated input payload")
        in_bytes = data[off:off + in_len]
        off += in_len
        out_len, = struct.unpack_from("<I", data, off)
        off += 4
        if off + out_len > len(data):
            raise ValueError(f"{path}: truncated output payload")
        out_bytes = data[off:off + out_len]
        off += out_len
        records.append((in_bytes, out_bytes))
    if off != len(data):
        raise ValueError(f"{path}: trailing bytes")
    return records


def check_finite_f32(raw, ctx):
    if len(raw) % 4 != 0:
        raise ValueError(f"{ctx}: misaligned f32 buffer")
    for v, in struct.iter_unpack("<f", raw):
        if not math.isfinite(v):
            raise ValueError(f"{ctx}: non-finite f32 value")


def check_finite_f64(raw, ctx):
    if len(raw) % 8 != 0:
        raise ValueError(f"{ctx}: misaligned f64 buffer")
    for v, in struct.iter_unpack("<d", raw):
        if not math.isfinite(v):
            raise ValueError(f"{ctx}: non-finite f64 value")


def mat3_mul_at_b(a, b):
    """Compute A^T * B for row-major 3x3 matrices."""
    out = [0.0] * 9
    for r in range(3):
        for c in range(3):
            out[3 * r + c] = (
                a[0 * 3 + r] * b[0 * 3 + c]
                + a[1 * 3 + r] * b[1 * 3 + c]
                + a[2 * 3 + r] * b[2 * 3 + c]
            )
    return out


def det3(r):
    """Determinant of a row-major 3x3 matrix."""
    return (
        r[0] * (r[4] * r[8] - r[5] * r[7])
        - r[1] * (r[3] * r[8] - r[5] * r[6])
        + r[2] * (r[3] * r[7] - r[4] * r[6])
    )


def max_ortho_err(r):
    """Maximum | (R^T * R - I)_ij | for a row-major 3x3 matrix."""
    rt_r = mat3_mul_at_b(r, r)
    err = 0.0
    for row in range(3):
        for col in range(3):
            target = 1.0 if row == col else 0.0
            diff = abs(rt_r[3 * row + col] - target)
            if diff > err:
                err = diff
    return err


def so3_log_stable(r):
    """Independent stable SO(3) logarithm for rotation error comparison (radians)."""
    tr = r[0] + r[4] + r[8]
    c = 0.5 * (tr - 1.0)
    k = (r[7] - r[5], r[2] - r[6], r[3] - r[1])
    k_norm = math.sqrt(k[0] * k[0] + k[1] * k[1] + k[2] * k[2])
    if c < -1.0 + 5e-8:
        # Near pi: extract axis from symmetric part (R + R^T)/2 - c*I.
        s = [
            0.5 * (r[0] + r[0]) - c, 0.5 * (r[1] + r[3]), 0.5 * (r[2] + r[6]),
            0.5 * (r[3] + r[1]), 0.5 * (r[4] + r[4]) - c, 0.5 * (r[5] + r[7]),
            0.5 * (r[6] + r[2]), 0.5 * (r[7] + r[5]), 0.5 * (r[8] + r[8]) - c,
        ]
        diag = (s[0], s[4], s[8])
        idx = 0
        if diag[1] > diag[idx]:
            idx = 1
        if diag[2] > diag[idx]:
            idx = 2
        col = (s[0 * 3 + idx], s[1 * 3 + idx], s[2 * 3 + idx])
        cn = math.sqrt(col[0] * col[0] + col[1] * col[1] + col[2] * col[2])
        axis = (col[0] / cn, col[1] / cn, col[2] / cn) if cn > 0.0 else (1.0, 0.0, 0.0)
        if axis[0] * k[0] + axis[1] * k[1] + axis[2] * k[2] < 0.0:
            axis = (-axis[0], -axis[1], -axis[2])
        angle = math.atan2(0.5 * k_norm, c)
        return (angle * axis[0], angle * axis[1], angle * axis[2])
    if k_norm == 0.0:
        if c > 0.5:
            return (0.0, 0.0, 0.0)
        raise ValueError(f"invalid rotation matrix in so3_log_stable (c={c:.6g}, k_norm=0)")
    angle = math.atan2(0.5 * k_norm, c)
    if angle < 1e-3:
        return (0.5 * k[0], 0.5 * k[1], 0.5 * k[2])
    scale = angle / k_norm
    return (scale * k[0], scale * k[1], scale * k[2])


def compare_s2a(name, i, b_out, c_out):
    if len(b_out) < 4 or len(c_out) < 4:
        raise ValueError(f"{name}[{i}]: truncated output")
    bn, = struct.unpack_from("<I", b_out, 0)
    cn, = struct.unpack_from("<I", c_out, 0)
    exp_b = 4 + bn * 24
    exp_c = 4 + cn * 24
    if len(b_out) != exp_b or len(c_out) != exp_c:
        raise ValueError(f"{name}[{i}]: invalid output length")
    check_finite_f32(b_out[4:4 + bn * 20], f"{name}[{i}] baseline points")
    check_finite_f32(c_out[4:4 + cn * 20], f"{name}[{i}] candidate points")
    if bn != cn:
        return f"n_out:{bn}!={cn}"
    bp = b_out[4:4 + bn * 20]
    cp = c_out[4:4 + cn * 20]
    if bp != cp:
        for p in range(bn * 5):
            if bp[4 * p:4 * p + 4] != cp[4 * p:4 * p + 4]:
                bv, = struct.unpack_from("<f", bp, 4 * p)
                cv, = struct.unpack_from("<f", cp, 4 * p)
                return f"point:{p // 5},field:{p % 5},b:{bv:.9g},c:{cv:.9g}"
    bi = b_out[4 + bn * 20:]
    ci = c_out[4 + cn * 20:]
    if bi != ci:
        return "source_indices differ"
    return ""


def parse_s2b_in_n(b_in):
    if len(b_in) < 9:
        raise ValueError("s2b: truncated input")
    n_in, = struct.unpack_from("<I", b_in, 5)
    if len(b_in) != 9 + n_in * 20:
        raise ValueError("s2b: invalid input length")
    return n_in


def compare_s2b(i, b_in, b_out, c_out):
    n_in = parse_s2b_in_n(b_in)
    def split(buf, side):
        if len(buf) < 8:
            raise ValueError(f"s2b[{i}] {side}: truncated output")
        n_out, = struct.unpack_from("<I", buf, 0)
        pts_end = 4 + n_out * 20
        if pts_end + 4 > len(buf):
            raise ValueError(f"s2b[{i}] {side}: truncated points/time_seq")
        pts = buf[4:pts_end]
        check_finite_f32(pts, f"s2b[{i}] {side} points")
        n_grp, = struct.unpack_from("<I", buf, pts_end)
        seq_end = pts_end + 4 + n_grp * 4
        assign_end = seq_end + n_in * 4
        if len(buf) != assign_end:
            raise ValueError(f"s2b[{i}] {side}: invalid output length ({len(buf)} != {assign_end})")
        return n_out, pts, buf[pts_end:seq_end], buf[seq_end:assign_end]

    bn, bp, bseq, bass = split(b_out, "baseline")
    cn, cp, cseq, cass = split(c_out, "candidate")
    if bn != cn:
        return f"n_out:{bn}!={cn}"
    if bp != cp:
        for p in range(bn * 5):
            if bp[4 * p:4 * p + 4] != cp[4 * p:4 * p + 4]:
                bv, = struct.unpack_from("<f", bp, 4 * p)
                cv, = struct.unpack_from("<f", cp, 4 * p)
                return f"point:{p // 5},field:{p % 5},b:{bv:.9g},c:{cv:.9g}"
    if bseq != cseq:
        return "time_seq differs"
    if bass != cass:
        return "voxel_assignment differs"
    return ""


def compare_vec3_r64(bv, cv, label):
    scale = max(abs(x) for x in bv)
    for j in range(3):
        if abs(cv[j] - bv[j]) > R64 * scale + R64 * abs(bv[j]):
            return f"{label}[{j}]:b={bv[j]:.17g},c={cv[j]:.17g}"
    return ""


def compare_s3a(i, b_out, c_out):
    if len(b_out) != 54 or len(c_out) != 54:
        raise ValueError(f"s3a[{i}]: invalid output length")
    check_finite_f64(b_out[:48], f"s3a[{i}] baseline")
    check_finite_f64(c_out[:48], f"s3a[{i}] candidate")
    b_acc = struct.unpack_from("<3d", b_out, 0)
    b_gyr = struct.unpack_from("<3d", b_out, 24)
    c_acc = struct.unpack_from("<3d", c_out, 0)
    c_gyr = struct.unpack_from("<3d", c_out, 24)
    b_first, b_n, b_need = struct.unpack_from("<BiB", b_out, 48)
    c_first, c_n, c_need = struct.unpack_from("<BiB", c_out, 48)
    if b_first not in (0, 1) or c_first not in (0, 1) or b_need not in (0, 1) or c_need not in (0, 1):
        raise ValueError(f"s3a[{i}]: invalid bool flag")
    err = compare_vec3_r64(b_acc, c_acc, "mean_acc")
    if err:
        return err
    err = compare_vec3_r64(b_gyr, c_gyr, "mean_gyr")
    if err:
        return err
    if b_first != c_first:
        return f"b_first_frame:{b_first}!={c_first}"
    if b_n != c_n:
        return f"init_iter_num:{b_n}!={c_n}"
    if b_need != c_need:
        return f"imu_need_init:{b_need}!={c_need}"
    return ""


def compare_s3b(i, b_out, c_out):
    if len(b_out) != 97 or len(c_out) != 97:
        raise ValueError(f"s3b[{i}]: invalid output length")
    check_finite_f64(b_out[1:97], f"s3b[{i}] baseline")
    check_finite_f64(c_out[1:97], f"s3b[{i}] candidate")
    b_branch = b_out[0]
    c_branch = c_out[0]
    if b_branch not in (0, 1, 2) or c_branch not in (0, 1, 2):
        raise ValueError(f"s3b[{i}]: invalid branch")
    b_rot = struct.unpack_from("<9d", b_out, 1)
    c_rot = struct.unpack_from("<9d", c_out, 1)
    b_acc = struct.unpack_from("<3d", b_out, 73)
    c_acc = struct.unpack_from("<3d", c_out, 73)
    if b_branch != c_branch:
        return f"branch:{b_branch}!={c_branch}"
    b_det = det3(b_rot)
    b_ortho = max_ortho_err(b_rot)
    if abs(b_det - 1.0) > 1e-12 or b_ortho > 1e-12:
        raise ValueError(f"s3b[{i}]: invalid baseline rotation (det={b_det:.6g}, ortho={b_ortho:.3e})")
    c_det = det3(c_rot)
    c_ortho = max_ortho_err(c_rot)
    if abs(c_det - 1.0) > 1e-12 or c_ortho > 1e-12:
        return f"non_rotation:det={c_det:.6g},ortho={c_ortho:.3e}"
    delta = so3_log_stable(mat3_mul_at_b(b_rot, c_rot))
    for j in range(3):
        if abs(delta[j]) > R64:
            return f"rot_boxminus[{j}]:{delta[j]:.17g}"
    return compare_vec3_r64(b_acc, c_acc, "acc")


def compare_component(name, baseline, candidate):
    comp_id = COMPONENTS[name]
    b_recs = read_records(baseline / (name + ".bin"), comp_id)
    c_recs = read_records(candidate / (name + ".bin"), comp_id)
    if len(b_recs) != len(c_recs):
        raise ValueError(f"{name}: record count mismatch ({len(b_recs)} != {len(c_recs)})")
    failed = 0
    first = ""
    for i, ((bi, bo), (ci, co)) in enumerate(zip(b_recs, c_recs)):
        if bi != ci:
            raise ValueError(f"{name}[{i}]: input bits differ")
        if name in ("s2a_avia", "s2a_ouster"):
            err = compare_s2a(name, i, bo, co)
        elif name == "s2b_downsample":
            err = compare_s2b(i, bi, bo, co)
        elif name == "s3a_imu_init":
            err = compare_s3a(i, bo, co)
        else:
            err = compare_s3b(i, bo, co)
        if err:
            failed += 1
            if not first:
                first = f" first=record:{i},{err}"
    print(f"{'FAIL' if failed else 'PASS'} {name}: {failed}/{len(b_recs)} records differ{first}")
    return failed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    try:
        verify_manifest(args.baseline)
        for directory in (args.baseline, args.candidate):
            files = {p.name for p in directory.glob("*.bin")}
            if files != {n + ".bin" for n in COMPONENTS}:
                raise ValueError(f"{directory}: expected exactly the 5 .bin files")
        failed = [compare_component(name, args.baseline, args.candidate) for name in COMPONENTS]
        return int(any(failed))
    except (OSError, ValueError, struct.error) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
