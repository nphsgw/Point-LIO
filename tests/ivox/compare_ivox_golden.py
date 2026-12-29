#!/usr/bin/env python3
"""Compare iVox L2 component golden outputs (PLIVXG01 v1).

Usage:
  python3 -B tests/ivox/compare_ivox_golden.py [--component NAME] <base_dir> <cand_dir>

Exit codes:
  0: all checked components pass within docs/ivox-tolerance-proposal.md tolerances
  1: at least one record differs beyond tolerance
  2: invalid input, format error, missing file, input mismatch, or non-finite value
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import struct
import sys

MAGIC = b"PLIVXG01"
VERSION = 1

COMPONENTS = [
    (1, "ivox_add_lru"),
    (2, "ivox_knn"),
    (3, "point_body_to_world"),
    (4, "s3c_init_map"),
    (5, "s8_map_incremental"),
]


class FormatError(ValueError):
    pass


class Reader:
    def __init__(self, data: bytes, ctx: str):
        self.data = data
        self.pos = 0
        self.ctx = ctx

    def take(self, n: int) -> bytes:
        if n < 0 or self.pos + n > len(self.data):
            raise FormatError(f"{self.ctx}: unexpected EOF (need {n}, rem {len(self.data) - self.pos})")
        out = self.data[self.pos : self.pos + n]
        self.pos += n
        return out

    def u8(self) -> int:
        return self.take(1)[0]

    def u32(self) -> int:
        return struct.unpack("<I", self.take(4))[0]

    def i32(self) -> int:
        return struct.unpack("<i", self.take(4))[0]

    def u64(self) -> int:
        return struct.unpack("<Q", self.take(8))[0]

    def f32(self) -> tuple[float, bytes]:
        raw = self.take(4)
        val = struct.unpack("<f", raw)[0]
        if not math.isfinite(val):
            raise FormatError(f"{self.ctx}: non-finite f32 value ({val})")
        return val, raw

    def f64(self) -> tuple[float, bytes]:
        raw = self.take(8)
        val = struct.unpack("<d", raw)[0]
        if not math.isfinite(val):
            raise FormatError(f"{self.ctx}: non-finite f64 value ({val})")
        return val, raw

    def finish(self) -> None:
        if self.pos != len(self.data):
            raise FormatError(f"{self.ctx}: trailing {len(self.data) - self.pos} bytes")


def read_component_file(path: Path, expected_id: int) -> list[tuple[bytes, bytes]]:
    if not path.is_file():
        raise FormatError(f"missing file: {path}")
    r = Reader(path.read_bytes(), str(path))
    magic = r.take(8)
    if magic != MAGIC:
        raise FormatError(f"{path}: bad magic {magic!r}")
    ver = r.u32()
    if ver != VERSION:
        raise FormatError(f"{path}: unsupported version {ver}")
    cid = r.u32()
    if cid != expected_id:
        raise FormatError(f"{path}: component id {cid} != expected {expected_id}")
    count = r.u32()
    records = []
    for i in range(count):
        in_len = r.u32()
        in_bytes = r.take(in_len)
        out_len = r.u32()
        out_bytes = r.take(out_len)
        records.append((in_bytes, out_bytes))
    r.finish()
    return records


def parse_pt4(r: Reader) -> tuple[bytes, ...]:
    return tuple(r.f32()[1] for _ in range(4))


def parse_evicted(r: Reader) -> list[tuple[int, int, int, int]]:
    n = r.u32()
    return [(r.i32(), r.i32(), r.i32(), r.u32()) for _ in range(n)]


def parse_add_lru_out(data: bytes, ctx: str):
    r = Reader(data, ctx)
    next_pid = r.u32()
    num_grids = r.u32()
    num_points = r.u32()
    hash_map = r.u64()
    n_batches = r.u32()
    evicted_batches = [parse_evicted(r) for _ in range(n_batches)]
    r.finish()
    return (next_pid, num_grids, num_points, hash_map, evicted_batches)


def parse_knn_out(data: bytes, ctx: str):
    r = Reader(data, ctx)
    n_queries = r.u32()
    queries = []
    for _ in range(n_queries):
        found = r.u8()
        if found not in (0, 1):
            raise FormatError(f"{ctx}: invalid bool found={found}")
        n_near = r.u32()
        near = []
        for _ in range(n_near):
            pt = parse_pt4(r)
            pid = r.u32()
            _, dist_raw = r.f64()
            near.append((pt, pid, dist_raw))
        has_next = r.u8()
        if has_next not in (0, 1):
            raise FormatError(f"{ctx}: invalid bool has_next={has_next}")
        next_pid = r.u32()
        _, next_dist_raw = r.f64()
        has_outside = r.u8()
        if has_outside not in (0, 1):
            raise FormatError(f"{ctx}: invalid bool has_outside={has_outside}")
        _, outside_raw = r.f64()
        queries.append((found, near, has_next, next_pid, next_dist_raw, has_outside, outside_raw))
    r.finish()
    return queries


def parse_pbtw_out(data: bytes, ctx: str):
    r = Reader(data, ctx)
    n_pts = r.u32()
    pts = [parse_pt4(r) for _ in range(n_pts)]
    r.finish()
    return pts


def parse_s3c_out(data: bytes, ctx: str):
    r = Reader(data, ctx)
    n_frames = r.u32()
    frames = []
    for _ in range(n_frames):
        n_pts = r.u32()
        pts = [parse_pt4(r) for _ in range(n_pts)]
        created = r.u8()
        if created not in (0, 1):
            raise FormatError(f"{ctx}: invalid bool created={created}")
        first_pid = r.u32()
        inserted = r.u32()
        evicted = parse_evicted(r)
        hash_map = r.u64()
        frames.append((pts, created, first_pid, inserted, evicted, hash_map))
    r.finish()
    return frames


def parse_s8_out(data: bytes, ctx: str):
    r = Reader(data, ctx)
    n_frames = r.u32()
    frames = []
    for _ in range(n_frames):
        n_ins = r.u32()
        ins = [r.u32() for _ in range(n_ins)]
        first_pid = r.u32()
        next_pid = r.u32()
        evicted = parse_evicted(r)
        hash_map = r.u64()
        frames.append((ins, first_pid, next_pid, evicted, hash_map))
    r.finish()
    return frames


PARSERS = {
    "ivox_add_lru": parse_add_lru_out,
    "ivox_knn": parse_knn_out,
    "point_body_to_world": parse_pbtw_out,
    "s3c_init_map": parse_s3c_out,
    "s8_map_incremental": parse_s8_out,
}


def compare_component(base_dir: Path, cand_dir: Path, cid: int, name: str) -> tuple[int, int]:
    base_recs = read_component_file(base_dir / f"{name}.bin", cid)
    cand_recs = read_component_file(cand_dir / f"{name}.bin", cid)
    if len(base_recs) != len(cand_recs):
        raise FormatError(f"{name}: record count {len(cand_recs)} != base {len(base_recs)}")
    if len(base_recs) == 0:
        raise FormatError(f"{name}: empty component file")

    parser = PARSERS[name]
    differ = 0
    for idx, ((b_in, b_out), (c_in, c_out)) in enumerate(zip(base_recs, cand_recs)):
        if b_in != c_in:
            raise FormatError(f"{name}[{idx}]: input payload differs from baseline")
        b_parsed = parser(b_out, f"{name}[{idx}] base")
        c_parsed = parser(c_out, f"{name}[{idx}] cand")
        if b_parsed != c_parsed:
            differ += 1
    return differ, len(base_recs)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--component", choices=[name for _, name in COMPONENTS], default=None)
    ap.add_argument("base_dir", type=Path)
    ap.add_argument("cand_dir", type=Path)
    args = ap.parse_args(argv)

    targets = [c for c in COMPONENTS if args.component is None or c[1] == args.component]
    any_fail = False
    try:
        for cid, name in targets:
            differ, total = compare_component(args.base_dir, args.cand_dir, cid, name)
            status = "PASS" if differ == 0 else "FAIL"
            print(f"{status} {name}: {differ}/{total} records differ")
            if differ > 0:
                any_fail = True
    except (OSError, FormatError, struct.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 1 if any_fail else 0


if __name__ == "__main__":
    sys.exit(main())
