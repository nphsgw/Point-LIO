#!/usr/bin/env python3
"""Verify expected pass/fail matrix for iVox golden fault injections."""
from pathlib import Path
import subprocess
import sys

ALL_COMPONENTS = [
    "ivox_add_lru",
    "ivox_knn",
    "point_body_to_world",
    "s3c_init_map",
    "s8_map_incremental",
]

EXPECTED_FAILS = {
    "baseline": set(),
    "perturb": set(ALL_COMPONENTS),
    "lru_gt_capacity": {"ivox_add_lru", "s3c_init_map", "s8_map_incremental"},
    "lru_no_splice": {"ivox_add_lru", "s8_map_incremental"},
    "knn_no_bl010_clear": {"ivox_knn"},
    "knn_bad_tie_order": {"ivox_knn"},
    "pbtw_f32_math": {"point_body_to_world", "s3c_init_map"},
    "s8_le_boundary": {"s8_map_incremental"},
}


def main() -> int:
    if len(sys.argv) != 3:
        print(f"usage: {sys.argv[0]} <baseline_dir> <results_dir>", file=sys.stderr)
        return 2
    base_dir = Path(sys.argv[1])
    res_dir = Path(sys.argv[2])
    cmp_script = Path(__file__).resolve().parent / "compare_ivox_golden.py"

    ok = True
    for mode, expected_fail in EXPECTED_FAILS.items():
        cand_dir = res_dir / mode
        expected_rc = 0 if not expected_fail else 1
        proc = subprocess.run(
            [sys.executable, "-B", str(cmp_script), str(base_dir), str(cand_dir)],
            capture_output=True,
            text=True,
        )
        if proc.returncode != expected_rc:
            print(
                f"FAIL {mode}: expected rc={expected_rc}, got rc={proc.returncode}\n"
                f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}",
                file=sys.stderr,
            )
            ok = False
            continue
        seen = []
        actual_fail = set()
        details = []
        for line in proc.stdout.splitlines():
            parts = line.split()
            if len(parts) >= 3 and parts[0] in ("PASS", "FAIL"):
                comp = parts[1].rstrip(":")
                seen.append(comp)
                if parts[0] == "FAIL":
                    actual_fail.add(comp)
                    details.append(f"{comp}={parts[2]}")
        if len(seen) != len(ALL_COMPONENTS) or set(seen) != set(ALL_COMPONENTS):
            print(
                f"FAIL {mode}: expected all 5 components {ALL_COMPONENTS}, got {seen}\n{proc.stdout}",
                file=sys.stderr,
            )
            ok = False
            continue
        if actual_fail != expected_fail:
            print(
                f"FAIL {mode}: expected fails {sorted(expected_fail)}, got {sorted(actual_fail)}\n{proc.stdout}",
                file=sys.stderr,
            )
            ok = False
        else:
            summary = ", ".join(details) if details else "all 5 PASS"
            print(f"OK {mode}: {summary}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
