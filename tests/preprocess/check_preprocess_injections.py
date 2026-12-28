#!/usr/bin/env python3
"""Assert that each preprocess injection rejects exactly its target components."""
from pathlib import Path
import sys

from compare_preprocess_golden import COMPONENTS, compare_component, verify_manifest

EXPECTED = {
    "baseline": set(),
    "perturb": set(COMPONENTS),
    "s2a_avia_start0": {"s2a_avia"},
    "s2a_ouster_scale": {"s2a_ouster"},
    "s2b_unstable_sort": {"s2b_downsample"},
    "s2b_f32_perturb": {"s2b_downsample"},
    "s3a_f32_accum": {"s3a_imu_init"},
    "s3b_bl009_mirror": {"s3b_init_attitude"},
}


def main():
    baseline, results = map(Path, sys.argv[1:])
    verify_manifest(baseline)
    for name in COMPONENTS:
        filename = name + ".bin"
        if (baseline / filename).read_bytes() != (results / "baseline" / filename).read_bytes():
            raise RuntimeError(f"unmodified B is not byte-identical: {name}")
    for mode, targets in EXPECTED.items():
        print(f"\nInjection: {mode}", flush=True)
        rejected = {name for name in COMPONENTS if compare_component(name, baseline, results / mode)}
        if rejected != targets:
            raise RuntimeError(f"{mode}: rejected {sorted(rejected)}, expected {sorted(targets)}")
    print("\nPASS: unmodified B passes; all 7 fault injections reject exactly their target components")


if __name__ == "__main__":
    main()
