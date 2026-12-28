#!/usr/bin/env bash
# Replay a B PLTRACE v6 full trace through Rust preprocess (S2a-S3b), then compare
# S3a/S3b using the unchanged Python comparator (tests/preprocess/compare_preprocess_golden.py).
# Usage: [POINTLIO_PREPROCESS_REPLAY_STUB=s2a|s2b|s3a|s3b] rust/run_preprocess_trace_replay.sh <bag_id> <b_trace_dir> <new_output_dir>
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
[[ $# = 3 ]] || { echo "usage: $0 <avia-quick-shack|ouster-nc-quad-easy> <b_trace_dir> <new_output_dir>" >&2; exit 2; }
id=$1
trace_dir=$(realpath -m -- "$2")
output=$(realpath -m -- "$3")
case "$output" in "$repo"|"$repo/"*) echo 'output must be outside the repository' >&2; exit 2 ;; esac
[[ ! -e "$output" ]] || { echo 'output directory already exists' >&2; exit 2; }
trace_bin="$trace_dir/trace.bin"
[[ -f "$trace_bin" ]] || { echo "missing trace.bin: $trace_bin" >&2; exit 2; }

config="$repo/eval/config/canonical/$id.yaml"
case "$id" in
    avia-quick-shack) sha=cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29 ;;
    ouster-nc-quad-easy) sha=571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59 ;;
    *) echo "unknown bag id: $id" >&2; exit 2 ;;
esac
plin="$HOME/data/slamrun-input/$id.plin"
echo "$sha  $plin" | sha256sum -c - >&2

params=$(python3 -B - "$config" "$trace_bin" "$sha" <<'PYTHON'
import hashlib, pathlib, sys
sys.path.insert(0, str(pathlib.Path(sys.argv[1]).resolve().parents[3] / "tests/trace"))
import trace_format as tf

cfg_path = pathlib.Path(sys.argv[1])
trace_path = pathlib.Path(sys.argv[2])
expected_input_sha = sys.argv[3]
cfg_sha = hashlib.sha256(cfg_path.read_bytes()).hexdigest()
with trace_path.open("rb") as f:
    header = tf.read_header(f)
if header["mode"] != 0:
    raise SystemExit("trace is not full mode")
if header["writer"] != 0:
    raise SystemExit("trace writer is not B (0)")
if header["config_sha256"] != cfg_sha:
    raise SystemExit(f"config sha mismatch: {header['config_sha256']} != {cfg_sha}")
if header["input_sha256"] != expected_input_sha:
    raise SystemExit(f"input sha mismatch: {header['input_sha256']} != {expected_input_sha}")

vals = {}
section = ""
for raw in cfg_path.read_text().splitlines():
    if not raw.strip() or raw.lstrip().startswith("#"):
        continue
    indent = len(raw) - len(raw.lstrip())
    key, _, val = raw.strip().partition(":")
    if indent == 0:
        if val.strip():
            vals[key] = val.strip()
            section = ""
        else:
            section = key
    elif section:
        vals[f"{section}.{key}"] = val.strip()

print(" ".join([
    vals["preprocess.lidar_type"],
    vals["preprocess.scan_line"],
    vals["preprocess.timestamp_unit"],
    vals["preprocess.blind"],
    "1000.0",
    vals["point_filter_num"],
    vals["filter_size_surf"],
]))
PYTHON
)
read -r lidar_type scan_line time_unit blind det_range pfilt leaf_size <<< "$params"

image=$(docker image inspect point-lio-rust --format '{{.Id}}')
mkdir -p -- "$output"
printf '%s\n' "$image" > "$output/image-id.txt"
printf '%s\n' "$id" > "$output/bag-id.txt"
printf '%s\n' "$trace_bin" > "$output/trace-bin.txt"
git -C "$repo" rev-parse HEAD > "$output/source-commit.txt"

stub_args=()
if [[ -n "${POINTLIO_PREPROCESS_REPLAY_STUB:-}" ]]; then
    stub_args=(--stub "$POINTLIO_PREPROCESS_REPLAY_STUB")
fi

docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e CARGO_TARGET_DIR=/tmp/pointlio-target -e OMP_NUM_THREADS=1 \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$plin":/input.plin:ro \
    -v "$trace_bin":/trace.bin:ro \
    -v "$output":/results \
    -w /ws/src/point_lio/rust "$image" bash -c '
    set -euo pipefail
    rustc -vV > /results/rustc.txt
    cargo build --release --locked --offline --bin preprocess_trace_replay > /results/build.log 2>&1 || { cat /results/build.log; exit 1; }
    "$CARGO_TARGET_DIR/release/preprocess_trace_replay" "$@"
    ' _ \
    --plin /input.plin --trace /trace.bin --out /results \
    --lidar-type "$lidar_type" --scan-line "$scan_line" --time-unit "$time_unit" \
    --blind "$blind" --det-range "$det_range" --point-filter-num "$pfilt" --leaf-size "$leaf_size" \
    "${stub_args[@]}" | tee "$output/replay.log"

python3 -B - "$repo" "$output" <<'PYTHON' | tee "$output/comparison.log"
import sys
from pathlib import Path
sys.path.insert(0, str(Path(sys.argv[1]) / "tests/preprocess"))
from compare_preprocess_golden import compare_component
out = Path(sys.argv[2])
base = out / "base"
cand = out / "cand"
try:
    failed = 0
    for name in ("s3a_imu_init", "s3b_init_attitude"):
        failed += compare_component(name, base, cand)
    result = int(failed > 0)
except (OSError, ValueError) as error:
    print(f"ERROR: {error}", file=sys.stderr)
    result = 2
sys.exit(result)
PYTHON
