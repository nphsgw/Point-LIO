#!/usr/bin/env bash
# Replay a B PLTRACE v6 full trace through Rust iVox (S3c, S7 neighbor/distance, S8).
# Usage: [POINTLIO_IVOX_REPLAY_STUB=s3c|s7|s8] rust/run_ivox_trace_replay.sh <bag_id> <b_trace_dir> <new_output_dir>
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

stub=${POINTLIO_IVOX_REPLAY_STUB:-}
if [[ -n "$stub" ]]; then
    case "$stub" in
        s3c|s7|s8) ;;
        *) echo "POINTLIO_IVOX_REPLAY_STUB must be s3c, s7 or s8" >&2; exit 2 ;;
    esac
fi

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
lists = {}
section = ""
list_key = None
for raw in cfg_path.read_text().splitlines():
    if not raw.strip() or raw.lstrip().startswith("#"):
        continue
    indent = len(raw) - len(raw.lstrip())
    stripped = raw.strip()
    if stripped.startswith("- "):
        if list_key is None:
            raise SystemExit(f"unexpected list item: {raw}")
        lists[list_key].append(stripped[2:].strip())
        continue
    key, _, val = stripped.partition(":")
    if indent == 0:
        list_key = None
        if val.strip():
            vals[key] = val.strip()
            section = ""
        else:
            section = key
    elif section:
        full_key = f"{section}.{key}"
        if val.strip():
            vals[full_key] = val.strip()
            list_key = None
        else:
            lists[full_key] = []
            list_key = full_key

ext_r = ",".join(lists["mapping.extrinsic_R"])
ext_t = ",".join(lists["mapping.extrinsic_T"])
print(" ".join([
    vals["mapping.ivox_grid_resolution"],
    vals["ivox_nearby_type"],
    vals["init_map_size"],
    vals["filter_size_map"],
    ext_r,
    ext_t,
]))
PYTHON
)
read -r resolution nearby_type init_map_size filter_size_map ext_r ext_t <<< "$params"

image=$(docker image inspect point-lio-rust --format '{{.Id}}')
mkdir -p -- "$output"
python3 --version > "$output/python-version.txt"
printf '%s\n' "$image" > "$output/image-id.txt"
printf '%s\n' "$id" > "$output/bag-id.txt"
printf '%s\n' "$trace_bin" > "$output/trace-bin.txt"
printf '%s\n' "${stub:-none}" > "$output/stub.txt"
printf '1\n' > "$output/omp-num-threads.txt"
git -C "$repo" rev-parse HEAD > "$output/source-commit.txt"
git -C "$repo" diff --binary > "$output/source-diff.patch"
(
    cd "$repo"
    git ls-files -co --exclude-standard -z -- rust |
        while IFS= read -r -d '' source; do
            case "$source" in
                *.rs|*.toml|*.lock|*.sh) printf '%s\0' "$source" ;;
            esac
        done |
        LC_ALL=C sort -zu | xargs -0 -r sha256sum --
) > "$output/source-SHA256SUMS"

stub_args=()
if [[ -n "$stub" ]]; then
    stub_args=(--stub "$stub")
fi

if docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e CARGO_TARGET_DIR=/tmp/pointlio-target -e OMP_NUM_THREADS=1 \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$trace_bin":/trace.bin:ro \
    -v "$output":/results \
    -w /ws/src/point_lio/rust "$image" bash -c '
    set -euo pipefail
    rustc -vV > /results/rustc.txt
    cargo build --release --locked --offline --bin ivox_trace_replay > /results/build.log 2>&1 || { cat /results/build.log; exit 2; }
    "$CARGO_TARGET_DIR/release/ivox_trace_replay" "$@"
    ' _ \
    --trace /trace.bin \
    --resolution "$resolution" \
    --nearby-type "$nearby_type" \
    --capacity 1000000 \
    --init-map-size "$init_map_size" \
    --filter-size-map "$filter_size_map" \
    --extrinsic-r "$ext_r" \
    --extrinsic-t "$ext_t" \
    "${stub_args[@]}" > "$output/replay.log" 2>&1; then
    status=0
else
    status=$?
fi
printf '%s\n' "$status" > "$output/replay-exit.txt"
cat "$output/replay.log"
exit "$status"
