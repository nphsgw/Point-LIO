#!/usr/bin/env bash
# Trace-enabled counterpart of eval/run_offline.sh. INPUT_FILE selects synthetic PLIN.
# POINTLIO_TRACE_TEST_FILE is a test-only container path; /dev/full tests retry.
set -euo pipefail
mode=${1:?full or divergence}; id=${2:?bag id}; out=${3:?out dir}; image=${4:-point-lio-noetic:latest}
repo=$(cd "$(dirname "$0")/../.." && pwd)
input_dir=${INPUT_DIR:-$HOME/data/slamrun-input}
case $mode in full|divergence) ;; *) echo "invalid trace mode: $mode" >&2; exit 2;; esac
[ -z "${EXTRA_CXX_FLAGS:-}" ] || { echo 'trace requires V0: EXTRA_CXX_FLAGS must be empty' >&2; exit 2; }
[[ ${OMP_NUM_THREADS:-} =~ ^[1-9][0-9]*$ ]] || { echo 'OMP_NUM_THREADS must be a positive decimal integer without leading zeros' >&2; exit 4; }
# Refuse existing results before inspecting inputs or invoking Docker.
if [ -d "$out" ]; then
  first_entry=$(find "$out"/. -mindepth 1 -maxdepth 1 -print -quit)
  [ -z "$first_entry" ] || { echo "output directory is not empty: $out" >&2; exit 2; }
elif [ -e "$out" ]; then
  echo "output is not a directory: $out" >&2; exit 2
fi
trace_file=${POINTLIO_TRACE_TEST_FILE-/out/trace.bin}
case $id in
  avia-quick-shack) sha=cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29 ;;
  ouster-nc-quad-easy) sha=571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59 ;;
  *) echo "unknown bag id: $id" >&2; exit 2 ;;
esac
no_thin=0
if [ -n "${INPUT_FILE:-}" ]; then
  input=$(cd "$(dirname "$INPUT_FILE")" && pwd)/$(basename "$INPUT_FILE"); sha=unchecked; no_thin=1
else
  input=$input_dir/$id.plin
  echo "$sha  $input" | sha256sum -c - >&2 || { echo 'SHA256 mismatch; abort' >&2; exit 1; }
fi
input_sha=$(sha256sum "$input" | cut -d' ' -f1)
config_sha=$(sha256sum "$repo/eval/config/canonical/$id.yaml" | cut -d' ' -f1)
commit=$(git -C "$repo" rev-parse HEAD)
status=$(git -C "$repo" status --porcelain)
dirty=0; [ -z "$status" ] || dirty=1
image_id=$(docker image inspect -f '{{.Id}}' "$image")
cpu=$(LC_ALL=C lscpu | sed -n 's/^Model name: *//p' | sed -n '1p')
mkdir -p "$out"; out=$(cd "$out" && pwd)
{
  echo "bag_id=$id"; echo "input=$input"; echo "input_sha256=$input_sha"
  echo "image=$image"; echo "image_id=$image_id"; echo "git_head=$commit"
  echo "git_dirty=$dirty"; echo 'extra_cxx_flags='; echo "omp_num_threads=$OMP_NUM_THREADS"
  echo "cpu=$cpu"; echo "trace_mode=$mode"; echo "trace_file=$trace_file"
  if [ "${POINTLIO_TRACE_TEST_FILE+x}" ]; then echo "trace_test_file=$POINTLIO_TRACE_TEST_FILE"; fi
} > "$out/meta.txt"
git -C "$repo" diff HEAD > "$out/git_diff.patch"
git -C "$repo" status --porcelain > "$out/git_status.txt"
docker run --rm -e ID="$id" -e OMP_NUM_THREADS="$OMP_NUM_THREADS" \
  -e TRACE_MODE="$mode" -e TRACE_OUTPUT_FILE="$trace_file" -e TRACE_COMMIT="$commit" \
  -e TRACE_DIRTY="$dirty" -e TRACE_IMAGE="$image_id" -e TRACE_CPU="$cpu" \
  -e TRACE_CONFIG_SHA="$config_sha" -e TRACE_INPUT_SHA="$input_sha" -e TRACE_NO_THIN="$no_thin" \
  -v "$repo":/ws/src/point_lio:ro -v "$input":/input.plin:ro -v "$out":/out \
  "$image" bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    cd /ws
    compiler=$(g++ --version | head -1)
    echo "compiler=$compiler" >> /out/meta.txt
    . /ws/devel/setup.sh
    catkin_make --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /out/build.log 2>&1
    args=(--trace "$TRACE_MODE" "$TRACE_OUTPUT_FILE" --trace-commit "$TRACE_COMMIT" --trace-dirty "$TRACE_DIRTY"
          --trace-build V0 --trace-compiler "$compiler" --trace-image "$TRACE_IMAGE" --trace-threads "$OMP_NUM_THREADS"
          --trace-cpu "$TRACE_CPU" --trace-config-sha256 "$TRACE_CONFIG_SHA" --trace-input-sha256 "$TRACE_INPUT_SHA")
    [ "$TRACE_NO_THIN" = 0 ] || args+=(--trace-no-thin)
    for attempt in 1 2; do
      set +e
      /ws/devel/lib/point_lio/pointlio_offline /input.plin /ws/src/point_lio/eval/config/canonical/$ID.yaml /out \
        --dump-params /out/params.txt "${args[@]}" > /out/run.log 2>&1
      rc=$?
      set -e
      if [ "$rc" = 3 ] && [ "$attempt" = 1 ]; then
        echo "trace_retry=1 reason=trace_write_failure exit_code=3" >> /out/meta.txt
        cp /out/run.log /out/run-attempt1.log
      else
        exit "$rc"
      fi
    done
  '
tail -1 "$out/run.log"
