#!/usr/bin/env bash
# Usage: bash tests/trace/run_j345_injections.sh /absolute/new/output [avia-quick-shack|ouster-nc-quad-easy]
set -euo pipefail

repo=$(cd "$(dirname "$0")/../.." && pwd)
out=$(realpath -m -- "${1:?new output directory outside the repository}")
case "$out/" in "$repo/"*) echo 'output must be outside the repository' >&2; exit 2;; esac
id=${2:-avia-quick-shack}
synthetic=0
if [ "$#" = 1 ]; then synthetic=1; fi
case "$id" in
  avia-quick-shack) sha=cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29;;
  ouster-nc-quad-easy) sha=571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59;;
  *) echo "unknown dataset: $id" >&2; exit 2;;
esac
input=${INPUT_DIR:-$HOME/data/slamrun-input}/$id.plin
image=point-lio-noetic:pinned
image_id=sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead
test "$(docker image inspect --format '{{.Id}}' "$image")" = "$image_id"
printf '%s  %s\n' "$sha" "$input" | sha256sum -c -
commit=$(git -C "$repo" rev-parse HEAD)
dirty=0
[ -z "$(git -C "$repo" status --porcelain)" ] || dirty=1
cpu=$(LC_ALL=C lscpu | sed -n 's/^Model name: *//p' | sed -n '1p')
mkdir -- "$out"

docker run --rm --network none -e COMMIT="$commit" -e DIRTY="$dirty" -e TRACE_IMAGE="$image_id" -e TRACE_CPU="$cpu" \
  -e ID="$id" -e INPUT_SHA="$sha" -e SYNTHETIC="$synthetic" \
  -v "$repo":/repo:ro -v "$input":/input.plin:ro -v "$out":/out "$image" bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    cd /ws
    mkdir -p src/point_lio
    cp -r /repo/{CMakeLists.txt,package.xml,src,include,tests} src/point_lio/
    config=/repo/eval/config/canonical/$ID.yaml
    scripts=/repo/tests/trace
    offline=/ws/devel/lib/point_lio/pointlio_offline
    replay=/ws/devel/lib/point_lio/pointlio_trace_replay
    input=/input.plin
    input_sha=$INPUT_SHA
    if [ "$SYNTHETIC" = 1 ]; then
      input=/out/input.plin
      python3 -B "$scripts/make_trace_inputs.py" cut /input.plin "$input" 15
      input_sha=$(sha256sum "$input" | cut -d" " -f1)
    fi
    metadata=(--trace-commit "$COMMIT" --trace-build V0 --trace-compiler "$(g++ --version | sed -n "1p")"
              --trace-image "$TRACE_IMAGE" --trace-threads 1 --trace-cpu "$TRACE_CPU"
              --trace-input-sha256 "$input_sha"
              --trace-config-sha256 "$(sha256sum "$config" | cut -d" " -f1)")
    if [ "$SYNTHETIC" = 1 ]; then metadata+=(--trace-no-thin); fi
    export OMP_NUM_THREADS=1

    run_offline() {
      local name=$1 mode=$2 changed=$3 injection=$4 cap=${5:-} attempt rc
      local directory=/out/$name
      for attempt in 1 2; do
        mkdir "$directory" || return
        rc=0
        POINTLIO_J345_INJECTION="$injection" POINTLIO_IVOX_CAPACITY="$cap" \
          "$offline" "$input" "$config" "$directory" \
          --trace "$mode" "$directory/trace.bin" --trace-dirty "$changed" "${metadata[@]}" \
          >"$directory/run.log" 2>&1 || rc=$?
        if [ "$rc" = 3 ]; then
          local invalid="$name attempt=$attempt reason=trace_write_failure exit_code=3"
          printf "%s\n" "$invalid" >&2
          rm -f -- "$directory/trace.bin" || printf "could not remove partial trace: %s\n" "$directory" >&2
          printf "%s\n" "$invalid" >>"/out/$name-invalid-attempts.log" ||
            printf "could not persist invalid attempt report for %s\n" "$name" >&2
          if [ "$attempt" = 1 ]; then
            mv "$directory" "$directory-attempt1" || return
            continue
          fi
        fi
        if [ "$rc" != 0 ]; then cat "$directory/run.log" >&2; fi
        return "$rc"
      done
    }

    run_replay() {
      local name=$1 ref_trace=$2 injection=$3 cap=${4:-}
      local directory=/out/$name
      mkdir "$directory"
      POINTLIO_J345_INJECTION="$injection" POINTLIO_IVOX_CAPACITY="$cap" \
        "$replay" "$input" "$config" "$ref_trace" --through-s9 --write "$directory/trace.bin" \
        >"$directory/replay.log" 2>&1 || { cat "$directory/replay.log" >&2; return 1; }
    }

    catkin_make -j4 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-reference.log 2>&1 || { tail -60 /out/build-reference.log; exit 1; }
    run_offline reference full "$DIRTY" ""
    run_offline reference-div divergence "$DIRTY" ""

    python3 -B "$scripts/prepare_j345_injections.py" /ws/src/point_lio
    catkin_make -j4 pointlio_offline pointlio_trace_replay --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-injections.log 2>&1 || { tail -60 /out/build-injections.log; exit 1; }

    # Uninjected controls (replay + divergence).
    run_replay control-replay /out/reference/trace.bin "" &
    p_ctrl_rep=$!
    run_offline control-div divergence 1 "" &
    p_ctrl_div=$!
    rc=0
    wait "$p_ctrl_rep" || rc=1
    wait "$p_ctrl_div" || rc=1
    if [ "$rc" != 0 ]; then exit "$rc"; fi

    # Synthetic eviction baseline + ivox-capacity injection (cap 16 -> 15).
    if [ "$SYNTHETIC" = 1 ]; then
      run_offline evict-ref full 1 "" 16
      run_replay evict-control /out/evict-ref/trace.bin "" 16
      run_replay ivox-capacity /out/evict-ref/trace.bin ivox-capacity 16
    fi

    # J3 and J4 replay injections (run in small parallel batches to limit memory/disk pressure).
    batch1=(saturation-flip valid-flip floor-to-trunc f32-accum boxplus-left quat-order)
    batch2=(jacobian-omit dt-shift fixed-perturb nan-state nan-cov)
    for batch in 1 2; do
      pids=()
      if [ "$batch" = 1 ]; then items=("${batch1[@]}"); else items=("${batch2[@]}"); fi
      for inj in "${items[@]}"; do
        run_replay "replay-$inj" /out/reference/trace.bin "$inj" &
        pids+=("$!")
      done
      rc=0
      for pid in "${pids[@]}"; do wait "$pid" || rc=1; done
      if [ "$rc" != 0 ]; then exit "$rc"; fi
    done

    # J5 self-running injections (both full and divergence traces).
    pids=()
    for inj in nan-state nan-cov; do
      run_offline "j5-full-$inj" full 1 "$inj" &
      pids+=("$!")
      run_offline "j5-div-$inj" divergence 1 "$inj" &
      pids+=("$!")
    done
    rc=0
    for pid in "${pids[@]}"; do wait "$pid" || rc=1; done
    exit "$rc"
  '

scripts=$repo/tests/trace
reference=$out/reference/trace.bin

# 1. Controls must pass format check, J3, J4, J5 with 0 mismatches / no divergence and nonzero counts.
python3 -B "$scripts/trace_format.py" check "$out/control-replay/trace.bin" > "$out/control-replay-format.log"
python3 -B "$scripts/compare_trace.py" j3 "$reference" "$out/control-replay/trace.bin" | tee "$out/control-j3.log"
python3 -B "$scripts/compare_trace.py" j4 "$reference" "$out/control-replay/trace.bin" | tee "$out/control-j4.log"
python3 -B "$scripts/compare_trace.py" j5 "$reference" | tee "$out/reference-j5.log"
python3 -B "$scripts/compare_trace.py" j5 "$out/reference-div/trace.bin" | tee "$out/reference-div-j5.log"
python3 -B "$scripts/compare_trace.py" j5 "$out/control-div/trace.bin" | tee "$out/control-div-j5.log"
python3 -B - "$out" <<'PYCTRL'
import json, sys
from pathlib import Path
out = Path(sys.argv[1])
for name in ('control-j3.log', 'control-j4.log'):
    r = json.loads((out / name).read_text())
    assert r['mismatches'] == 0 and r['compared'] > 0, (name, r)
for name in ('reference-j5.log', 'reference-div-j5.log', 'control-div-j5.log'):
    r = json.loads((out / name).read_text())
    assert r['diverged'] is False and r['records_checked'] > 0, (name, r)
PYCTRL

check_fail() {
  local verdict=$1 ref=$2 cand=$3 name=$4 pattern=$5
  local log=$out/$name-$verdict.log rc=0
  python3 -B "$scripts/compare_trace.py" "$verdict" "$ref" "$cand" >"$log" 2>&1 || rc=$?
  test "$rc" = 1 && grep -E "$pattern" "$log" || {
    cat "$log"
    echo "unexpected $verdict result for $name (exit=$rc, expected /$pattern/)" >&2
    exit 1
  }
}

# 2. J3 injections
check_fail j3 "$reference" "$out/replay-saturation-flip/trace.bin" saturation-flip '^J3: call=[0-9]+ S6 OUT.*: satu_check differs$'
check_fail j3 "$reference" "$out/replay-valid-flip/trace.bin" valid-flip '^J3: call=[0-9]+ S7 OUT.*: valid differs$'
check_fail j3 "$reference" "$out/replay-floor-to-trunc/trace.bin" floor-to-trunc '^J3: call=[0-9]+ S8 OUT.*: (inserted_indices|first_pid|evicted_cells|map_hash) differs$'

if [ "$synthetic" = 1 ]; then
  python3 -B "$scripts/trace_format.py" check "$out/evict-ref/trace.bin" > "$out/evict-ref-format.log"
  python3 -B "$scripts/trace_format.py" check "$out/evict-control/trace.bin" > "$out/evict-control-format.log"
  python3 -B "$scripts/compare_trace.py" j3 "$out/evict-ref/trace.bin" "$out/evict-control/trace.bin" | tee "$out/evict-control-j3.log"
  check_fail j3 "$out/evict-ref/trace.bin" "$out/ivox-capacity/trace.bin" ivox-capacity '^J3: call=[0-9]+ S(3c|8) OUT.*: evicted_cells differs$'
fi

# 3. J4 injections
check_fail j4 "$reference" "$out/replay-f32-accum/trace.bin" f32-accum '^J4: call=[0-9]+ S3a OUT.*: mean_(acc|gyr) differs$'
check_fail j4 "$reference" "$out/replay-boxplus-left/trace.bin" boxplus-left '^J4: call=[0-9]+ S(4i|4g|7) OUT.*: (world_points|state) differs$'
check_fail j4 "$reference" "$out/replay-quat-order/trace.bin" quat-order '^J4: call=[0-9]+ S9 EV.*: quat differs$'
check_fail j4 "$reference" "$out/replay-jacobian-omit/trace.bin" jacobian-omit '^J4: call=[0-9]+ S5 OUT.*: cov differs$'
check_fail j4 "$reference" "$out/replay-dt-shift/trace.bin" dt-shift '^J4: call=[0-9]+ S4i OUT.*: state differs$'
check_fail j4 "$reference" "$out/replay-fixed-perturb/trace.bin" fixed-perturb '^J4: call=[0-9]+ S4g OUT.*: state differs$'
check_fail j4 "$reference" "$out/replay-nan-state/trace.bin" nan-state '^J4: call=[0-9]+ S4g OUT.*: state: non-finite'
check_fail j4 "$reference" "$out/replay-nan-cov/trace.bin" nan-cov '^J4: call=[0-9]+ S5 OUT.*: cov: non-finite'

# 4. J5 injections (both full and divergence traces must return exit=1 with diverged=true)
for inj in nan-state nan-cov; do
  for kind in full div; do
    log=$out/j5-$kind-$inj.log
    rc=0
    python3 -B "$scripts/compare_trace.py" j5 "$out/j5-$kind-$inj/trace.bin" >"$log" 2>&1 || rc=$?
    test "$rc" = 1 || { cat "$log"; echo "expected J5 exit=1 for $kind/$inj, got $rc" >&2; exit 1; }
    python3 -B - "$log" "$inj" <<'PYJ5'
import json, sys
report = json.loads(open(sys.argv[1]).read())
inj = sys.argv[2]
assert report['diverged'] is True, report
assert report['trace_error'] is None, report
if inj == 'nan-state':
    assert report['state_nonfinite_records'] > 0, report
    assert report['first_nonfinite']['stage'] == 'S4g', report
else:
    assert report['covariance_nonfinite_records'] > 0, report
    assert report['first_nonfinite']['stage'] == 'S5', report
print(f"J5 {sys.argv[1]}: first={report['first_nonfinite']} nonfinite={report['nonfinite_records']}")
PYJ5
  done
  python3 -B - "$out/j5-full-$inj.log" "$out/j5-div-$inj.log" <<'PYMATCH'
import json, sys
full = json.loads(open(sys.argv[1]).read())
div = json.loads(open(sys.argv[2]).read())
assert full['first_nonfinite'] == div['first_nonfinite'], (full['first_nonfinite'], div['first_nonfinite'])
assert full['nonfinite_records'] == div['nonfinite_records'], (full['nonfinite_records'], div['nonfinite_records'])
PYMATCH
done
