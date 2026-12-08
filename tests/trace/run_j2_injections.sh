#!/usr/bin/env bash
# Usage: bash tests/trace/run_j2_injections.sh /absolute/new/output [avia-quick-shack|ouster-nc-quad-easy]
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
    bin=/ws/devel/lib/point_lio/pointlio_offline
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
    run() {
      local name=$1 changed=$2 injection=$3 attempt rc
      local directory=/out/$name
      for attempt in 1 2; do
        mkdir "$directory" || return
        rc=0
        POINTLIO_J2_INJECTION="$injection" \
          "$bin" "$input" "$config" "$directory" \
          --trace full "$directory/trace.bin" --trace-dirty "$changed" "${metadata[@]}" \
          >"$directory/run.log" 2>&1 || rc=$?
        if [ "$rc" = 3 ]; then
          local invalid="$name attempt=$attempt reason=trace_write_failure exit_code=3"
          printf "%s\n" "$invalid" >&2
          # Free the partial trace before persisting the report or retrying on a full disk.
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
    catkin_make -j4 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-reference.log 2>&1 || { tail -60 /out/build-reference.log; exit 1; }
    run reference "$DIRTY" ""
    python3 -B "$scripts/prepare_j2_injections.py" /ws/src/point_lio
    catkin_make -j4 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-injections.log 2>&1 || { tail -60 /out/build-injections.log; exit 1; }
    pids=()
    for injection in control s2b-points s6-imu s4g-cov s7-state s9-state; do
      mode=$injection
      if [ "$injection" = control ]; then mode=; fi
      run "$injection" 1 "$mode" &
      pids+=("$!")
    done
    rc=0
    for pid in "${pids[@]}"; do wait "$pid" || rc=1; done
    exit "$rc"
  '

scripts=$repo/tests/trace
config=$repo/eval/config/canonical/$id.yaml
reference=$out/reference/trace.bin
control=$out/control/trace.bin

python3 -B "$scripts/compare_trace.py" j2 "$reference" --config "$config" | tee "$out/reference-j2.log"
python3 -B "$scripts/compare_trace.py" j2 "$control" --config "$config" | tee "$out/control-j2.log"
python3 -B "$scripts/compare_trace.py" j1 "$reference" "$control" | tee "$out/control-j1.log"
for artifact in traj.tum odom.bin cloud.bin cloud_frames.txt; do
  cmp -s "$out/reference/$artifact" "$out/control/$artifact" || {
    echo "control output differs from reference: $artifact" >&2
    exit 1
  }
done
python3 -B "$scripts/check_j2_injections.py" select "$reference" | tee "$out/targets.json"

for injection in s2b-points s6-imu s4g-cov s7-state s9-state; do
  python3 -B "$scripts/check_j2_injections.py" verify \
    "$reference" "$out/$injection/trace.bin" "$config" "$injection" "$out/targets.json" \
    | tee "$out/$injection-j2.log"
done

python3 -B "$scripts/check_j2_injections.py" verify-s9-odom \
  "$out/reference/odom.bin" "$out/s9-state/odom.bin" "$out/s9-state/trace.bin" "$out/targets.json" \
  | tee "$out/s9-odom.log"
