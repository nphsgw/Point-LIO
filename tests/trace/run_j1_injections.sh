#!/usr/bin/env bash
# Usage: bash tests/trace/run_j1_injections.sh /absolute/new/output [avia-quick-shack|ouster-nc-quad-easy]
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
    targets=(pointlio_offline)
    input=/input.plin
    input_sha=$INPUT_SHA
    if [ "$SYNTHETIC" = 1 ]; then
      input=/out/input.plin
      python3 -B "$scripts/make_trace_inputs.py" cut /input.plin "$input" 15
      input_sha=$(sha256sum "$input" | cut -d" " -f1)
      targets+=(trace_preprocess_dump)
    fi
    metadata=(--trace-commit "$COMMIT" --trace-build V0 --trace-compiler "$(g++ --version | sed -n "1p")"
              --trace-image "$TRACE_IMAGE" --trace-threads 1 --trace-cpu "$TRACE_CPU"
              --trace-input-sha256 "$input_sha"
              --trace-config-sha256 "$(sha256sum "$config" | cut -d" " -f1)")
    if [ "$SYNTHETIC" = 1 ]; then metadata+=(--trace-no-thin); fi
    export OMP_NUM_THREADS=1
    run() {
      local name=$1 changed=$2 injection=$3 target=${4:-} attempt rc
      local directory=/out/$name
      for attempt in 1 2; do
        mkdir "$directory" || return
        rc=0
        POINTLIO_J1_INJECTION="$injection" POINTLIO_J1_REC="$target" \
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
    catkin_make -j4 "${targets[@]}" --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-reference.log 2>&1 || { tail -60 /out/build-reference.log; exit 1; }
    run reference "$DIRTY" ""
    python3 -B "$scripts/check_j1_injections.py" select /out/reference/trace.bin > /out/clock-targets.txt
    read -r imu_rec imu_call lidar_rec lidar_call < /out/clock-targets.txt
    if [ "$SYNTHETIC" = 1 ]; then
      /ws/devel/lib/point_lio/trace_preprocess_dump "$input" "$config" /out/preprocess.dump
    fi
    python3 -B "$scripts/prepare_j1_injections.py" /ws/src/point_lio
    catkin_make -j4 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      >/out/build-injections.log 2>&1 || { tail -60 /out/build-injections.log; exit 1; }
    pids=()
    for injection in control imu-clock lidar-clock skip order; do
      mode=$injection
      target=
      case "$injection" in
        control) mode=;;
        imu-clock) target=$imu_rec;;
        lidar-clock) target=$lidar_rec;;
      esac
      run "$injection" 1 "$mode" "$target" &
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
read -r imu_rec imu_call lidar_rec lidar_call < "$out/clock-targets.txt"
python3 -B "$scripts/trace_format.py" check "$reference" > "$out/reference-format.log" 2>&1 &
reference_format=$!
python3 -B "$scripts/trace_format.py" check "$control" > "$out/control-format.log" 2>&1 &
control_format=$!
format_rc=0
wait "$reference_format" || format_rc=1
wait "$control_format" || format_rc=1
if [ "$format_rc" != 0 ]; then
  cat "$out/reference-format.log" "$out/control-format.log" >&2
  exit "$format_rc"
fi
if [ "$synthetic" = 1 ]; then
  python3 -B "$scripts/check_trace_sources.py" "$reference" "$out/input.plin" "$out/reference/run.log" \
    "$out/preprocess.dump" "$out/reference/cloud_frames.txt" "$config" > "$out/sources.log"
  python3 -B "$scripts/check_s8_s9.py" "$reference" "$out/reference/odom.bin" > "$out/odometry.log"
  python3 -B "$scripts/check_s8_s9.py" "$out/lidar-clock/trace.bin" "$out/lidar-clock/odom.bin" \
    > "$out/lidar-clock-odometry.log"
  python3 -B "$scripts/compare_trace.py" j2 "$reference" --config "$config" > "$out/links.log"
fi
python3 -B "$scripts/compare_trace.py" j1 "$reference" "$control" | tee "$out/control.log"
for injection in imu-clock lidar-clock skip order; do
  rc=0
  log=$out/$injection-j1.log
  python3 -B "$scripts/compare_trace.py" j1 "$reference" "$out/$injection/trace.bin" \
    >"$log" 2>&1 || rc=$?
  case $injection in
    imu-clock) expected="$imu_call S1a EV.* (sec|nsec) differs$";;
    lidar-clock) expected="$lidar_call S1b EV.* lidar_(beg|end)_time differs$";;
    skip) expected='[0-9]+ S1a EV.* (rec differs|candidate has )';;
    order) expected='[0-9]+ S4i IN.*candidate has call=[0-9]+ S5 IN';;
  esac
  test "$rc" = 1 && grep -E "^J1: call=$expected" "$log" || {
    cat "$log"
    echo "unexpected J1 result for $injection (exit=$rc)" >&2
    exit 1
  }
done
python3 -B "$scripts/check_j1_injections.py" check "$reference" "$out/imu-clock/trace.bin" imu-clock "$imu_rec" \
  | tee "$out/imu-clock-effects.log"
python3 -B "$scripts/check_j1_injections.py" check "$reference" "$out/lidar-clock/trace.bin" lidar-clock "$lidar_rec" \
  | tee "$out/lidar-clock-effects.log"
python3 -B "$scripts/check_j1_injections.py" check-skip "$out/reference/run.log" "$out/skip/run.log" \
  | tee "$out/skip-counts.log"
