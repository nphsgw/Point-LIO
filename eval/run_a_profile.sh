#!/usr/bin/env bash
# Build A-v1 from an isolated export and profile both development inputs.
set -euo pipefail
[[ $# = 2 || ($# = 3 && $3 = --pilot) ]] || {
    echo "usage: $0 <CPU number> <new output directory> [--pilot]" >&2; exit 2;
}
cpu=$1
[[ $cpu =~ ^[0-9]+$ ]] || { echo 'expected a CPU number' >&2; exit 2; }
repo=$(cd "$(dirname "$0")/.." && pwd)
output=$(realpath -m -- "$2")
case "$output" in "$repo"|"$repo/"*) echo 'output must be outside the repository' >&2; exit 2 ;; esac
[[ ! -e $output ]] || { echo 'output already exists' >&2; exit 2; }
frequency_dir="/sys/devices/system/cpu/cpu$cpu/cpufreq"
minimum=$(cat "$frequency_dir/scaling_min_freq")
maximum=$(cat "$frequency_dir/scaling_max_freq")
mode=fixed
runs=10
if [[ ${3:-} = --pilot ]]; then
    mode=pilot
    runs=2
elif [[ $minimum != "$maximum" ]]; then
    echo 'formal profiling requires identical minimum and maximum CPU frequencies' >&2
    exit 2
fi
input="$HOME/data/slamrun-input"
sha256sum -c <<EOF
cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29  $input/avia-quick-shack.plin
571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59  $input/ouster-nc-quad-easy.plin
EOF
image=$(docker image inspect --format '{{.Id}}' point-lio-noetic:pinned)
commit=$(git -C "$repo" rev-parse 'A-v1^{commit}')
mkdir -- "$output"
snapshot=$(mktemp -d /tmp/pointlio-profile-a.XXXXXXXX)
trap 'rm -r -- "$snapshot"' EXIT
git -C "$repo" archive "$commit" | tar -x -C "$snapshot"
{
    printf 'mode=%s\ngit_head=%s\nimage_id=%s\n' "$mode" "$commit" "$image"
    printf 'cpu=%s\nmin_khz=%s\nmax_khz=%s\nomp_num_threads=1\nruns=%s\n' "$cpu" "$minimum" "$maximum" "$runs"
    printf 'governor=%s\n' "$(cat "$frequency_dir/scaling_governor")"
    LC_ALL=C lscpu | sed -n 's/^Model name: */cpu_model=/p'
    sha256sum "$repo/eval/profile_offline.py" "$snapshot"/eval/config/canonical/*.yaml
} > "$output/meta.txt"

docker run --rm --network none -e OMP_NUM_THREADS=1 \
    -v "$snapshot":/ws/src/point_lio:rw -v "$repo/eval/profile_offline.py":/profile.py:ro \
    -v "$input":/input:ro -v "$output":/out "$image" bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    cd /ws
    repo=/ws/src/point_lio
    bin=/ws/devel/lib/point_lio/pointlio_offline
    g++ --version | head -1 > /out/compiler.txt
    catkin_make pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" -DCMAKE_VERBOSE_MAKEFILE=ON > /out/build-a.log 2>&1
    for id in avia-quick-shack ouster-nc-quad-easy; do
        mkdir -p "/out/$id/baseline"
        taskset -c "$2" "$bin" "/input/$id.plin" "$repo/eval/config/canonical/$id.yaml" "/out/$id/baseline" \
            --dump-params "/out/$id/baseline/params.txt" > "/out/$id/baseline/run.log" 2>&1
    done
    cp "$repo/src/laserMapping.cpp" /tmp/laserMapping.cpp.orig
    cp "$repo/src/offline_main.cpp" /tmp/offline_main.cpp.orig
    python3 -B /profile.py instrument "$repo"
    for path in laserMapping.cpp offline_main.cpp; do
        diff -u --label "A-v1/$path" "/tmp/$path.orig" --label "profile/$path" "$repo/src/$path" || test "$?" = 1
    done > /out/instrumentation.patch
    catkin_make pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" -DCMAKE_VERBOSE_MAKEFILE=ON > /out/build-profile.log 2>&1
    for id in avia-quick-shack ouster-nc-quad-easy; do
        for run in $(seq "$1"); do
            result="/out/$id/run$run"
            taskset -c "$2" python3 -B /profile.py measure "$bin" "/input/$id.plin" "$repo/eval/config/canonical/$id.yaml" "$result" \
                --mode "$3" --min-khz "$4" --max-khz "$5"
            for file in traj.tum odom.bin cloud.bin cloud_frames.txt params.txt; do
                cmp "/out/$id/baseline/$file" "$result/$file"
            done
            printf "CMP_OK %s run %s (5 outputs)\n" "$id" "$run"
        done
    done
' _ "$runs" "$cpu" "$mode" "$minimum" "$maximum" | tee "$output/summary.log"
{
    printf 'min_khz_after=%s\n' "$(cat "$frequency_dir/scaling_min_freq")"
    printf 'max_khz_after=%s\n' "$(cat "$frequency_dir/scaling_max_freq")"
} >> "$output/meta.txt"
if [[ $mode = fixed ]]; then
    test "$(cat "$frequency_dir/scaling_min_freq")" = "$minimum"
    test "$(cat "$frequency_dir/scaling_max_freq")" = "$maximum"
fi
