#!/usr/bin/env bash
# Development inputs only. A pilot cannot produce a formal result.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 5 && $1 =~ ^[0-9]+$ && $3 =~ ^(avia-quick-shack|ouster-nc-quad-easy)$ && $5 =~ ^(pilot|fixed)$ ]] || exit 2
cpu=$1
root=$(realpath "$2")
sensor=$3
out=$(realpath -m "$4")
mode=$5
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
image=sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5
policy=/sys/devices/system/cpu/cpu$cpu/cpufreq
low=$(cat "$policy/scaling_min_freq")
high=$(cat "$policy/scaling_max_freq")
if [[ $mode == fixed && $low != "$high" ]]; then echo 'CPU frequency not fixed' >&2; exit 1; fi
input=$HOME/data/slamrun-input
grep -F "  $sensor.plin" eval/phase4.sha256 | (cd "$input"; sha256sum -c -)
for v in A B C; do
    dir=$root/$v
    (cd "$dir"; sha256sum -c build.sha256)
    printf 'tag=%s-v1\ncommit=%s\nimage=%s\n' "$v" "$(git rev-parse "$v-v1^{commit}")" "$image" | cmp - "$dir/build.meta"
    cmp "$root/A/config/$sensor.yaml" "$dir/config/$sensor.yaml"
done
mkdir "$out"
lscpu >"$out/cpu.txt"
record() {
    test "$low" = "$(cat "$policy/scaling_min_freq")"
    test "$high" = "$(cat "$policy/scaling_max_freq")"
    paste /proc/loadavg "$policy/scaling_cur_freq" >>"$out/load.tsv"
}
count=1
if [[ $mode == fixed ]]; then count=10; fi
for v in A B C; do
    args=()
    files=(traj.tum cloud_frames.txt cloud.bin odom.bin)
    base=(/binset/baseline /input "/binset/config/$sensor.yaml" /out --dump-params /out/params.txt)
    if [[ $v == C ]]; then
        base=(/binset/baseline "$sensor" off 0)
        args=(--rust-sensor "$sensor")
    else
        files+=(params.txt)
    fi
    for ((i=0; i<=count; i++)); do
        run=$out/$v-$i
        mkdir "$run"
        cmd=("${base[@]}")
        if ((i)); then
            cmd=(python3 -B /profile.py measure /binset/timed /input "/binset/config/$sensor.yaml" /out
                 --mode "$mode" --min-khz "$low" --max-khz "$high" "${args[@]}")
        fi
        record
        docker run --rm --network none --user "$(id -u):$(id -g)" --cpuset-cpus "$cpu" -e OMP_NUM_THREADS=1 \
            -v "$input/$sensor.plin:/input:ro" -v "$root/$v:/binset:ro" -v "$run:/out" \
            -v "$PWD/eval/profile_offline.py:/profile.py:ro" "$image" bash -ec \
            '. /opt/ros/noetic/setup.sh; . /ws/devel/setup.sh; "$@"; exit $?' _ "${cmd[@]}" >"$run.log" 2>&1
        record
        if ((i)); then
            for f in "${files[@]}"; do cmp "$out/$v-0/$f" "$run/$f"; done
            echo "$v $i OK"
        fi
    done
done
