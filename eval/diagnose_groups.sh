#!/usr/bin/env bash
# Per-scan prediction and LiDAR group totals. Diagnostic exports only.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 2 ]]
ref=$(realpath -e "$1")
out=$(realpath -m "$2")
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
mkdir "$out"
input="$HOME/data/slamrun-input"
image=sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5
grep 'glim-flatwall-' eval/phase4.sha256 >"$out/input.sha256"
[[ $(wc -l <"$out/input.sha256") == 8 ]]
(cd "$input"; sha256sum --strict -c "$out/input.sha256")
[[ $(git rev-parse B-v1^{commit}) == 9d4fa41493a1ae3564fdea928da5023835ca1822 ]]
[[ $(git rev-parse C-v1^{commit}) == 4d6d13bac7ecb9a96350073b1b0ea791bafa507a ]]
for v in B C; do
    git archive "$v-v1" | docker run --rm -i --network none -e OMP_NUM_THREADS=1 -v "$out:/export" "$image" bash -ec '
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    cd /ws
    repo=/ws/src/point_lio
    if [[ -e $repo ]];then mv "$repo" /tmp/previous;fi
    mkdir "$repo"
    tar xf - -C "$repo"
    if [[ $1 == B ]]; then
        f=$repo/src/laserMapping.cpp
        cp "$f" /tmp/orig
        sed -i "
        /double pcl_beg_time = Measures.lidar_beg_time;/i double before=0, after=0, tick=omp_get_wtime();
        /predict_state_to_group();/a before+=omp_get_wtime()-tick; tick=omp_get_wtime();
        /if(s7_trace)s7_trace->finish(false);/a after+=omp_get_wtime()-tick; tick=omp_get_wtime();
        /if(s7_trace)s7_trace->finish(true);/a after+=omp_get_wtime()-tick; tick=omp_get_wtime();
        " "$f"
        sed -i "/double pcl_beg_time = Measures.lidar_beg_time;/,/bool has_imu = false;/ { /pbp output effect feat num:/{ n; a fprintf(stderr, \"GROUP %zu %.12f %.12f\\\\n\", time_seq.size(), before, after);
        } }" "$f"
        diff -u /tmp/orig "$f" >/export/B.patch || test "$?" = 1
        cp "$repo/eval/config/canonical/avia-quick-shack.yaml" /export/avia.yaml
        catkin_make -j5 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES=""
        cp devel/lib/point_lio/pointlio_offline /export/B
    else
        cd "$repo/rust"
        f=pointlio-event-loop/src/lib.rs
        cp "$f" /tmp/orig
        sed -i "
        /for (i, .*count) in frame.groups/i let mut before=0.; let mut after=0.; let mut tick=std::time::Instant::now();
        /self.map.group(/i before+=tick.elapsed().as_secs_f64(); tick=std::time::Instant::now();
        /first = end;/i after+=tick.elapsed().as_secs_f64(); tick=std::time::Instant::now();
        /assert_eq!(first, frame.points.len());/a eprintln!(\"GROUP {} {} {}\",frame.groups.len(),before,after);
        " "$f"
        diff -u /tmp/orig "$f" >/export/C.patch || test "$?" = 1
        CARGO_TARGET_DIR=/tmp/target cargo build --locked --offline --release -p pointlio-event-loop
        cp /tmp/target/release/pointlio-event-loop /export/C
    fi' _ "$v" >"$out/$v.build" 2>&1
done
for n in {01..08}; do
    id=glim-flatwall-$n
    docker run --rm --network none --cpuset-cpus 2 -e ID="$n" -e OMP_NUM_THREADS=1 --user "$(id -u):$(id -g)" \
        -v "$input/phase4-4d6d13b/$id.plin:/input:ro" -v "$ref/$id:/reference:ro" \
        -v "$out:/export" --tmpfs /out:mode=1777 "$image" bash -ec '
        . /opt/ros/noetic/setup.sh
        . /ws/devel/setup.sh
        i=0
        for v in B C B C C B; do
            if [[ $v == B ]]; then set -- B /input /export/avia.yaml /out; else set -- C avia-quick-shack off 0; fi
            /export/"$@" >/export/$i-$v-$ID.log 2>&1
            for f in traj.tum odom.bin cloud.bin cloud_frames.txt; do cmp /reference/$v-0/$f /out/$f; mv /out/$f /tmp/; done
            i=$((i+1))
        done
    '
    echo "$id OK"
done
(cd "$out"; sha256sum B C *.patch *.log *.build avia.yaml >results.sha256)
