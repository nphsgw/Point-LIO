#!/usr/bin/env bash
# 前処理の部品ゴールデン判定に対する注入確認を実行する。
# 使い方: bash tests/preprocess/run_preprocess_injections.sh <基準ディレクトリ> <新しいスクラッチ出力ディレクトリ>
set -euo pipefail

repo=$(cd "$(dirname "$0")/../.." && pwd)
baseline=$(realpath -m "${1:?baseline directory required}")
output=$(realpath -m "${2:?absolute scratch output directory required}")
[[ "$output" = /* ]] || { echo "absolute output path required" >&2; exit 2; }
case "$output" in
  "$repo/golden"|"$repo/golden/"*) echo "golden/ is forbidden" >&2; exit 2 ;;
esac
[[ ! -e "$output" ]] || { echo "output directory already exists" >&2; exit 2; }

latest_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:latest)
pinned_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:pinned)
if [ "$latest_id" != "$pinned_id" ]; then
    echo "FAIL: point-lio-noetic:latest ($latest_id) != :pinned ($pinned_id)" >&2
    exit 1
fi

(cd "$baseline" && sha256sum --quiet -c SHA256SUMS)
mkdir -p "$output/patched"
python3 -B "$repo/tests/preprocess/prepare_preprocess_injections.py" "$repo" "$output/patched"
docker image inspect point-lio-noetic:pinned --format '{{.Id}}' > "$output/image-id.txt"
git -C "$repo" rev-parse HEAD > "$output/source-commit.txt"
git -C "$repo" diff --binary > "$output/source-diff.patch"

docker run --rm --network none -e OMP_NUM_THREADS=1 -e OWNER="$(id -u):$(id -g)" \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$output":/results \
    -v "$output/patched/preprocess.cpp":/ws/src/point_lio/src/preprocess.cpp:ro \
    -v "$output/patched/point_order.h":/ws/src/point_lio/src/point_order.h:ro \
    -v "$output/patched/IMU_Processing.cpp":/ws/src/point_lio/src/IMU_Processing.cpp:ro \
    -v "$output/patched/preprocess_golden.cpp":/ws/src/point_lio/tests/preprocess/preprocess_golden.cpp:ro \
    point-lio-noetic:pinned bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    cd /ws
    catkin_make preprocess_golden --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /results/build.log 2>&1 || { tail -40 /results/build.log; exit 1; }
    for mode in baseline perturb s2a_avia_start0 s2a_ouster_scale s2b_unstable_sort s2b_f32_perturb s3a_f32_accum s3b_bl009_mirror; do
        mkdir -p "/results/$mode"
        PL_PRE_INJECTION="$mode" /ws/devel/lib/point_lio/preprocess_golden write "/results/$mode" > "/results/$mode/generate.log"
    done
    chown -R "$OWNER" /results
  '

python3 -B "$repo/tests/preprocess/check_preprocess_injections.py" "$baseline" "$output" | tee "$output/comparison.log"
