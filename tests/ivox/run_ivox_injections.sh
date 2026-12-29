#!/usr/bin/env bash
# iVox の部品ゴールデン判定に対する注入確認を実行する。
# 使い方: bash tests/ivox/run_ivox_injections.sh <基準ディレクトリ> <リポジトリ外の絶対出力ディレクトリ>
set -euo pipefail

repo=$(cd "$(dirname "$0")/../.." && pwd)
baseline=$(realpath -m "${1:?baseline directory required}")
raw_output=${2:?absolute scratch output directory required}
[[ "$raw_output" = /* ]] || { echo "absolute output path required" >&2; exit 2; }
output=$(realpath -m "$raw_output")
case "$output" in
  "$repo"|"$repo/"*) echo "output must be outside the repository" >&2; exit 2 ;;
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
python3 -B "$repo/tests/ivox/prepare_ivox_injections.py" "$repo" "$output/patched"
docker image inspect point-lio-noetic:pinned --format '{{.Id}}' > "$output/image-id.txt"
git -C "$repo" rev-parse HEAD > "$output/source-commit.txt"
git -C "$repo" diff HEAD --binary > "$output/source-diff.patch"

docker run --rm --network none -e OMP_NUM_THREADS=1 -e OWNER="$(id -u):$(id -g)" \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$output":/results \
    -v "$output/patched/ivox3d.h":/ws/src/point_lio/include/ivox/ivox3d.h:ro \
    -v "$output/patched/ivox3d_node.hpp":/ws/src/point_lio/include/ivox/ivox3d_node.hpp:ro \
    -v "$output/patched/Estimator.cpp":/ws/src/point_lio/src/Estimator.cpp:ro \
    -v "$output/patched/laserMapping.cpp":/ws/src/point_lio/src/laserMapping.cpp:ro \
    -v "$output/patched/ivox_golden.cpp":/ws/src/point_lio/tests/ivox/ivox_golden.cpp:ro \
    point-lio-noetic:pinned bash -c '
    set -eo pipefail
    trap '\''chown -R "$OWNER" /results'\'' EXIT
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    cd /ws
    catkin_make ivox_golden --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /results/build.log 2>&1 || { tail -40 /results/build.log; exit 1; }
    for mode in baseline perturb lru_gt_capacity lru_no_splice knn_no_bl010_clear knn_bad_tie_order pbtw_f32_math s8_le_boundary; do
        mkdir -p "/results/$mode"
        PL_IVOX_INJECTION="$mode" /ws/devel/lib/point_lio/ivox_golden write "/results/$mode" > "/results/$mode/generate.log"
    done
  '

python3 -B "$repo/tests/ivox/check_ivox_injections.py" "$baseline" "$output" | tee "$output/comparison.log"
