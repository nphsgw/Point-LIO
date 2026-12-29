#!/usr/bin/env bash
# iVox(IVox・pointBodyToWorld・S3c・S8)の L1 テスト(tests/ivox/ivox_tests.cpp)を Docker 内でビルドして実行する。
# 使い方: tests/ivox/run_ivox_tests.sh [gtest の引数 ...]
set -euo pipefail

repo=$(cd "$(dirname "$0")/../.." && pwd)
latest_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:latest)
pinned_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:pinned)
if [ "$latest_id" != "$pinned_id" ]; then
    echo "FAIL: point-lio-noetic:latest ($latest_id) != :pinned ($pinned_id)" >&2
    exit 1
fi

docker run --rm --network none -e OMP_NUM_THREADS=1 -v "$repo":/ws/src/point_lio:ro point-lio-noetic:pinned bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    cd /ws
    . /ws/devel/setup.sh
    catkin_make ivox_tests --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /tmp/build.log 2>&1 || { tail -40 /tmp/build.log; exit 1; }
    bin=/ws/devel/lib/point_lio/ivox_tests
    test -x "$bin" || { echo "FAIL: ivox_tests was not built (GTest not found?)"; exit 1; }
    "$bin" "$@"
  ' bash "$@"
