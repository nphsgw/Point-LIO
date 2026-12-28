#!/usr/bin/env bash
# 前処理(S2a・S2b・S3a・S3b)の L2 部品ゴールデン出力を Docker 内で生成・照合する。
# 使い方: tests/preprocess/run_preprocess_golden.sh check|write [ディレクトリ]
# 省略時は golden/preprocess。リポジトリ内 golden/preprocess への write は人の承認を得てから行う。
set -euo pipefail

mode=${1:?check|write}
repo=$(cd "$(dirname "$0")/../.." && pwd)
golden=${2:-$repo/golden/preprocess}
latest_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:latest)
pinned_id=$(docker image inspect --format '{{.Id}}' point-lio-noetic:pinned)
if [ "$latest_id" != "$pinned_id" ]; then
    echo "FAIL: point-lio-noetic:latest ($latest_id) != :pinned ($pinned_id)" >&2
    exit 1
fi

case $mode in
  check)
    (cd "$golden" && sha256sum -c --quiet SHA256SUMS)
    mount="$golden:/golden:ro"
    ;;
  write)
    mkdir -p "$golden"
    mount="$golden:/golden"
    ;;
  *)
    echo "usage: $0 check|write [dir]" >&2
    exit 2
    ;;
esac

docker run --rm --network none -e OMP_NUM_THREADS=1 -e MODE="$mode" -e OWNER="$(id -u):$(id -g)" \
    -v "$repo":/ws/src/point_lio:ro -v "$mount" point-lio-noetic:pinned bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    cd /ws
    . /ws/devel/setup.sh
    catkin_make preprocess_golden --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /tmp/build.log 2>&1 || { tail -40 /tmp/build.log; exit 1; }
    bin=/ws/devel/lib/point_lio/preprocess_golden
    test -x "$bin" || { echo "FAIL: preprocess_golden was not built"; exit 1; }
    "$bin" "$MODE" /golden
    [ "$MODE" = write ] && chown "$OWNER" /golden/*.bin || true
  '

if [ "$mode" = write ]; then
    (cd "$golden" && sha256sum s2a_avia.bin s2a_ouster.bin s2b_downsample.bin s3a_imu_init.bin s3b_init_attitude.bin > SHA256SUMS)
fi
