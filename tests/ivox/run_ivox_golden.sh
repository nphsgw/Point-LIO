#!/usr/bin/env bash
# iVox(IVox・pointBodyToWorld・S3c・S8)の L2 部品ゴールデン出力を Docker 内で生成・照合する。
# 使い方: tests/ivox/run_ivox_golden.sh check|write [ディレクトリ]
# 省略時は golden/ivox。リポジトリ内 golden/ivox への write は人の承認を得てから行う。
set -euo pipefail

mode=${1:?check|write}
repo=$(cd "$(dirname "$0")/../.." && pwd)
golden=$(realpath -m "${2:-$repo/golden/ivox}")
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
    catkin_make ivox_golden --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /tmp/build.log 2>&1 || { tail -40 /tmp/build.log; exit 1; }
    bin=/ws/devel/lib/point_lio/ivox_golden
    test -x "$bin" || { echo "FAIL: ivox_golden was not built"; exit 1; }
    "$bin" "$MODE" /golden
    [ "$MODE" = write ] && chown "$OWNER" /golden/*.bin || true
  '

if [ "$mode" = write ]; then
    (cd "$golden" && sha256sum ivox_add_lru.bin ivox_knn.bin point_body_to_world.bin s3c_init_map.bin s8_map_incremental.bin > SHA256SUMS)
fi
