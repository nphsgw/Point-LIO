#!/usr/bin/env bash
# Build a baseline and a timed executable from each immutable export.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ ( $# == 2 || ( $# == 3 && $3 == ncd-maths-hard ) ) && $1 =~ ^([ABC]|D@[0-9a-f]{40})$ ]] || { echo 'usage: build_phase4.sh A|B|C|D@COMMIT NEW_DIR [ncd-maths-hard]' >&2; exit 2; }
tag=$1-v1
variant=$1
case $1 in
 D@*) commit=${1#D@}; tag=$commit; variant=C;;
 A) commit=3dc49bc638a4e55c2bf25da0eed255505b660b46;;
 B) commit=9d4fa41493a1ae3564fdea928da5023835ca1822;;
 C) commit=4d6d13bac7ecb9a96350073b1b0ea791bafa507a;;
esac
test "$(git rev-parse "$tag^{commit}")" = "$commit"
out=$(realpath -m -- "$2")
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
mkdir "$out"
image=sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5
printf 'tag=%s\ncommit=%s\nimage=%s\n' "$tag" "$commit" "$image" >"$out/build.meta"
extra=()
if [[ $# == 3 ]]; then
    printf 'dataset=%s\n' "$3" >>"$out/build.meta"
    extra=(calibration.patch)
fi
git archive "$commit" | docker run --rm -i --network none -e OMP_NUM_THREADS=1 \
 -v "$PWD/eval/maths_calibration.py:/calibrate.py:ro" \
 -v "$PWD/eval/profile_offline.py:/profile.py:ro" -v "$out:/export" "$image" bash -ec '
 . /opt/ros/noetic/setup.sh
 . /ws/devel/setup.sh
 cd /ws
 repo=/ws/src/point_lio
 # Use a new tree to avoid any source files from the base image.
 mkdir /tmp/source
 tar -xf - -C /tmp/source
 mountpoint -q "$repo" && exit 1
 if [[ -e $repo ]];then mv "$repo" /tmp/previous;fi
 mv /tmp/source "$repo"
 if [[ $2 == ncd-maths-hard ]]; then
    python3 -B /calibrate.py "$repo" /export "$1"
 else
    cp -r "$repo/eval/config/canonical" /export/config
 fi
 if [[ $1 == C ]];then
    cd "$repo/rust"
    rustc -Vv
    build() { cargo build -vv --locked --offline --release -p pointlio-event-loop; }
    bin=$PWD/target/release/pointlio-event-loop
    action=instrument-rust
    files=(rust/pointlio-event-loop/src/{front,lib}.rs)
 else
    g++ --version
    build() { catkin_make -j5 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" -DCMAKE_VERBOSE_MAKEFILE=ON; }
    bin=/ws/devel/lib/point_lio/pointlio_offline
    action=instrument
    files=(src/laserMapping.cpp src/offline_main.cpp)
 fi
 build
 cp "$bin" /export/baseline
 for file in "${files[@]}"; do cp "$repo/$file" "/tmp/${file##*/}.orig"; done
 python3 -B /profile.py "$action" "$repo"
 for file in "${files[@]}"; do
   diff -u "/tmp/${file##*/}.orig" "$repo/$file" || test "$?" = 1
 done >/export/instrumentation.patch
 build
 cp "$bin" /export/timed
' _ "$variant" "${3:-}" >"$out/build.log" 2>&1
(cd "$out"; sha256sum baseline timed config/*.yaml instrumentation.patch "${extra[@]}" build.meta build.log >build.sha256)
