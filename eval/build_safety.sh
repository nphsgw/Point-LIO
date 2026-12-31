#!/usr/bin/env bash
# Separate diagnostic binaries. Never use these for formal measurements.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 1 ]]
out=$(realpath -m "$1")
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
mkdir "$out"
image=$(docker image inspect --format '{{.Id}}' point-lio-noetic:pinned)
[[ $image == sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead ]]
echo "$image" >"$out/image"
for v in A B; do
    ref=$(git rev-parse "$v-v1^{commit}")
    [[ $ref == 3dc49bc638a4e55c2bf25da0eed255505b660b46 && $v == A ||
       $ref == 9d4fa41493a1ae3564fdea928da5023835ca1822 && $v == B ]]
    echo "$ref" >"$out/$v.commit"
    git archive "$ref" | docker run --rm --network none -i -v "$out:/export" "$image" bash -ec '
        . /opt/ros/noetic/setup.sh
        . /ws/devel/setup.sh
        cd /ws
        repo=/ws/src/point_lio
        if [[ -e $repo ]]; then mv "$repo" /tmp/previous; fi
        mkdir "$repo"
        tar -xf - -C "$repo"
        catkin_make -j4 pointlio_offline --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
            -DCMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer" \
            -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined,float-cast-overflow" \
            -DCMAKE_VERBOSE_MAKEFILE=ON
        cp devel/lib/point_lio/pointlio_offline "/export/$1"
        ldd "/export/$1" | grep -E "libasan|libubsan"
    ' _ "$v" >"$out/$v.log" 2>&1
    expected=10
    if [[ $v == B ]]; then expected=11; fi
    awk -v n="$expected" '
        / -c .*\.cpp$/ {
            if (!/-fsanitize=address,undefined,float-cast-overflow / || !/-fno-omit-frame-pointer / || seen[$NF]++) exit 1
            count++
        }
        END { if (count != n) exit 1 }
    ' "$out/$v.log"
    grep -q libasan "$out/$v.log"
    grep -q libubsan "$out/$v.log"
done
(cd "$out"; sha256sum A B image *.commit *.log >build.sha256)
