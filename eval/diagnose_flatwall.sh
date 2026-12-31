#!/usr/bin/env bash
# Diagnostic only: one instrumented export, with the same runtime branch in both arms.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 2 ]]
out=$(realpath -m "$2")
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
mkdir "$out"
input="$HOME/data/slamrun-input"
ref=$(realpath -e "$1")
image=sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5
[[ $(git rev-parse C-v1^{commit}) == 4d6d13bac7ecb9a96350073b1b0ea791bafa507a ]]
grep 'glim-flatwall-' eval/phase4.sha256 >"$out/input.sha256"
[[ $(wc -l <"$out/input.sha256") == 8 ]]
(cd "$input"; sha256sum --strict -c "$out/input.sha256")
git archive C-v1 rust | docker run --rm -i --network none -e OMP_NUM_THREADS=1 \
    -v "$PWD/eval/profile_offline.py:/profile.py:ro" -v "$out:/export" "$image" bash -ec '
    cd /tmp
    tar xf -
    python3 -B /profile.py instrument-rust /tmp
    cd rust
    src=pointlio-event-loop/src
    for file in lib mapping trace; do cp "$src/$file.rs" "$file.orig"; done
    sed -i "/^pub struct Trace {/a\    pub skip_flags: bool," "$src/trace.rs"
    sed -i "/^        Ok(Self {$/a\            skip_flags: mode == \"off\" \&\& std::env::var_os(\"SKIP_FLAGS\").is_some()," "$src/trace.rs"
    sed -i -E "s/^([ ]*)((crate::)?flags\\(.*;)/\\1if !tr.skip_flags { \\2 }/" "$src/lib.rs" "$src/mapping.rs"
    test "$(grep -h -c "if !tr.skip_flags" "$src/lib.rs")" = 2
    test "$(grep -h -c "if !tr.skip_flags" "$src/mapping.rs")" = 2
    for file in lib mapping trace; do diff -u "$file.orig" "$src/$file.rs" || test "$?" = 1; done >/export/diagnostic.patch
    CARGO_TARGET_DIR=/tmp/target cargo build --locked --offline --release -p pointlio-event-loop
    cp /tmp/target/release/pointlio-event-loop /export/probe
' >"$out/build.log" 2>&1
for n in {01..08}; do
    id=glim-flatwall-$n
    docker run --rm --network none --cpuset-cpus 2 -e OMP_NUM_THREADS=1 --user "$(id -u):$(id -g)" \
        -v "$input/phase4-4d6d13b/$id.plin:/input:ro" -v "$ref/$id/C-0:/reference:ro" \
        -v "$out:/export" --tmpfs /out:mode=1777 "$image" bash -ec '
        i=0
        for arm in warm base skip skip base skip base base skip; do
            unset SKIP_FLAGS
            if [[ $arm == skip ]]; then export SKIP_FLAGS=1; fi
            /export/probe avia-quick-shack off 0
            for f in traj.tum odom.bin cloud.bin cloud_frames.txt; do cmp /reference/$f /out/$f; done
            mv /out/profile-frames.tsv /export/"$1-$i-$arm.tsv"
            mv /out/{traj.tum,odom.bin,cloud.bin,cloud_frames.txt} /tmp/
            i=$((i+1))
        done
    ' _ "$id"
    echo "$id OK"
done
(cd "$out"; sha256sum probe build.log diagnostic.patch *.tsv >results.sha256)
