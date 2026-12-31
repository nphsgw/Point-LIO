#!/usr/bin/env bash
# Run exactly the already recorded Avia cases in a fresh directory.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 3 ]]
bins=$(realpath -e "$1")
stress=$(realpath -e "$2")
out=$(realpath -m "$3")
case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
mkdir "$out"
(cd "$bins"; sha256sum --strict -c build.sha256)
image=$(cat "$bins/image")
[[ $image == "$(docker image inspect point-lio-noetic:pinned --format '{{.Id}}')" ]]
config=eval/config/canonical/avia-quick-shack.yaml
echo "83c80ba78dec4110e41f40876060a855d2ad47d1ac0dbe5760a4d330c6c1731e  $config" | sha256sum -c -
python3 -B - "$stress" <<'PY'
import hashlib,json,sys
from pathlib import Path
root=Path(sys.argv[1])
actual={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (root/'inputs').glob('*.plin')}
if not actual or actual != json.loads((root/'manifest.json').read_text())['inputs']:
    raise ValueError('stress input mismatch')
PY
docker run --rm --network none --security-opt seccomp=unconfined --user "$(id -u):$(id -g)" \
    --ulimit core=0 -e OMP_NUM_THREADS=1 -v "$bins:/binset:ro" -v "$stress/inputs:/inputs:ro" \
    -v "$PWD/$config:/avia.yaml:ro" -v "$out:/out" "$image" bash -ec '
    . /opt/ros/noetic/setup.sh
    . /ws/devel/setup.sh
    setarch "$(uname -m)" -R true
    for file in /inputs/*.plin; do
        id=$(basename "$file" .plin)
        for v in A B; do
            dir=/out/$id-$v
            mkdir "$dir"
            rc=0
            setarch "$(uname -m)" -R timeout 90s /binset/$v "$file" /avia.yaml "$dir" >"$dir/run.log" 2>&1 || rc=$?
            echo "$rc" >"$dir/exit"
            echo "$id $v $rc"
        done
    done
'
