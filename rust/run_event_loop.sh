#!/usr/bin/env bash
# Canonical files only. Synthetic PLIN files are paired with a checked B trace.
set -euo pipefail
cd "$(dirname "$0")/.."
usage(){ echo "usage: $0 ID NEW_DIR off|full|divergence [FIXTURE_PLIN B_TRACE] | s9 INPUT NEW_DIR" >&2; exit 2; }
[[ $# == 3 || $# == 5 ]] || usage
image=$(docker image inspect --format '{{.Id}}' point-lio-rust)
[[ $image == sha256:1aec8ce20e45bf85982dc8fd4cbd90e45ee8c58f65d61b6a07f5b6813d79ddb5 ]] || exit 2
if [[ $1 == s9 ]]; then
    [[ $# == 3 ]] || usage
    input=$(realpath -e "$2")
    dir=$(realpath -m "$3")
    args=(s9)
else
    case "$1" in
        avia-quick-shack)
            sha=cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29
            config=83c80ba78dec4110e41f40876060a855d2ad47d1ac0dbe5760a4d330c6c1731e ;;
        ouster-nc-quad-easy)
            sha=571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59
            config=4ce3eca9ebf9fb1115882c710cdd3b472331ff25007ccf304c073a55ac642026 ;;
        *) usage ;;
    esac
    case "$3" in off|full|divergence) ;; *) usage;; esac
    input="$HOME/data/slamrun-input/$1.plin"
    dir=$(realpath -m "$2")
    dense=0
    if [[ $# == 5 ]]; then
        input=$(realpath -e "$4")
        [[ $1 == avia-quick-shack ]] || usage
        fixture=$(python3 -B - "$5" "$config" <<'PY'
import sys
sys.path.insert(0, "tests/trace")
import trace_format
with open(sys.argv[1],"rb") as f:
    h = trace_format.read_header(f)
if h["mode"] or h["writer"] or h["config_sha256"] != sys.argv[2]:
    raise SystemExit("expected matching B full trace")
print(h["input_sha256"], int(h["interval"] == 1))
PY
)
        read -r sha dense <<<"$fixture"
    fi
    echo "$config  eval/config/canonical/$1.yaml" | sha256sum -c -
    echo "$sha  $input" | sha256sum -c -
    dirty=0
    [[ -z $(git status --porcelain) ]] || dirty=1
    cpu=$(LC_ALL=C lscpu | sed -n 's/^Model name: *//p' | sed -n '1p')
    compiler=$(docker run --rm --network none "$image" rustc --version)
    args=("$1" "$3" "$dense" "$(git rev-parse HEAD)" "$dirty" "$compiler" "$image" "$cpu" "$config" "$sha")
fi
case "$dir" in "$PWD"|"$PWD/"*) echo 'output must be outside repository' >&2; exit 2;; esac
mkdir "$dir"
docker run --rm --network none --user "$(id -u):$(id -g)" -e OMP_NUM_THREADS=1 \
    -e CARGO_TARGET_DIR=/tmp/target -v "$PWD:/repo:ro" -v "$input:/input:ro" -v "$dir:/out" \
    -w /repo/rust "$image" cargo run --release --locked --offline -p pointlio-event-loop -- "${args[@]}"
