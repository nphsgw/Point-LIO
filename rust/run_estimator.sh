#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 2 ]] || { echo 'usage: rust/run_estimator.sh components NEW_DIR | ID B_TRACE_DIR' >&2; exit 2; }
if [[ $1 == components ]]; then
    out=$(realpath -m "$2")
    case "$out" in "$PWD"|"$PWD/"*) exit 2;; esac
    mkdir "$out"
    mount="$out:/out"
    offset=0
else
    config=$1
    input="$HOME/data/slamrun-input/$1.plin"
    case "$1" in
        avia-quick-shack) sha=cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29 ;;
        ouster-nc-quad-easy) sha=571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59 ;;
        full-thin|drop-imu|duplicate-imu|stationary-imu|fuzz-imu|modified-full|repeated-full)
            config=avia-quick-shack
            # Only fixtures from tests/trace/run_trace_tests.sh, whose metadata
            # uses a dummy image and commit. Never accept those for development data.
            case "$1" in
                full-thin) name=synthetic; sha=a8d99662379ff5eb9be9135a6d9811d49e91e86a7da7e20d680949345f52747d ;;
                drop-imu) name=$1; sha=892203aef27949b6b23ce11d2a2bc574cdc79306fdf1e3d04e9615fc70935717 ;;
                duplicate-imu) name=$1; sha=7f66bef1e7ce1884304b16acee91a9a4ff7da986839409df5e2026df0b04c222 ;;
                stationary-imu) name=$1; sha=6f9ac32163dfe5949746e9a12314832804843696225e574f153802255bd46bb9 ;;
                fuzz-imu) name=$1; sha=45645798674aea144ba23b34f990a76f0f5a7130c39b3b82b417590998f8a4a4 ;;
                modified-full) name=modified; sha=b8e3ea6bab8f9dce40b2b1b7daf4a7255fb940015515787a46b6a877a2ba3e95 ;;
                repeated-full) name=repeated-imu; sha=296a74bec1d19a745aa586b9e0ae4df4b1f5eff2d6d5d3657d5239d790186388 ;;
            esac
            input="$2/../$name.plin"
            ;;
        *) exit 2;;
    esac
    echo "$sha  $input" | sha256sum -c -
    trace=$(realpath -e "$2/trace.bin")
    offset=$(python3 -B - "$trace" "$sha" "eval/config/canonical/$config.yaml" "$1" "$config" <<'PY'
import hashlib, pathlib, sys
sys.path.insert(0, "tests/trace")
import trace_format
with open(sys.argv[1], "rb") as f:
    h = trace_format.read_header(f)
    fixture = sys.argv[4] != sys.argv[5]
    image = 'sha256:4ffccd043d071a088d7b09e80eb78cbef3b61d777e2b4f146768bac3def2dead'
    if fixture:
        image = 'sha256:' + 'b'*64
        if h['commit'] != 'a'*40:
            raise SystemExit('unexpected fixture provenance')
    if (h['mode'] or h['writer'] or h['dirty'] or h['threads'] != '1'
        or h['image'] != image
        or h['input_sha256'] != sys.argv[2]
        or h['config_sha256'] != hashlib.sha256(pathlib.Path(sys.argv[3]).read_bytes()).hexdigest()):
        raise SystemExit('B trace provenance mismatch')
    print(h, file=sys.stderr)
    print(f.tell())
PY
)
    mount="$trace:/trace:ro"
fi
docker run --rm --network none --user "$(id -u):$(id -g)" -e OMP_NUM_THREADS=1 \
  -e CARGO_TARGET_DIR=/tmp/target -v "$PWD:/repo:ro" -v "$mount" -w /repo/rust \
  point-lio-rust cargo run --release --locked --offline -p pointlio-estimator --example replay -- "$1" "$offset"
