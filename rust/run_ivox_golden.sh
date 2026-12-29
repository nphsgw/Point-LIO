#!/usr/bin/env bash
# Generate candidate outputs in Docker, then use the unchanged Python comparator.
# Usage: [POINTLIO_IVOX_STUB=real|nan|zero] [POINTLIO_IVOX_COMPONENT=<name>] [POINTLIO_IVOX_PROFILE=debug|release] rust/run_ivox_golden.sh <new output directory>
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
[[ $# = 1 ]] || { echo "usage: $0 <new output directory>" >&2; exit 2; }
output=$(realpath -m -- "$1")
case "$output" in "$repo"|"$repo/"*) echo 'output must be outside the repository' >&2; exit 2 ;; esac
[[ ! -e "$output" ]] || { echo 'output directory already exists' >&2; exit 2; }
stub=${POINTLIO_IVOX_STUB:-real}
component=${POINTLIO_IVOX_COMPONENT:-}
profile=${POINTLIO_IVOX_PROFILE:-release}
[[ "$stub" = real || "$stub" = nan || "$stub" = zero ]] || { echo 'POINTLIO_IVOX_STUB must be real, nan or zero' >&2; exit 2; }
[[ "$profile" = debug || "$profile" = release ]] || { echo 'POINTLIO_IVOX_PROFILE must be debug or release' >&2; exit 2; }
if [[ -n "$component" ]]; then
    case "$component" in
        ivox_add_lru|ivox_knn|point_body_to_world|s3c_init_map|s8_map_incremental) ;;
        *) echo "unknown POINTLIO_IVOX_COMPONENT: $component" >&2; exit 2 ;;
    esac
fi
(cd "$repo/golden/ivox" && sha256sum --quiet -c SHA256SUMS)
image=$(docker image inspect point-lio-rust --format '{{.Id}}')
mkdir -p -- "$output"
python3 --version > "$output/python-version.txt"
printf '%s\n' "$image" > "$output/image-id.txt"
printf '%s\n' "$stub" > "$output/stub.txt"
printf '%s\n' "${component:-all}" > "$output/component.txt"
printf '%s\n' "$profile" > "$output/profile.txt"
printf '1\n' > "$output/omp-num-threads.txt"
git -C "$repo" rev-parse HEAD > "$output/source-commit.txt"
git -C "$repo" diff --binary > "$output/source-diff.patch"
(
    cd "$repo"
    git ls-files -co --exclude-standard -z -- rust |
        while IFS= read -r -d '' source; do
            case "$source" in
                *.rs|*.toml|*.lock|*.sh) printf '%s\0' "$source" ;;
            esac
        done |
        LC_ALL=C sort -zu | xargs -0 -r sha256sum --
) > "$output/source-SHA256SUMS"
build_flags=()
if [[ "$profile" = release ]]; then
    build_flags=(--release)
fi
docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e CARGO_TARGET_DIR=/tmp/pointlio-target -e OMP_NUM_THREADS=1 \
    -e POINTLIO_IVOX_STUB="$stub" -e POINTLIO_IVOX_COMPONENT="$component" \
    -v "$repo":/ws/src/point_lio:ro -v "$output":/results \
    -w /ws/src/point_lio/rust "$image" bash -c '
    set -euo pipefail
    profile=$1
    shift
    rustc -vV > /results/rustc.txt
    cargo build "$@" --locked --offline --bin ivox_golden > /results/build.log 2>&1 || { cat /results/build.log; exit 2; }
    "$CARGO_TARGET_DIR/$profile/ivox_golden" /ws/src/point_lio/golden/ivox /results > /results/generate.log 2>&1
    ' _ "$profile" "${build_flags[@]}"
compare_args=()
if [[ -n "$component" ]]; then
    echo "PARTIAL comparison: $component; other components are not judged" > "$output/comparison.log"
    compare_args=(--component "$component")
else
    : > "$output/comparison.log"
fi
if python3 -B "$repo/tests/ivox/compare_ivox_golden.py" "${compare_args[@]}" "$repo/golden/ivox" "$output" >> "$output/comparison.log" 2>&1; then
    status=0
else
    status=$?
fi
printf '%s\n' "$status" > "$output/comparison-exit.txt"
cat "$output/comparison.log"
exit "$status"
