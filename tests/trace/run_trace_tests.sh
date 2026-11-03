#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
input=${INPUT_DIR:-$HOME/data/slamrun-input}
out=$(mktemp -d "${TMPDIR:-/tmp}/pointlio-trace-tests.XXXXXX")
# The standalone suite must assemble exactly the tests that need no C++ output.
python3 -B "$repo/tests/trace/test_trace_format.py" --expect-tests 11 > "$out/python-standalone.log" 2>&1 || { cat "$out/python-standalone.log"; exit 1; }
# Explicitly requested, missing fixture directories/files must fail rather than skip.
mkdir "$out/empty-fixtures"
for fixtures in "$out/missing-fixtures" "$out/empty-fixtures"; do
  set +e
  python3 -B "$repo/tests/trace/test_trace_format.py" --fixtures "$fixtures" --expect-tests 15 > "$out/missing-fixtures.log" 2>&1
  rc=$?
  set -e
  test "$rc" = 1
 done
echo "cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29  $input/avia-quick-shack.plin" | sha256sum -c - >&2

docker run --rm -e TRACE_TEST_DIR=/out -v "$repo":/ws/src/point_lio:ro -v "$input":/input:ro -v "$out":/out point-lio-noetic bash -c '
  set -eo pipefail
  . /opt/ros/noetic/setup.sh
  . /ws/devel/setup.sh
  cd /ws
  catkin_make trace_tests pointlio_offline trace_preprocess_dump --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /out/build.log 2>&1 || { tail -40 /out/build.log; exit 1; }
  /ws/devel/lib/point_lio/trace_tests
  repo=/ws/src/point_lio
  python3 -B "$repo/tests/trace/make_trace_inputs.py" cut /input/avia-quick-shack.plin /out/synthetic.plin 15
  bin=/ws/devel/lib/point_lio/pointlio_offline
  config=$repo/eval/config/canonical/avia-quick-shack.yaml
  args=(--trace full /out/trace.bin --trace-commit aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa --trace-dirty 0
        --trace-build V0 --trace-compiler "g++ test" --trace-image sha256:bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb
        --trace-threads 1 --trace-cpu test --trace-config-sha256 cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc
        --trace-input-sha256 dddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddd)
  mkdir /out/usage
  expect_usage() {
    set +e
    OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$config" /out/usage "$@" > /out/usage.log 2>&1
    rc=$?
    set -e
    test "$rc" = 2 || { cat /out/usage.log; echo "FAIL: usage exit=$rc, expected 2"; exit 1; }
    test -z "$(ls -A /out/usage)"
    test ! -e /out/trace.bin
  }
  expect_usage --unknown
  expect_usage --dump-params
  expect_usage --dump-params ""
  expect_usage --dump-params /out/params.txt --dump-params /out/params.txt
  expect_usage --trace-no-thin
  expect_usage --trace-threads 1
  expect_usage --trace full /out/trace.bin
  expect_usage "${args[@]}" --trace-dirty 0
  invalid=("${args[@]}"); invalid[1]=bogus; expect_usage "${invalid[@]}"
  for option in commit dirty build compiler image threads cpu config-sha256 input-sha256; do
    missing=()
    for ((i=0;i<${#args[@]};++i)); do
      if [ "${args[$i]}" = "--trace-$option" ]; then i=$((i+1)); else missing+=("${args[$i]}"); fi
    done
    expect_usage "${missing[@]}"
  done
  for option in commit dirty build image config-sha256 input-sha256; do
    invalid=("${args[@]}")
    for ((i=0;i<${#invalid[@]};++i)); do
      if [ "${invalid[$i]}" = "--trace-$option" ]; then invalid[$((i+1))]=invalid; fi
    done
    expect_usage "${invalid[@]}"
  done
  index=0
  for threads in unset 2 "" abc 0 01 -1 "1,2" "1 "; do
    dir=/out/threads-$index; index=$((index+1)); mkdir "$dir"
    thread_args=("${args[@]}")
    # For malformed values use matching metadata, proving this is validation,
    # rather than only the existing environment/argument mismatch check.
    if [ "$threads" != unset ] && [ "$threads" != 2 ]; then
      for ((i=0;i<${#thread_args[@]};++i)); do
        if [ "${thread_args[$i]}" = --trace-threads ]; then thread_args[$((i+1))]=$threads; fi
      done
    fi
    set +e
    if [ "$threads" = unset ]; then
      env -u OMP_NUM_THREADS "$bin" /missing /missing "$dir" --dump-params "$dir/params.txt" "${thread_args[@]}" > "$dir.log" 2>&1
    else
      OMP_NUM_THREADS=$threads "$bin" /missing /missing "$dir" --dump-params "$dir/params.txt" "${thread_args[@]}" > "$dir.log" 2>&1
    fi
    rc=$?
    set -e
    test "$rc" = 4 || { cat "$dir.log"; echo "FAIL: threads exit=$rc, expected 4"; exit 1; }
    test -z "$(ls -A "$dir")"
    test ! -e /out/trace.bin
  done
  for name in full-thin full-no-thin full-repeat divergence-thin divergence-no-thin; do
    dir=/out/$name; mkdir "$dir"; success=("${args[@]}"); success[2]=$dir/trace.bin
    case $name in divergence-*) success[1]=divergence;; esac
    case $name in *no-thin|full-repeat) success+=(--trace-no-thin);; esac
    OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$config" "$dir" "${success[@]}" --dump-params "$dir/params.txt" > "$dir/run.log" 2>&1
  done
  cmp /out/full-no-thin/trace.bin /out/full-repeat/trace.bin
  args[2]=/dev/full
  set +e
  OMP_NUM_THREADS=1 "$bin" /missing /missing /out "${args[@]}"
  rc=$?
  set -e
  test "$rc" = 3
  test ! -e /out/trace.bin
'

# Exercise the actual host wrapper, including its early checks and retry loop.
runner=$repo/tests/trace/run_trace.sh
expect_wrapper_failure() {
  expected=$1; label=$2; shift 2
  set +e
  env -u EXTRA_CXX_FLAGS -u OMP_NUM_THREADS INPUT_FILE="$out/synthetic.plin" "$@" \
    "$runner" full avia-quick-shack "$out/wrapper-$label" > "$out/wrapper-$label.log" 2>&1
  rc=$?
  set -e
  test "$rc" = "$expected" || { cat "$out/wrapper-$label.log"; echo "FAIL: wrapper exit=$rc, expected $expected"; exit 1; }
  test ! -e "$out/wrapper-$label"
}
expect_wrapper_failure 2 flags EXTRA_CXX_FLAGS=-g OMP_NUM_THREADS=1
expect_wrapper_failure 4 unset
expect_wrapper_failure 4 empty OMP_NUM_THREADS=
expect_wrapper_failure 4 nonnumeric OMP_NUM_THREADS=abc
expect_wrapper_failure 4 zero OMP_NUM_THREADS=0
expect_wrapper_failure 4 leading-zero OMP_NUM_THREADS=01
set +e
INPUT_FILE="$out/synthetic.plin" POINTLIO_TRACE_TEST_FILE=/dev/full OMP_NUM_THREADS=1 EXTRA_CXX_FLAGS= \
  "$runner" full avia-quick-shack "$out/runner-devfull" > "$out/wrapper-devfull.log" 2>&1
rc=$?
set -e
test "$rc" = 3 || { cat "$out/wrapper-devfull.log"; echo "FAIL: dev/full exit=$rc, expected 3"; exit 1; }
for name in full-thin full-no-thin full-repeat divergence-thin divergence-no-thin; do
  python3 -B "$repo/tests/trace/trace_format.py" check "$out/$name/trace.bin"
done
python3 -B "$repo/tests/trace/test_trace_format.py" --fixtures "$out" --expect-tests 15
echo "trace tests: $out"
