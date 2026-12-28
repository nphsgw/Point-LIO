#!/usr/bin/env bash
# BL-002 の TSan 回帰テスト(tests/math/tsan_tests.cpp)を Docker 内でビルド・実行する。
# liblog4cxx の既知の起動時 lock-order-inversion で早期終了しないよう halt_on_error=0 とし、
# 出力に Point-LIO(/ws/src/point_lio/)由来の TSan 警告(または任意の data race)が 1 件でもあれば終了 66 で失敗にする。
# 使い方: tests/math/run_tsan_tests.sh
set -euo pipefail

repo=$(cd "$(dirname "$0")/../.." && pwd)

docker run --rm --security-opt seccomp=unconfined \
  -e OMP_NUM_THREADS=1 \
  -v "$repo":/ws/src/point_lio:ro \
  point-lio-noetic:latest bash -c '
    set -eo pipefail
    . /opt/ros/noetic/setup.sh
    cd /ws
    . /ws/devel/setup.sh
    catkin_make tsan_tests --cmake-args -DCATKIN_WHITELIST_PACKAGES="" \
      -DCMAKE_CXX_FLAGS_DEBUG="-g -fsanitize=thread -fno-omit-frame-pointer" \
      -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=thread -B/usr/lib/gcc/x86_64-linux-gnu/10" > /tmp/tsan_build.log 2>&1 \
      || { tail -40 /tmp/tsan_build.log; exit 1; }
    bin=/ws/devel/lib/point_lio/tsan_tests
    test -x "$bin" || { echo "FAIL: tsan_tests was not built"; exit 1; }
    rm -f /tmp/tsan_out.* /tmp/tsan_gtest.log
    test_rc=0
    TSAN_OPTIONS="halt_on_error=0:second_deadlock_stack=1:log_path=/tmp/tsan_out" \
      setarch "$(uname -m)" -R "$bin" > /tmp/tsan_gtest.log 2>&1 || test_rc=$?
    cat /tmp/tsan_gtest.log
    python3 - "$test_rc" <<'\''PY'\''
import glob, re, sys
test_rc = int(sys.argv[1])
gtest_log = open("/tmp/tsan_gtest.log", errors="replace").read()
gtest_passed = (re.search(r"\[\s+PASSED\s+\] \d+ tests?\.", gtest_log) is not None) and ("[  FAILED  ]" not in gtest_log)
files = sorted(glob.glob("/tmp/tsan_out.*"))
bad = []
other = 0
for path in files:
    text = open(path, errors="replace").read()
    for blk in re.split(r"(?=^WARNING: ThreadSanitizer:)", text, flags=re.M):
        if not blk.startswith("WARNING: ThreadSanitizer:"):
            continue
        first = blk.splitlines()[0]
        if "data race" in first or "/ws/src/point_lio/" in blk:
            bad.append(blk)
        elif "lock-order-inversion" in first and "liblog4cxx.so" in blk:
            other += 1
        elif "unlock of an unlocked mutex" in first and "libOpenNI2.so" in blk:
            other += 1
        else:
            bad.append(blk)
print(f"tsan_tests gtest_rc={test_rc} gtest_passed={gtest_passed} pointlio_or_race_warnings={len(bad)} known_external_warnings={other}")
if bad:
    for b in bad[:5]:
        print(b[:1500])
    sys.exit(66)
if not gtest_passed:
    sys.exit(1)
if test_rc not in (0, 66):
    sys.exit(test_rc)
if test_rc == 66 and other == 0:
    sys.exit(66)
PY
  '
