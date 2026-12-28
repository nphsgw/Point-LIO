#!/usr/bin/env bash
# ハーネス判定(T1・T3・T4・T11・T13 と、T10・T12 の未確認分岐)の注入による確認(§6 条件5)。
# 使い方: tests/harness/run_harness_injections.sh <リポジトリ外の新しい出力ディレクトリ>
# 環境変数: DATA_DIR(既定 ~/data/slamrun)、INPUT_DIR(既定 ~/data/slamrun-input)、
#           BASELINE_DIR(既定 ~/data/slamrun-runs/baseline-step0/avia-quick-shack/run01)、
#           VENV_PY(既定 ~/clone/slamrun/.venv/bin/python)
set -euo pipefail

out=${1:?output dir required}
repo=$(cd "$(dirname "$0")/../.." && pwd)
data=${DATA_DIR:-$HOME/data/slamrun}
input=${INPUT_DIR:-$HOME/data/slamrun-input}
baseline=${BASELINE_DIR:-$HOME/data/slamrun-runs/baseline-step0/avia-quick-shack/run01}
venv_py=${VENV_PY:-$HOME/clone/slamrun/.venv/bin/python}
image=point-lio-noetic:latest

case "$out" in
  "$repo"|"$repo"/*) echo "refusing output dir inside repo: $out" >&2; exit 2 ;;
esac
if [ -e "$out" ] && [ -n "$(ls -A "$out" 2>/dev/null || true)" ]; then
  echo "output dir is not empty: $out" >&2; exit 2
fi
mkdir -p "$out"
out=$(cd "$out" && pwd)

summary="$out/summary.log"
fail_count=0

note() { printf '%s\n' "$*" | tee -a "$summary"; }

# 1. 環境とデータの照合
latest_id=$(docker image inspect -f '{{.Id}}' "$image")
pinned_id=$(docker image inspect -f '{{.Id}}' point-lio-noetic:pinned)
if [ "$latest_id" != "$pinned_id" ]; then
  echo "image mismatch: latest=$latest_id pinned=$pinned_id" >&2; exit 1
fi
test -x "$venv_py" || { echo "missing venv python: $venv_py" >&2; exit 1; }
test -d "$baseline" || { echo "missing baseline dir: $baseline" >&2; exit 1; }

note "=== harness injection validation ==="
note "date=$(date -Iseconds)"
note "git_head=$(git -C "$repo" rev-parse HEAD)"
note "git_dirty=$(git -C "$repo" status --porcelain | wc -l)"
note "image=$image"
note "image_id=$latest_id"
note "omp_num_threads=1"
git -C "$repo" status --porcelain > "$out/git_status.txt"
git -C "$repo" diff HEAD > "$out/git_diff.patch"

{
  echo "05a56e75898f952766f136d1e5db64a35d202e990e3b1052558369d8384d7ffe  $data/avia/2020-09-16-quick-shack.bag"
  echo "64e4d2cdaffc652c4c536e9718a24999d0dd24ab71d255738a449d9683fc4215  $data/newer_college/2021-07-01-10-37-38-quad-easy-002.bag"
  echo "cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29  $input/avia-quick-shack.plin"
  echo "571d5063f5121b7e745f1f8843a92a01a735734a1be7eafaa641638db0cd5a59  $input/ouster-nc-quad-easy.plin"
} | sha256sum -c - | tee -a "$summary"

# 2. 無改変の pointlio_offline 出力(avia-quick-shack)
note "--- build & run clean pointlio_offline (avia-quick-shack) ---"
clean_off="$out/clean_offline_avia"
OMP_NUM_THREADS=1 "$repo/eval/run_offline.sh" avia-quick-shack "$clean_off" > "$out/clean_offline_avia.stdout" 2>&1
note "clean_offline_avia=ok"

# 結果チェック用ヘルパー
expect_pass() {
  local name=$1; shift
  local log="$out/${name}.log"
  local rc=0
  "$@" > "$log" 2>&1 || rc=$?
  if [ "$rc" -eq 0 ]; then
    note "PASS_CONTROL $name rc=0"
  else
    note "UNEXPECTED_FAIL $name rc=$rc log=$log"
    fail_count=$((fail_count + 1))
  fi
}

expect_fail() {
  local name=$1 pattern=$2; shift 2
  local log="$out/${name}.log"
  local rc=0
  "$@" > "$log" 2>&1 || rc=$?
  if [ "$rc" -ne 0 ] && grep -Fq -- "$pattern" "$log"; then
    local matched
    matched=$(grep -Fm1 -- "$pattern" "$log" | tr -d '\r')
    note "PASS_INJECTION $name rc=$rc matched=[$matched]"
  else
    note "UNEXPECTED_RESULT $name rc=$rc pattern=[$pattern] log=$log"
    fail_count=$((fail_count + 1))
  fi
}

# T1/T3/T4 用の作業 /input を準備するヘルパー
# ouster は常に元の .plin へのコンテナ内 symlink とし、~/data/slamrun-input は :ro で渡す
make_extract_input() {
  local dir=$1 mode=$2
  mkdir -p "$dir"
  ln -s /input_orig/ouster-nc-quad-easy.plin "$dir/ouster-nc-quad-easy.plin"
  if [ "$mode" = "clean" ]; then
    ln -s /input_orig/avia-quick-shack.plin "$dir/avia-quick-shack.plin"
  else
    python3 -B - "$input/avia-quick-shack.plin" "$dir/avia-quick-shack.plin" "$mode" <<'PY'
import shutil, struct, sys

src, dst, mode = sys.argv[1], sys.argv[2], sys.argv[3]
HEAD = struct.Struct("<B3xIIIII")

with open(src, "rb") as f:
    header = f.read(16)
    assert header[:8] == b"PLIOIN01"
    if mode == "drop_last":
        offsets = []
        pos = 16
        while True:
            h = f.read(HEAD.size)
            if not h:
                break
            assert len(h) == HEAD.size
            kind, bs, bn, ss, sn, n = HEAD.unpack(h)
            offsets.append(pos)
            f.seek(n, 1)
            pos += HEAD.size + n
        assert len(offsets) > 1
        cut = offsets[-1]
        f.seek(0)
        with open(dst, "wb") as g:
            rem = cut
            while rem > 0:
                chunk = f.read(min(1 << 20, rem))
                assert chunk
                g.write(chunk)
                rem -= len(chunk)
    elif mode == "byte_flip":
        with open(dst, "wb") as g:
            g.write(header)
            h = f.read(HEAD.size)
            assert len(h) == HEAD.size
            kind, bs, bn, ss, sn, n = HEAD.unpack(h)
            assert n > 0
            g.write(h)
            b = f.read(1)
            g.write(bytes([b[0] ^ 0x01]))
            shutil.copyfileobj(f, g, 1 << 20)
    elif mode in ("imu_stamp_back", "lidar_stamp_back"):
        target_kind = 1 if mode == "imu_stamp_back" else 3
        prev_sec = None
        seen = 0
        patched = False
        with open(dst, "wb") as g:
            g.write(header)
            while True:
                h = f.read(HEAD.size)
                if not h:
                    break
                assert len(h) == HEAD.size
                kind, bs, bn, ss, sn, n = HEAD.unpack(h)
                if kind == target_kind:
                    seen += 1
                    if seen == 1:
                        prev_sec = ss
                    elif seen == 2 and not patched:
                        assert prev_sec is not None and prev_sec > 0
                        ss = prev_sec - 1
                        h = HEAD.pack(kind, bs, bn, ss, sn, n)
                        patched = True
                g.write(h)
                rem = n
                while rem > 0:
                    chunk = f.read(min(1 << 20, rem))
                    assert chunk
                    g.write(chunk)
                    rem -= len(chunk)
        assert patched, f"did not patch {mode}"
    else:
        raise SystemExit(f"unknown mode: {mode}")
PY
  fi
}

run_extract_in_docker() {
  local work_input=$1; shift
  local tests="$*"
  docker run --rm -e TESTS="$tests" \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$data":/data:ro \
    -v "$input":/input_orig:ro \
    -v "$work_input":/input \
    "$image" bash -c '. /opt/ros/noetic/setup.sh && . /ws/devel/setup.sh &&
      cd /ws/src/point_lio/tests/harness && python3 -m unittest -v $TESTS'
}

# T13 を1つの Docker ビルド・複数回実行で検証するヘルパー(clean + 4 mutate)
run_t13_suite() {
  docker run --rm \
    -v "$repo":/ws/src/point_lio:ro \
    -v "$out":/out_host \
    "$image" bash -c '
      set -eo pipefail
      . /opt/ros/noetic/setup.sh
      cd /ws
      . /ws/devel/setup.sh
      catkin_make harness_tests --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /out_host/t13_build.log 2>&1
      bin=/ws/devel/lib/point_lio/harness_tests
      for mode in clean t13_time t13_col t13_line t13_odom_size; do
        d=$(mktemp -d)
        rc=0
        if [ "$mode" = clean ]; then
          unset MUTATE
          $bin t13 "$d" > "/out_host/t13_${mode}.log" 2>&1 || rc=$?
        else
          MUTATE="$mode" $bin t13 "$d" > "/out_host/t13_${mode}.log" 2>&1 || rc=$?
        fi
        echo "$rc" > "/out_host/t13_${mode}.rc"
        rm -rf "$d"
      done
    '
}

# 3. Clean controls
note "--- clean controls ---"
make_extract_input "$out/in_clean" clean
expect_pass "ctrl_extract_t1_t3_t4" run_extract_in_docker "$out/in_clean" \
  test_extract.ExtractTest.test_t1_counts \
  test_extract.ExtractTest.test_t4_stamp_monotonic \
  test_extract.ExtractTest.test_t3_deterministic

expect_pass "ctrl_t11" "$repo/tests/harness/run_t11.sh" avia-quick-shack "$clean_off"
expect_pass "ctrl_t10" "$venv_py" -I "$repo/tests/harness/check_runs.py" t10 avia-quick-shack "$clean_off"
expect_pass "ctrl_t12" "$venv_py" -I "$repo/tests/harness/check_runs.py" t12 "$clean_off" "$baseline"

# 4. T13 suite (clean + 4 injections)
note "--- t13 clean & injections ---"
run_t13_suite
for spec in \
  "clean:0:" \
  "t13_time:1:time differs from lidar_end_time" \
  "t13_col:1:column " \
  "t13_line:1:expected 3 lines" \
  "t13_odom_size:1:odom.bin size"
do
  IFS=: read -r mode want pat <<< "$spec"
  rc=$(cat "$out/t13_${mode}.rc")
  log="$out/t13_${mode}.log"
  if [ "$mode" = clean ]; then
    if [ "$rc" -eq 0 ]; then
      note "PASS_CONTROL t13_clean rc=0"
    else
      note "UNEXPECTED_FAIL t13_clean rc=$rc log=$log"
      fail_count=$((fail_count + 1))
    fi
  else
    if [ "$rc" -ne 0 ] && grep -Fq -- "$pat" "$log"; then
      matched=$(grep -Fm1 -- "$pat" "$log" | tr -d '\r')
      note "PASS_INJECTION $mode rc=$rc matched=[$matched]"
    else
      note "UNEXPECTED_RESULT $mode rc=$rc pattern=[$pat] log=$log"
      fail_count=$((fail_count + 1))
    fi
  fi
done

# 5. T1 / T3 / T4 injections
note "--- t1 / t3 / t4 injections ---"
make_extract_input "$out/in_t1_drop" drop_last
expect_fail "t1_drop_record" "AssertionError" run_extract_in_docker "$out/in_t1_drop" test_extract.ExtractTest.test_t1_counts

make_extract_input "$out/in_t3_flip" byte_flip
expect_fail "t3_byte_flip" "AssertionError" run_extract_in_docker "$out/in_t3_flip" test_extract.ExtractTest.test_t3_deterministic

make_extract_input "$out/in_t4_imu" imu_stamp_back
expect_fail "t4_imu_stamp_back" "header stamp goes back (kind 1)" run_extract_in_docker "$out/in_t4_imu" test_extract.ExtractTest.test_t4_stamp_monotonic

make_extract_input "$out/in_t4_lidar" lidar_stamp_back
expect_fail "t4_lidar_stamp_back" "header stamp goes back (kind 3)" run_extract_in_docker "$out/in_t4_lidar" test_extract.ExtractTest.test_t4_stamp_monotonic

# 6. T11 injections
note "--- t11 injections ---"
mkdir -p "$out/t11_val" "$out/t11_missing"
python3 -B - "$clean_off/params.txt" "$out/t11_val/params.txt" <<'PY'
import sys
lines = open(sys.argv[1]).readlines()
out = []
changed = False
for line in lines:
    if line.startswith("p_pre->blind ") or line.startswith("p_pre->blind=") or line.startswith("p_pre->blind\t"):
        out.append("p_pre->blind 0.75\n" if " " in line else "p_pre->blind=0.75\n")
        changed = True
    else:
        out.append(line)
assert changed, "p_pre->blind not found in params.txt"
open(sys.argv[2], "w").writelines(out)
PY
expect_fail "t11_value_mismatch" "FAIL T11 avia-quick-shack" "$repo/tests/harness/run_t11.sh" avia-quick-shack "$out/t11_val"

python3 -B - "$clean_off/params.txt" "$out/t11_missing/params.txt" <<'PY'
import sys
lines = open(sys.argv[1]).readlines()
assert len(lines) == 56, f"expected 56 lines, got {len(lines)}"
open(sys.argv[2], "w").writelines(lines[:-1])
PY
expect_fail "t11_missing_key" "offline=55 expected=56" "$repo/tests/harness/run_t11.sh" avia-quick-shack "$out/t11_missing"

# 7. T10 injections (pose count, adjacent step > 10 m)
note "--- t10 injections ---"
mkdir -p "$out/t10_count" "$out/t10_jump"
python3 -B - "$clean_off" "$out/t10_count" <<'PY'
import os, sys
src, dst = sys.argv[1], sys.argv[2]
lines = open(os.path.join(src, "traj.tum")).readlines()
assert len(lines) == 487
open(os.path.join(dst, "traj.tum"), "w").writelines(lines[:-1])
raw = open(os.path.join(src, "odom.bin"), "rb").read()
rec_sz = 8 + 7 * 8 + 36 * 8  # 352
assert len(raw) == 487 * rec_sz
open(os.path.join(dst, "odom.bin"), "wb").write(raw[:-rec_sz])
PY
expect_fail "t10_pose_count" "pose count 486 outside [487, 487]" "$venv_py" -I "$repo/tests/harness/check_runs.py" t10 avia-quick-shack "$out/t10_count"

python3 -B - "$clean_off" "$out/t10_jump" <<'PY'
import os, shutil, sys
src, dst = sys.argv[1], sys.argv[2]
lines = open(os.path.join(src, "traj.tum")).readlines()
tok = lines[9].split()
assert len(tok) == 8
tok[1] = f"{float(tok[1]) + 15.0:.9f}"
lines[9] = " ".join(tok) + "\n"
open(os.path.join(dst, "traj.tum"), "w").writelines(lines)
shutil.copyfile(os.path.join(src, "odom.bin"), os.path.join(dst, "odom.bin"))
PY
expect_fail "t10_jump_gt_10m" "adjacent translation exceeds 10 m" "$venv_py" -I "$repo/tests/harness/check_runs.py" t10 avia-quick-shack "$out/t10_jump"

# 8. T12 injections (lidar / imu loop back count mismatch)
note "--- t12 injections ---"
mkdir -p "$out/t12_lidar" "$out/t12_imu"
cp "$clean_off/run.log" "$out/t12_lidar/run.log"
printf 'lidar loop back\n' >> "$out/t12_lidar/run.log"
expect_fail "t12_lidar_loop_back" "dropped counts differ" "$venv_py" -I "$repo/tests/harness/check_runs.py" t12 "$out/t12_lidar" "$baseline"

cp "$clean_off/run.log" "$out/t12_imu/run.log"
printf 'imu loop back\n' >> "$out/t12_imu/run.log"
expect_fail "t12_imu_loop_back" "dropped counts differ" "$venv_py" -I "$repo/tests/harness/check_runs.py" t12 "$out/t12_imu" "$baseline"

if [ "$fail_count" -eq 0 ]; then
  note "ALL HARNESS INJECTIONS PASSED"
  exit 0
else
  note "FAILED: $fail_count unexpected results"
  exit 1
fi
