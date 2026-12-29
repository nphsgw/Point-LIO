#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
input=${INPUT_DIR:-$HOME/data/slamrun-input}
out=$(mktemp -d "${TMPDIR:-/tmp}/pointlio-trace-tests.XXXXXX")
echo "cf90642183710ed725a3402296796eceec53088d77b362da2c38b2b1a404ac29  $input/avia-quick-shack.plin" | sha256sum -c - >&2

docker run --rm -e TRACE_TEST_DIR=/out -v "$repo":/ws/src/point_lio:ro -v "$input":/input:ro -v "$out":/out point-lio-noetic bash -c '
  set -eo pipefail
  . /opt/ros/noetic/setup.sh
  . /ws/devel/setup.sh
  cd /ws
  catkin_make trace_tests pointlio_offline trace_preprocess_dump pointlio_trace_replay --cmake-args -DCATKIN_WHITELIST_PACKAGES="" > /out/build.log 2>&1 || { tail -40 /out/build.log; exit 1; }
  mkdir /out/estimator-candidates
  ESTIMATOR_CANDIDATE_DIR=/out/estimator-candidates /ws/devel/lib/point_lio/trace_tests
  mkdir /out/estimator-repeat
  ESTIMATOR_CANDIDATE_DIR=/out/estimator-repeat /ws/devel/lib/point_lio/trace_tests \
    --gtest_filter="EstimatorImu.*:EstimatorLidar.*"
  repo=/ws/src/point_lio
  (cd "$repo/golden/estimator" && sha256sum -c SHA256SUMS)
  python3 -B "$repo/tests/trace/compare_estimator_components.py" "$repo/golden/estimator" /out/estimator-candidates
  python3 -B "$repo/tests/trace/compare_estimator_components.py" /out/estimator-candidates /out/estimator-repeat
  python3 -B "$repo/tests/trace/test_estimator_components.py" --artifacts /out/estimator-candidates
  python3 -B "$repo/tests/trace/make_trace_inputs.py" cut /input/avia-quick-shack.plin /out/synthetic.plin 15
  bin=/ws/devel/lib/point_lio/pointlio_offline
  config=$repo/eval/config/canonical/avia-quick-shack.yaml
  metadata=(--trace full /out/trace.bin --trace-commit aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa --trace-dirty 0
        --trace-build V0 --trace-compiler "g++ test" --trace-image sha256:bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb
        --trace-threads 1 --trace-cpu test)
  args=("${metadata[@]}" --trace-config-sha256 cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc
        --trace-input-sha256 dddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddd)
  config_sha=$(sha256sum "$config" | cut -d" " -f1)
  input_sha=$(sha256sum /out/synthetic.plin | cut -d" " -f1)
  # Change one setting at a time in copies. Trace-disabled execution continues
  # to use the original configuration checks; only traced runs reject these.
  for setting in space_down_sample imu_en use_imu_as_input lidar_type publish_odometry_without_downsample; do
    dir=/out/config-$setting;mkdir "$dir"
    python3 -B - "$config" "$dir/config.yaml" "$setting" <<"PYCONFIG"
import sys,re
from pathlib import Path
source,dest,key=sys.argv[1:]
value={"space_down_sample":"false","imu_en":"false","use_imu_as_input":"true","lidar_type":"2","publish_odometry_without_downsample":"true"}[key]
text,count=re.subn(r"(?m)^( *"+key+r":) .*",r"\g<1> "+value,Path(source).read_text())
assert count==1
Path(dest).write_text(text)
PYCONFIG
    config_args=("${args[@]}");config_args[2]=$dir/trace.bin
    set +e
    OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$dir/config.yaml" "$dir" "${config_args[@]}" > "$dir/run.log" 2>&1
    rc=$?
    set -e
    test "$rc" = 1 || { cat "$dir/run.log"; echo "FAIL: $setting exit=$rc, expected 1"; exit 1; }
    case $setting in
      space_down_sample) message="trace requires space_down_sample=true";;
      imu_en) message="trace requires imu_en=true";;
      use_imu_as_input) message="trace requires use_imu_as_input=false";;
      lidar_type) message="trace requires lidar_type=AVIA or OUST64";;
      publish_odometry_without_downsample) message="trace requires publish_odometry_without_downsample=false";;
    esac
    grep -Fq "$message" "$dir/run.log"
    python3 -B - "$dir/trace.bin" <<"PYUNFINISHED"
import sys,struct
sys.path.insert(0,"/ws/src/point_lio/tests/trace")
import trace_format as tf
with open(sys.argv[1],"rb") as f:
    tf.read_header(f)
    # Rejection occurs immediately after reading parameters, before records.
    assert f.read()==b"", "unsupported configuration wrote trace records or terminal"
PYUNFINISHED
    if [ "$setting" = space_down_sample ] || [ "$setting" = publish_odometry_without_downsample ]; then
      mkdir "$dir/off"
      OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$dir/config.yaml" "$dir/off" > "$dir/off/run.log" 2>&1
    fi
  done
  mkdir /out/off
  OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$config" /out/off --dump-params /out/off/params.txt > /out/off/run.log 2>&1
  /ws/devel/lib/point_lio/trace_preprocess_dump /out/synthetic.plin "$config" /out/preprocess.dump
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
    dir=/out/$name; mkdir "$dir"
    success=("${metadata[@]}" --trace-config-sha256 "$config_sha" --trace-input-sha256 "$input_sha")
    success[2]=$dir/trace.bin
    case $name in divergence-*) success[1]=divergence;; esac
    case $name in *no-thin|full-repeat) success+=(--trace-no-thin);; esac
    OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin "$config" "$dir" "${success[@]}" --dump-params "$dir/params.txt" > "$dir/run.log" 2>&1
  done
  for name in full-thin full-no-thin full-repeat divergence-thin divergence-no-thin; do
    for file in traj.tum odom.bin cloud.bin cloud_frames.txt params.txt; do cmp /out/off/$file /out/$name/$file; done
  done
  cmp /out/full-no-thin/trace.bin /out/full-repeat/trace.bin
  # The fourth synchronized frame (rec 64) is the first after map creation.
  python3 -B "$repo/tests/trace/make_trace_inputs.py" nonfinite /out/synthetic.plin /out/bl017.plin 64
  bl017_sha=$(sha256sum /out/bl017.plin | cut -d" " -f1)
  for mode in full divergence; do
    dir=/out/bl017-$mode; mkdir "$dir"
    stop=("${metadata[@]}" --trace-config-sha256 "$config_sha" --trace-input-sha256 "$bl017_sha")
    stop[1]=$mode; stop[2]=$dir/trace.bin
    set +e
    OMP_NUM_THREADS=1 "$bin" /out/bl017.plin "$config" "$dir" "${stop[@]}" --trace-no-thin > "$dir/run.log" 2>&1
    rc=$?
    set -e
    test "$rc" = 5 || { cat "$dir/run.log"; echo "FAIL: BL-017 $mode exit=$rc, expected 5"; exit 1; }
  done
  # Also empty rec 61, the S3b/S3c frame. With map insertion deferred beyond
  # this 15-scan input, rec 64 still runs S3c and neither cloud reaches iVox.
  python3 -B "$repo/tests/trace/make_trace_inputs.py" nonfinite /out/bl017.plin /out/bl017-initialization.plin 61
  init_config=/out/bl017-initialization.yaml
  sed -E "s/^init_map_size:[[:space:]]+[0-9]+$/init_map_size: 1000000/" "$config" > "$init_config"
  test "$(grep -Fxc "init_map_size: 1000000" "$init_config")" = 1
  init_config_sha=$(sha256sum "$init_config" | cut -d" " -f1)
  init_input_sha=$(sha256sum /out/bl017-initialization.plin | cut -d" " -f1)
  dir=/out/bl017-initialization; mkdir "$dir"
  success=("${metadata[@]}" --trace-config-sha256 "$init_config_sha" --trace-input-sha256 "$init_input_sha")
  success[2]=$dir/trace.bin
  OMP_NUM_THREADS=1 "$bin" /out/bl017-initialization.plin "$init_config" "$dir" "${success[@]}" --trace-no-thin > "$dir/run.log" 2>&1 ||
    { cat "$dir/run.log"; exit 1; }
  python3 -B - <<"PYMUTATE"
import sys,struct
from pathlib import Path
sys.path.insert(0,"/ws/src/point_lio/tests/trace")
import make_trace_inputs as m
records=[]
with open("/out/synthetic.plin","rb") as f:
    f.read(16)
    while True:
        h=f.read(24)
        if not h:break
        records.append(h[0]);f.read(struct.unpack_from("<I",h,20)[0])
lidar=[i for i,k in enumerate(records) if k!=1]
imu=next(i for i,k in enumerate(records) if k==1 and i>lidar[6])
Path("/out/imu-mutation-rec.txt").write_text(str(imu))
m.reverse("/out/synthetic.plin","/out/reverse-imu.plin",imu)
m.reverse("/out/reverse-imu.plin","/out/reverse-lidar.plin",lidar[8])
m.blind("/out/reverse-lidar.plin","/out/modified.plin",lidar[10])
for operation in ("drop-imu", "duplicate-imu", "stationary-imu", "fuzz-imu"):
    m.mutate("/out/synthetic.plin", f"/out/{operation}.plin", imu, operation, seed=73)
# Duplicate IMU messages after initialization. Equal timestamps must reach
# S4i but must not allocate S5/S6 calls (dt_cov == 0).
with open("/out/synthetic.plin","rb") as source,open("/out/repeated-imu.plin","wb") as dest:
    dest.write(source.read(16));lidars=0
    while True:
        h=source.read(24)
        if not h:break
        wire=h+source.read(struct.unpack_from("<I",h,20)[0]);dest.write(wire)
        if h[0]!=1:lidars+=1
        elif lidars>=6:dest.write(wire)
PYMUTATE
  for operation in drop-imu duplicate-imu stationary-imu fuzz-imu; do
    dir=/out/$operation; mkdir "$dir"
    changed_input="/out/$operation.plin"
    changed_sha=$(sha256sum "$changed_input" | cut -d" " -f1)
    success=("${metadata[@]}" --trace-config-sha256 "$config_sha" --trace-input-sha256 "$changed_sha")
    success[2]=$dir/trace.bin
    OMP_NUM_THREADS=1 "$bin" "$changed_input" "$config" "$dir" "${success[@]}" > "$dir/run.log" 2>&1
    python3 -B "$repo/tests/trace/trace_format.py" check "$dir/trace.bin" > "$dir/check.log"
    test -s "$dir/traj.tum"
    printf "PASS PLIN %s\n" "$operation"
  done
  mkdir /out/modified-off /out/modified-full
  OMP_NUM_THREADS=1 "$bin" /out/modified.plin "$config" /out/modified-off --dump-params /out/modified-off/params.txt > /out/modified-off/run.log 2>&1
  modified_sha=$(sha256sum /out/modified.plin | cut -d" " -f1)
  success=("${metadata[@]}" --trace-config-sha256 "$config_sha" --trace-input-sha256 "$modified_sha")
  success[2]=/out/modified-full/trace.bin
  OMP_NUM_THREADS=1 "$bin" /out/modified.plin "$config" /out/modified-full "${success[@]}" --trace-no-thin --dump-params /out/modified-full/params.txt > /out/modified-full/run.log 2>&1
  python3 -B "$repo/tests/trace/test_trace_replay.py" /ws/devel/lib/point_lio/pointlio_trace_replay /out "$config"
  /ws/devel/lib/point_lio/trace_preprocess_dump /out/modified.plin "$config" /out/modified.dump
  for file in traj.tum odom.bin cloud.bin cloud_frames.txt params.txt; do cmp /out/modified-off/$file /out/modified-full/$file; done
  repeated_sha=$(sha256sum /out/repeated-imu.plin | cut -d" " -f1)
  for name in repeated-off repeated-full repeated-divergence; do
    mkdir /out/$name
    success=()
    if [ "$name" != repeated-off ]; then
      success=("${metadata[@]}" --trace-config-sha256 "$config_sha" --trace-input-sha256 "$repeated_sha")
      success[2]=/out/$name/trace.bin;success+=(--trace-no-thin)
      if [ "$name" = repeated-divergence ]; then success[1]=divergence; fi
    fi
    OMP_NUM_THREADS=1 "$bin" /out/repeated-imu.plin "$config" /out/$name "${success[@]}" > /out/$name/run.log 2>&1
  done
  for name in repeated-full repeated-divergence; do
    for file in traj.tum odom.bin cloud.bin cloud_frames.txt; do cmp /out/repeated-off/$file /out/$name/$file; done
  done
  python3 -B "$repo/tests/trace/test_trace_replay_prediction.py" /ws/devel/lib/point_lio/pointlio_trace_replay /out "$config"
  # 初期地図が複数フレームにまたがる経路。正準設定そのものは変えない。
  python3 -B - "$config" /out/map20000.yaml <<"PYMAPCONFIG"
import re,sys
from pathlib import Path
text,count=re.subn(r"(?m)^init_map_size: .*", "init_map_size: 20000",Path(sys.argv[1]).read_text())
assert count==1
Path(sys.argv[2]).write_text(text)
PYMAPCONFIG
  mkdir /out/map20000-off /out/map20000-full
  OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin /out/map20000.yaml /out/map20000-off --dump-params /out/map20000-off/params.txt > /out/map20000-off/run.log 2>&1
  map_config_sha=$(sha256sum /out/map20000.yaml | cut -d" " -f1)
  success=("${metadata[@]}" --trace-config-sha256 "$map_config_sha" --trace-input-sha256 "$input_sha")
  success[2]=/out/map20000-full/trace.bin
  OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin /out/map20000.yaml /out/map20000-full "${success[@]}" --trace-no-thin --dump-params /out/map20000-full/params.txt > /out/map20000-full/run.log 2>&1
  python3 -B "$repo/tests/trace/test_trace_replay_frontend.py" /ws/devel/lib/point_lio/pointlio_trace_replay /out "$config"
  for file in traj.tum odom.bin cloud.bin cloud_frames.txt params.txt; do cmp /out/map20000-off/$file /out/map20000-full/$file; done
  # A coarse voxel size leaves at most four Avia octants: S8 must record
  # called=false without an OUT, while keeping all ordinary outputs identical.
  python3 -B - "$config" /out/coarse.yaml <<"PYCOARSE"
import re,sys
from pathlib import Path
text,count=re.subn(r"(?m)^filter_size_surf: .*", "filter_size_surf: 1000000",Path(sys.argv[1]).read_text())
assert count==1
Path(sys.argv[2]).write_text(text)
PYCOARSE
  coarse_sha=$(sha256sum /out/coarse.yaml | cut -d" " -f1)
  for name in coarse-off coarse-full coarse-divergence; do
    mkdir /out/$name;success=()
    if [ "$name" != coarse-off ]; then
      success=("${metadata[@]}" --trace-config-sha256 "$coarse_sha" --trace-input-sha256 "$input_sha" --trace-no-thin)
      success[2]=/out/$name/trace.bin
      if [ "$name" = coarse-divergence ]; then success[1]=divergence; fi
    fi
    OMP_NUM_THREADS=1 "$bin" /out/synthetic.plin /out/coarse.yaml /out/$name "${success[@]}" --dump-params /out/$name/params.txt > /out/$name/run.log 2>&1
  done
  for name in coarse-full coarse-divergence; do
    for file in traj.tum odom.bin cloud.bin cloud_frames.txt params.txt; do cmp /out/coarse-off/$file /out/$name/$file; done
  done
  python3 -B "$repo/tests/trace/test_trace_replay_mapping.py" /ws/devel/lib/point_lio/pointlio_trace_replay /out "$config"
  # Preserve the tested binary for reproducible full-data checks without a rebuild.
  cp "$bin" /out/pointlio_offline
  args[2]=/dev/full
  set +e
  OMP_NUM_THREADS=1 "$bin" /missing /missing /out "${args[@]}"
  rc=$?
  set -e
  test "$rc" = 3
  test ! -e /out/trace.bin
'

# The standalone suite must assemble exactly the tests that need no C++ output.
python3 -B "$repo/tests/trace/test_trace_format.py" --expect-tests 90 > "$out/python-standalone.log" 2>&1 || { cat "$out/python-standalone.log"; exit 1; }
# Explicitly requested, missing fixture directories/files must fail rather than skip.
mkdir "$out/empty-fixtures"
for fixtures in "$out/missing-fixtures" "$out/empty-fixtures"; do
  set +e
  python3 -B "$repo/tests/trace/test_trace_format.py" --fixtures "$fixtures" --expect-tests 97 > "$out/missing-fixtures.log" 2>&1
  rc=$?
  set -e
  test "$rc" = 1
 done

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
for name in full-thin full-no-thin full-repeat; do
  python3 -B "$repo/tests/trace/check_trace_sources.py" "$out/$name/trace.bin" "$out/synthetic.plin" "$out/$name/run.log" "$out/preprocess.dump" "$out/$name/cloud_frames.txt" "$repo/eval/config/canonical/avia-quick-shack.yaml"
done
python3 -B "$repo/tests/trace/check_trace_sources.py" "$out/modified-full/trace.bin" "$out/modified.plin" "$out/modified-full/run.log" "$out/modified.dump" "$out/modified-full/cloud_frames.txt" "$repo/eval/config/canonical/avia-quick-shack.yaml"
python3 -B "$repo/tests/trace/trace_format.py" check "$out/map20000-full/trace.bin"
python3 -B "$repo/tests/trace/check_trace_sources.py" "$out/map20000-full/trace.bin" "$out/synthetic.plin" "$out/map20000-full/run.log" "$out/preprocess.dump" "$out/map20000-full/cloud_frames.txt" "$out/map20000.yaml"
python3 -B - "$out/map20000-full/trace.bin" "$repo" <<'PYMAPCOUNTS'
import sys
sys.path.insert(0,sys.argv[2]+"/tests/trace")
import test_trace_format as tests
import trace_format as tf
outcomes=[];n=None
for s,k,f,g,p in tests.read_stages(sys.argv[1]):
    if (s,k)==(7,1):n=tf.decode_payload(s,k,p)['n']
    elif (s,k)==(7,2):outcomes.append(tf.decode_payload(s,k,p,n)['created'])
assert len(outcomes)>=2,outcomes
assert outcomes==[False]*(len(outcomes)-1)+[True],outcomes
print('map20000 S3c:',len(outcomes),'created:',outcomes)
PYMAPCOUNTS
python3 -B - "$out/modified-full/trace.bin" "$repo" <<'PYCOUNTS'
import sys,struct
sys.path.insert(0,sys.argv[2]+"/tests/trace")
import trace_format as tf
counts={}
with open(sys.argv[1],"rb") as f:
    tf.read_header(f)
    while True:
        stage,kind,call,frame,grp,n=struct.unpack("<BBIIII",tf.exact(f,18));p=tf.exact(f,n)
        if stage==255:break
        if stage==1:
            d=tf.decode_payload(stage,kind,p);key=(d["type"],d["result"]);counts[key]=counts.get(key,0)+1
assert counts.get((0,1))==1 and counts.get((1,1))==1 and counts.get((1,2))==1,counts
PYCOUNTS
python3 -B "$repo/tests/trace/test_trace_format.py" --fixtures "$out" --expect-tests 97
python3 -B "$repo/tests/trace/test_compare_j1.py"
python3 -B "$repo/tests/trace/test_compare_j1.py" --trace "$out/full-thin/trace.bin"
python3 -B "$repo/tests/trace/test_j2_injections.py"
python3 -B "$repo/tests/trace/test_compare_j3_j4.py"
python3 -B "$repo/tests/trace/test_trace_step9.py"
python3 -B "$repo/tests/trace/test_trace_step9.py" --integration "$out" \
  --config "$repo/eval/config/canonical/avia-quick-shack.yaml" --lidar-rec 64
echo "trace tests: $out"
