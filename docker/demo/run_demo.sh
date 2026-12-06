#!/bin/bash
# Headless TMCL replication demo (see Dockerfile header / CLAUDE.md).
#  1. ncore GTest suites (NSensors, NMap, NMCL, NDL = CPU text spotting on data/text/test.jpg)
#  2. CPU text spotting + place recognition on the bundled images
#  3. ROS 1 smoke test: roscore on port 11528 + nmcl_ros nodes start
#  4. MCL vs MCL+Text benchmark on simulated sequences with the authors' NMCLEngine
# Env: NSEQ (10) PARTICLES ("300,1000") SEQ_SECONDS (200) SCENARIOS ("S D") SKIP_TESTS (0)
set -u
NSEQ=${NSEQ:-10}
PARTICLES=${PARTICLES:-300,1000}
SEQ_SECONDS=${SEQ_SECONDS:-200}
SCENARIOS=${SCENARIOS:-S D}
SKIP_TESTS=${SKIP_TESTS:-0}
BIN=/ws/tmcl/ncore/build/bin
OUT=${OUT:-/tmp/tmcl_results}
mkdir -p "$OUT"
fail=0

if [ "$SKIP_TESTS" != "1" ]; then
  echo "========== [demo] 1. ncore unit tests =========="
  for t in NSensorsUnitTests NMapUnitTests NMCLUnitTests NDLUnitTests; do
    # run from ncore/build, as the README says (test configs use ../data/... paths)
    (cd /ws/tmcl/ncore/build && "$BIN/$t" > "$OUT/$t.log" 2>&1); rc=$?
    grep -E "^\[ *(OK|FAILED|PASSED) *\]|tests? ran" "$OUT/$t.log" | sed 's/^/[demo]   /'
    echo "[demo] $t exit=$rc"; [ $rc -eq 0 ] || fail=1
  done

  echo "========== [demo] 2. CPU text spotting (DB_IC15_resnet18 + CRNN, OpenCV dnn) =========="
  "$BIN/TextRecoDemo" /ws/tmcl/ncore/data/text/textspotting.config \
      /ws/tmcl/ncore/data/text/test.jpg /ws/tmcl/ncore/data/text/lebron.jpg || fail=1

  echo "========== [demo] 3. ROS 1 smoke test (master on :11528) =========="
  source /opt/ros/noetic/setup.bash && source /ws/tmcl/ros1_ws/devel/setup.bash
  export ROS_MASTER_URI=http://localhost:11528
  roscore -p 11528 >/dev/null 2>&1 & RC=$!
  sleep 4
  timeout 40 rosrun nmcl_ros TextRecoNode TextRecoNode1 \
      _textSpottingConfig:=/ws/tmcl/ncore/data/text/textspotting.config _cameraImgTopic:=/camera1/color/image_raw \
      _textTopic:=/text _camID:=1 >"$OUT/textreco_node.log" 2>&1 & TR=$!
  sleep 5
  rosnode list 2>/dev/null | sed 's/^/[demo] ros node: /'
  timeout 30 rostopic echo -n 1 /text > "$OUT/text_topic.txt" 2>&1 & EC=$!
  sleep 2
  timeout 25 python3 /ws/tmcl/docker/demo/pub_image.py /ws/tmcl/ncore/data/text/test.jpg /camera1/color/image_raw 8 >/dev/null 2>&1 &
  wait $EC
  if grep -q "text:" "$OUT/text_topic.txt"; then
    echo "[demo] TextRecoNode published on /text:"; sed 's/^/[demo]   /' "$OUT/text_topic.txt" | head -20
  else
    echo "[demo] no TextArray received from TextRecoNode"; tail -5 "$OUT/textreco_node.log"; tail -3 "$OUT/text_topic.txt"; fail=1
  fi
  ls /ws/tmcl/ros1_ws/src/nmcl_ros/results/bin | sed 's/^/[demo] built ROS node: /'
  kill $TR 2>/dev/null; kill $RC 2>/dev/null; wait 2>/dev/null
fi

echo "========== [demo] 4. MCL vs MCL+Text (authors' NMCLEngine, simulated sequences) =========="
for sc in $SCENARIOS; do
  "$BIN/SynthTextMCL" --scenario "$sc" --nseq "$NSEQ" --particles "$PARTICLES" --seconds "$SEQ_SECONDS" --out "$OUT/" \
     | tee "$OUT/bench_$sc.log" || fail=1
done

# PASS: MCL+Text (300 particles) converges (paper definition) in >= 80 % of the sequences in
# every scenario, at least as often as plain MCL, and ends localized at least as often.
python3 - "$OUT" $SCENARIOS <<'EOF' || fail=1
import sys, glob
out = sys.argv[1]; ok = True
for sc in sys.argv[2:]:
    rows = {}
    for line in open(f"{out}/bench_{sc}.log"):
        if line.startswith("[summary-csv]"):
            f = line.split()[1].split(",")
            rows[f[1]] = (int(f[2]), int(f[3]), int(f[8]))
    t, m = rows.get("MCL+Text@300"), rows.get("MCL@300")
    if t is None or m is None:
        print(f"[demo] scenario {sc}: missing 300-particle results"); ok = False; continue
    good = t[0] >= 0.8 * t[1] and t[0] >= m[0] and t[2] >= m[2]
    print(f"[demo] scenario {sc} (N=300): converged MCL+Text {t[0]}/{t[1]} vs MCL {m[0]}/{m[1]}; localized at end MCL+Text {t[2]}/{t[1]} vs MCL {m[2]}/{m[1]} -> {'ok' if good else 'NOT ok'}")
    ok &= good
sys.exit(0 if ok else 1)
EOF
if [ $? -ne 0 ]; then fail=1; fi
[ $fail -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $fail
