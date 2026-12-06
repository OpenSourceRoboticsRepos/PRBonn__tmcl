---
venue: IROS
year: 2022
repo: PRBonn__tmcl
url: https://github.com/PRBonn/tmcl
commit: cce63cd
paper: Robust Onboard Localization in Changing Environments Exploiting Text Spotting
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/run_demo.sh, docker/demo/SynthTextMCL.cpp, docker/demo/TextRecoDemo.cpp, docker/demo/pub_image.py, docker/demo/CMakeLists.txt, docker/demo/cams/cam0-3.config
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (GMapping floor map, room segmentation, text likelihood maps, test images) + downloaded text-spotting ONNX models (README Google Drive links, ~110 MB); recorded sequences not public -> simulated sequences
demo: ncore GTests + CPU text spotting + ROS1 TextRecoNode smoke test + authors' NMCLEngine run with/without text cues on 2x10 simulated 200 s sequences (300/1000 particles)
run_command: docker build --progress=plain -t osrr/prbonn__tmcl:demo . && docker run --rm --name osrr_tmcl -e ROS_DOMAIN_ID=228 osrr/prbonn__tmcl:demo
result: partial
result_detail: "GTests 49/49 pass, CPU text spotting reads 'JAMES', ROS TextRecoNode publishes /text; simulated corridor (doors closed), 300 particles: MCL+Text converged 10/10, ATE 0.047 rad/0.42 m, ends localized 9/10 vs plain MCL 10/10 converged, ATE 0.94 rad/3.69 m, ends localized 3/10; authors' recorded data unavailable"
fixes: OpenCV 4.5.5 built from source (Noetic has 4.2); -Wl,--no-as-needed for test/node links (OpenCV listed before static libs); generated ncore/data/text/textspotting.config with model paths; tests run from ncore/build (relative config paths); vision_opencv cloned and patched to OpenCV 4.5; libNRDL.a symlink to libNDL.a; camera configs with missing k/t fields
image_size: 4.84 GB
build_minutes: 8
work_minutes: 40
date: "2026-12-06"
---

## Summary

TMCL is a 2D-LiDAR Monte Carlo localization (ROS-free C++ core `ncore` + ROS 1 wrappers)
that injects particles into a room's *text likelihood map* region whenever a camera reads
that room's number. The code builds and runs CPU-only in a ROS Noetic image (after building
OpenCV 4.5.5 and fixing link order). All 49 GTests pass, including the NDL text-spotting test
with the README's ONNX models on CPU. The ROS `TextRecoNode` publishes recognised text on
`/text`. The authors' YouBot recordings (`textgtmerged.pickle`, used by their harness
`ncore/nengine/tst/main.cpp`) and pre-computed detections were never published, so the paper's
tables cannot be re-run. Instead, the authors' `NMCLEngine` (the engine their offline harness uses) is
fed with simulated sequences on the bundled GMapping map. The simulated text detections come from the bundled text
likelihood maps. The paper's qualitative result holds in simulation: with 300 particles, text
cues keep the filter localized (corridor with closed doors: 9/10 sequences end localized vs 3/10
for plain MCL; ATE 0.42 m vs 3.69 m). Marked **partial** because the real data is not available.

## Repository

- `ncore/` (CMake, static libs): `nsensors`, `nmap` (GMap, FloorMap), `nmcl` (ReNMCL particle
  filter, BeamEnd likelihood field, MixedFSR motion, PlaceRecognition), `ndl` (TextSpotting:
  OpenCV-dnn DB detector + CRNN), `nengine` (NMCLEngine + DataFrameLoader through embedded
  Python; `tst/main.cpp` is the evaluation harness with hard-coded `/home/nuc20/...` paths).
- `ros1_ws/src/`: `nmcl_ros` (ConfigNMCLNode, ScanMergeNode, TextRecoNode), `nmcl_msgs`,
  Python `data_processing` / `evaluation` scripts.
- Bundled data: maps (`data/floor/GMap`, `Faro`, ...), room segmentations, `TextMaps/Room k.png`
  (B = detection likelihood, G = yaw), two test images. No sensor recordings and no
  pre-computed text detections. The README has no dataset link, and a web search found no
  released dataset.
- The README asks for 3 ONNX/text files on Google Drive. They are public and were downloaded without
  an account (crnn_cs.onnx 65 MB, DB_IC15_resnet18.onnx 49 MB, alphabet_94.txt).

## Steps

1. Read the README, the CMake files, `NMCLEngine`, `ReNMCL::Relocalize`, `BeamEnd` and the eval harness
   `nengine/tst/main.cpp`. The harness needs `/home/nuc20/data/MCL/<S|D1..D4>/textgtmerged.pickle`, which is not
   published. Got the paper text from arXiv 2203.12647 for the comparison numbers.
2. Wrote a `Dockerfile` based on `osrf/ros:noetic-desktop-full`. It builds OpenCV 4.5.5 from source
   (core, imgproc, imgcodecs, highgui, videoio, dnn, features2d, flann, calib3d; CPU only, -j3;
   about 6 min). It also downloads the models, builds ncore with `-DBUILD_TESTING=1`, and runs
   `catkin_make -j3` with `vision_opencv` cloned and patched to OpenCV 4.5 (as in
   `Docs/vision_opencv Issues.md`).
3. Build 1 failed linking the tests:
   `undefined reference to cv::dnn::dnn4_v20211220::TextDetectionModel_DB::...`, `cv::imshow`.
   The tests list `${OpenCV_LIBS}` before the static ncore libs, and Ubuntu's default
   `--as-needed` drops OpenCV. Fix: `-DCMAKE_EXE_LINKER_FLAGS=-Wl,--no-as-needed` for ncore and
   catkin. Also: added a symlink `libNRDL.a -> libNDL.a` (nmcl_ros links a library name that does not
   exist), and generated `ncore/data/text/textspotting.config`, which the NDL test needs and
   is not tracked. Build 2 succeeded, including all catkin nodes.
4. First run: `TestNMCLFactory.test2` failed with a JSON parse error because
   `data/floor/test/nmcl.config` uses the relative path `../data/floor/...`. Running the tests from
   `ncore/build`, as the README says, fixed it.
5. Wrote `docker/demo/SynthTextMCL.cpp`. It drives the authors' `NMCLEngine` the same way
   `main.cpp` does: Predict(odom pose), Correct(scan), TextMask(places, camID). It skips
   TextMask for the baseline (main.cpp's `text=false`) and uses the paper's Tab. I parameters
   (injection ratio 0.5, sigma 2, max range 15 m, MixedFSR, uniform init). The simulation works as follows:
   - **S scenario**, like the paper's S1-S10 corridor: the robot drives in the main corridor (room-segmentation label
     11). In the simulated world every room is walled off (doors closed), while the map has them open.
   - **D scenario**: the robot drives through the whole map, and 25 random unmapped boxes are placed off the path.
   - The LiDAR has 360 beams with sigma 3 cm and 3 % short returns. Odometry has noise and drift.
   - Text spotting runs at 5 Hz. "Room k" is reported when the true pose lies in room k's likelihood
     region and one of the 4 cameras faces the recorded direction (±30°), with probability equal to the
     likelihood. It never reports false positives.

   The `cam*.config` files in the repo lack the `k`/`t` fields that `Camera()` requires, so
   complete configs are in `docker/demo/cams/`.
6. Metrics follow the paper: the run has converged at the first time the estimate is within 0.5 m. It fails if
   that does not happen within 95 % of the sequence. ATE is measured after convergence. Two stricter numbers were added
   because the paper's convergence criterion is lenient (plain MCL often "converges" by passing near
   the truth and then diverges): the share of post-convergence steps within 0.5 m, and whether
   the run ends within 0.5 m.
7. The full default run took 1011 s wall (host load average 35 at start, 13 at end; other
   replications were running).

## Result

```
[demo]   [  PASSED  ] 14 tests.  NSensorsUnitTests exit=0
[demo]   [  PASSED  ] 17 tests.  NMapUnitTests exit=0
[demo]   [  PASSED  ] 17 tests.  NMCLUnitTests exit=0
[demo]   [       OK ] TextSpotting.test1 (649 ms)   NDLUnitTests exit=0
[textspot] /ws/tmcl/ncore/data/text/test.jpg: 2 words in 484.639 ms: 'Anney' 'JAMES'
[demo] TextRecoNode published on /text:  text: [Anney, JAMES]  id: 1
[demo] built ROS node: ConfigNMCLNode / ScanMergeNode / TextRecoNode

[summary] scenario S, 10 sequences x 200.0 s
[summary] method@N        success   mean t_conv[s]   mean ATE yaw[rad]/xy[m]   ms/correct   tracked<0.5m   final err<0.5m
[summary] MCL+Text@1000     10/10      26.7            0.087/0.251               15.2        97%          9/10
[summary] MCL+Text@300      10/10      18.1            0.047/0.422                4.7        87%          9/10
[summary] MCL@1000           8/10      52.7            1.719/5.001               15.4        17%          2/10
[summary] MCL@300           10/10      40.9            0.937/3.687                4.7        23%          3/10
[summary] scenario D, 10 sequences x 200.0 s
[summary] MCL+Text@1000     10/10      23.9            0.374/1.848               16.5        78%          10/10
[summary] MCL+Text@300       9/10      51.0            0.487/2.124                5.1        74%          9/10
[summary] MCL@1000          10/10      31.2            0.686/3.202               16.7        60%          7/10
[summary] MCL@300            9/10      63.8            0.936/4.070                5.0        47%          7/10
[demo] scenario S (N=300): converged MCL+Text 10/10 vs MCL 10/10; localized at end MCL+Text 9/10 vs MCL 3/10 -> ok
[demo] scenario D (N=300): converged MCL+Text 9/10 vs MCL 9/10; localized at end MCL+Text 9/10 vs MCL 7/10 -> ok
[demo] RESULT: PASS
```

**Comparison with the paper** (300 particles). These are qualitative comparisons only: the
sequences are simulated, not the recordings.

- **Paper, corridor scenario.** On the GMapping map (Tab. VI), MCL+Text converged in 10/10 runs,
  with ATE mostly about 0.06 rad / 0.2 m (worst 1.8 m). Plain MCL converged in 8/10 runs with ATE
  0.24-9.8 m.
- **Ours, corridor scenario (S).** MCL+Text converged in 10/10 runs, with ATE 0.047 rad / 0.42 m
  (median about 0.13 m). Plain MCL converged in 10/10 runs by the lenient criterion, but its ATE was 3.69 m and
  it ended localized in only 3/10 runs. Convergence times were 18 s vs 41 s (paper Tab. VIII: MCL+Text
  converges faster than MCL in most sequences).
- **Mostly static scenario (D).** The paper (Tab. VII) has MCL+Text ATE about 0.1-0.17 m in all 10
  runs. In our D scenario, text detections are sparse: there are only 10 signs, mostly in the corridor, and 2 sequences had none.
  The gain is therefore smaller: ATE 2.1 m vs 4.1 m, ending localized in 9/10 vs 7/10 runs.
- **Particle-count robustness (paper Fig. 7).** This is reproduced: MCL+Text is good at both 300 and 1000
  particles, and plain MCL is poor at both.
- **Runtime.** We measured 4.7 ms per correction (300 particles) and 15 ms (1000 particles) with 360 beams, on a
  loaded host. The paper's Tab. X reports 24-30 / 80-106 ms. These are not directly comparable,
  because the paper uses about 2000 merged beams on different CPUs.
- **Text spotting on CPU.** It takes about 300-480 ms per 640x480 frame on the loaded host. The paper reports 100-167 ms.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__tmcl.git
cd PRBonn__tmcl
docker build --progress=plain -t osrr/prbonn__tmcl:demo .            # ~8 min (OpenCV 6 min, -j3)
docker run --rm --name osrr_tmcl -e ROS_DOMAIN_ID=228 osrr/prbonn__tmcl:demo   # ~17 min
# quick: docker run --rm -e NSEQ=3 -e PARTICLES=300 -e SKIP_TESTS=1 osrr/prbonn__tmcl:demo
# results CSVs: add -v $PWD/out:/tmp/tmcl_results
```

Build logs: `/data/ecervera/replication_scratch/PRBonn__tmcl/build{1,2,3}.log`. Full run log:
`/data/ecervera/replication_scratch/PRBonn__tmcl/run_full.log`. Per-run CSVs are in
`/data/ecervera/replication_scratch/PRBonn__tmcl/run_full/`.

## Limitations / notes

- The paper's dataset (YouBot recordings S1-S10 and D1-D4 with AprilTag ground truth and text detections) is not
  public. The paper's numbers could not be reproduced on real data, hence **partial**.
- The simulated detections are idealised: no false positives and no OCR errors. The detection model is
  the authors' own text likelihood maps, which is somewhat circular because injection uses the
  same maps. The real CPU text spotter was run only on the bundled test images. It reads
  "JAMES" as the unit test expects. Those images contain no room signs, so there are no place matches.
- The closed-door change was simulated by walling off every room. Clutter boxes stand in for moved furniture.
- The AMCL baseline and the SM1/SM2 ablations were not run. The ROS `ConfigNMCLNode` pipeline was
  built but not run end to end, because there is no bag data. Only `TextRecoNode` was exercised through ROS,
  with roscore on port 11528.
- Everything ran CPU-only; there is no GPU path in the code (OpenCV dnn runs on CPU).
- No upstream files were modified. The patches (OpenCV link flags, vision_opencv CMake, missing
  config files, lib symlink) are applied inside the Docker build only.
