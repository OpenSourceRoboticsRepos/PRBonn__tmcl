# CLAUDE.md

## What this is

TMCL ("300 Sparticles"): code for *Robust Onboard Localization in Changing Environments
Exploiting Text Spotting* (Zimmerman et al., IROS 2022, PRBonn). A 2D-LiDAR Monte Carlo
localization (MCL) for an omnidirectional YouBot, extended with text spotting: when a camera
reads a known room number ("Room 7"), 50 % of the particles (lowest weights) are replaced by
particles sampled in the bounding box of that room's *text likelihood map*, with the yaw at
which the sign is visible. Baseline = the same MCL without text (and AMCL).

## Layout

- `ncore/` - ROS-free C++ core (static libs, CMake, GTest)
  - `nsensors` (Lidar2D, Camera, OptiTrack, Utils), `nmap` (GMap occupancy map, FloorMap with
    room segmentation + boost-serialized `editor.xml`), `nmcl` (ReNMCL particle filter,
    BeamEnd likelihood-field sensor model, FSR/MixedFSR motion models, resampling,
    PlaceRecognition string matcher, NMCLFactory from a JSON `nmcl.config`), `ndl`
    (TextSpotting: OpenCV-dnn DB text detector + CRNN recognizer), `nengine` (NMCLEngine:
    Predict(odom pose)/Correct(scan)/TextMask(places, camID); DataFrameLoader reads the
    authors' pandas pickles through embedded Python; `tst/main.cpp` is their offline
    evaluation harness, with hard-coded `/home/nuc20/...` paths).
  - `data/floor/GMap|Faro|...` - maps, room segmentations, `TextMaps/Room k.png` (B = text
    detection likelihood, G = viewing yaw, R = mask), `editor.xml` (room names).
- `ros1_ws/src/` - catkin: `nmcl_ros` (ConfigNMCLNode, ScanMergeNode, TextRecoNode),
  `nmcl_msgs` (TextArray, ...), `data_processing` and `evaluation` (Python scripts for the
  authors' bag/pickle processing and plots).

## Build (native, as in README)

Needs ROS Noetic, **OpenCV 4.5** (cv::dnn::TextDetectionModel_DB; Noetic ships 4.2), Eigen,
Boost, nlohmann-json, GTest. `cd ncore && cmake -B build -DBUILD_TESTING=1 && make -C build`,
then `catkin_make` in `ros1_ws` with vision_opencv rebuilt against OpenCV 4.5.
Gotchas: nmcl_ros links `libNRDL.a` but ncore builds `libNDL.a` (symlink); the NDL test needs
`ncore/data/text/textspotting.config` (not tracked); the camera configs in
`nmcl_ros/config/cam*.config` lack the `k`/`t` fields that `Camera(jsonPath)` requires; the
models (crnn_cs.onnx, alphabet_94.txt, DB_IC15_resnet18.onnx) are on Google Drive (README).

## Docker (replication)

- `Dockerfile` (root): `osrf/ros:noetic-desktop-full` + OpenCV 4.5.5 from source (CPU, minimal
  modules) + models + ncore (+tests) + catkin ws (vision_opencv patched to 4.5) + demo.
- `docker/demo/run_demo.sh` (default CMD): ncore GTests, CPU text spotting
  (`TextRecoDemo`), ROS1 smoke test (roscore on port 11528, TextRecoNode fed with
  `test.jpg`, /text echoed), then `SynthTextMCL` for scenarios S and D, prints
  `[demo] RESULT: PASS|FAIL`.
- `docker/demo/SynthTextMCL.cpp`: the recorded sequences were never released, so it simulates
  sequences on the GMap floor map (S: corridor with every door closed in the world but open
  in the map; D: whole map with unmapped clutter), ray-casts a 360-beam LiDAR, noisy
  odometry, and generates text detections from the authors' text likelihood maps; then runs
  the authors' `NMCLEngine` with and without `TextMask` (300 / 1000 particles, paper's
  parameters) and reports success (within 0.5 m before 95 % of the sequence), convergence
  time and ATE after convergence, like the paper's tables.
- `docker/demo/cams/cam*.config`: complete camera configs (yaw 0, -90, 180, +90 deg).

```
docker build --progress=plain -t osrr/prbonn__tmcl:demo .
docker run --rm --name osrr_tmcl -e ROS_DOMAIN_ID=228 osrr/prbonn__tmcl:demo
docker run --rm -e NSEQ=3 -e PARTICLES=300 -e SKIP_TESTS=1 osrr/prbonn__tmcl:demo   # quick
```
