# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

CT-ICP (ICRA 2022, "CT-ICP: Real-time Elastic LiDAR Odometry with Loop Closure", Dellenbach, Deschaud,
Jacquet, Goulette): a pure LiDAR odometry. Each scan gets two poses (at its first and last point) and points
are interpolated between them, so the scan is deformed ("elastic") during a scan-to-map point-to-plane ICP
solved with Ceres. The map is a sparse voxel hash map. This `master` branch is the July 2022 rewrite with
`SlamCore` + ROS support. The README warns that it does not guarantee the article's numbers. Those come from
the tag `icra_2022` (70cea30), which this local clone does not have.

C++17, CMake >= 3.14. There is no CI. The Python binding (`src/binding`, `tests/test_binding.py`) is marked
broken in the README TODO. The ROS 1 wrapper is in `ros/`.

## Build (README)

```bash
mkdir .cmake-build-superbuild && cd .cmake-build-superbuild
cmake ../superbuild && cmake --build . --config Release      # Kitware Superbuild (gitlab, branch master): glog, Eigen 3.3.7,
                                                             # Ceres 2.0, yaml-cpp, gtest, tclap, robin-map, tinyply, nanoflann, colormap, cereal
cd .. && mkdir cmake-build-release && cd cmake-build-release
cmake .. -DCMAKE_BUILD_TYPE=Release                          # SUPERBUILD_INSTALL_DIR defaults to ../install
cmake --build . --target install --config Release            # -> install/CT_ICP/{bin/run_odometry,lib,test/all_tests}
```
Options: `-DWITH_VIZ3D=ON` (OpenGL GUI, also needed in the superbuild), `-DWITH_PYTHON_BINDING`, `-DWITH_GTSAM`.
`cmake/superbuild_utils.cmake` only `include()`s `${SUPERBUILD_INSTALL_DIR}/superbuild_import.cmake`, which
defines the imported targets.

## Run

`run_odometry -c <config.yaml>` (`command/cmd_run_odometry.cpp`, `command/odometry_runner.cpp`) runs the
odometry on the sequences in `dataset_options`. It writes `<output_dir>/<seq>.PLY` (poses) and, when ground
truth exists, `metrics.yaml` (KITTI metric: `MEAN_RPE` = relative translation error in %, APE, `Average(ms)`).
Example config: `config/odometry/driving_config.yaml` (the paper's driving profile, KITTI_raw seq 00).

Dataset layout (`src/ct_icp/dataset.cpp`) for KITTI / KITTI_raw / KITTI_360 / KITTI_CARLA:
`<root>/<seq>/frames/frame_%04d.ply` (PLY vertex with `x y z timestamp`; %05d for KITTI-360) and the ground truth
`<root>/<seq>/<seq>.txt` in KITTI format (camera frame, converted with hard-coded calibrations). Ground truth
pose i gets timestamp (i + 0.5) * 0.1 s, so the point timestamps of frame i should lie in [0.1 i, 0.1 (i+1)].
A `kitti_frame_filter` drops z < -5 m and applies the 0.205 deg intrinsic vertical correction. The number of frames
per sequence is hard-coded (`KITTI_SEQUENCES_SIZE`, e.g. 270 for seq 04). The authors' PLY datasets are on a
password-protected Nextcloud share (password in the README). NCLT reads `velodyne_hits.bin` directly.

## Architecture

- `src/SlamCore` (`include/SlamCore`): generic types (`Pose`, `SE3`, `PointCloud` over a `BufferCollection`
  with a schema), PLY I/O (tinyply + `PLYSchemaMapper`), trajectories, KITTI evaluation (`eval.cxx`), config helpers.
- `src/ct_icp`: `odometry.cpp` (frame pipeline: grid sampling, initialization, motion compensation mode,
  robust registration with retries, map update), `ct_icp.cpp` (the CT-ICP solver: CERES or GN; parametrizations
  `CONTINUOUS_TIME` / `SIMPLE`), `cost_function.cpp`, `map.cpp` + `neighborhood_strategy.cpp` (voxel hash maps),
  `motion_model.cpp`, `dataset.cpp`, `config.cpp` (YAML -> options).
- `test/unit`, `test/integration`, `test/regression`: gtest (`all_tests` is installed to `CT_ICP/test`).
- `ros/roscore` + `ros/catkin_ws/{ct_icp_odometry,slam_roscore}`: ROS 1 nodes (not built in Docker).

## Docker (replication)

Files added (untracked): `Dockerfile`, `docker/`, this `CLAUDE.md`.

```bash
docker build --progress=plain -t osrr/jedeschaud__ct_icp:demo .
docker run --rm --cpus=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo              # KITTI seq 04 demo
docker run --rm --cpus=3 osrr/jedeschaud__ct_icp:demo /ct_icp/docker/run_tests.sh  # gtest
```
- Base `ubuntu:20.04`. The Kitware Superbuild is cloned at a pinned commit (08e0fea, 2022-11-29) and built directly
  with the same options as `superbuild/CMakeLists.txt`. Its hard-coded `--parallel 6` is lowered to 3 so that the
  build runs at most 3 jobs. Installed into `/opt/ct_icp/install`. CT-ICP itself is built in `/ct_icp/cmake-build-release`.
- `docker/prepare_kitti04.sh`: downloads KITTI raw `2011_09_30_drive_0016_sync` (= odometry seq 04, 1.13 GB) and
  `data_odometry_poses.zip` from the public KITTI S3 mirror (no account needed). It reuses zips already in `<data>/dl`
  and writes `<data>/kitti_raw/04/{frames,04.txt}` with `docker/kitti_bin_to_ply.py`, which adds per-point timestamps
  from the azimuth, as the paper does for KITTI-raw.
- `docker/run_demo.sh`: renders `docker/kitti_raw_04.yaml.in` (driving_config with I/O and paths changed, ceres
  threads = `$THREADS`, default 1 as in the paper's single-thread timing), runs `run_odometry`, and checks
  `metrics.yaml` with `docker/check_metrics.py`, which prints `[demo] RESULT: PASS|FAIL` (RTE <= `$MAX_RTE`, default 1 %).
- `docker/eval_kitti_rte.py`: an independent devkit-style RTE computed from `<out>/KITTI_raw_04.PLY` and the ground truth
  (checks the repository's own metric). `docker/baseline_kiss_icp.sh`: optional KISS-ICP (pip, `python:3.10-slim`)
  run on the same scans, as a reference.
- A pip CMake 3.24 is installed for the CT-ICP configure step. With CMake 3.16, `cmake/external.cmake` fails on INTERFACE targets.
- Verified 2026-12-06 (host load 8-23 on 16 cores, `--cpus=3`): 57/57 gtest pass. Seq 04: RTE 0.413 %
  (paper KITTI-raw 0.43 %), 154 ms/scan with 1 ceres thread and 113 ms/scan with 3 (paper 65 ms).
- CPU only; no GPU code in the repository.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/jedeschaud__ct_icp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/jedeschaud__ct_icp:demo osrr/jedeschaud__ct_icp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
