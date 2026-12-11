---
venue: ICRA
year: 2022
repo: jedeschaud__ct_icp
url: https://github.com/jedeschaud/ct_icp
commit: d467813
paper: "CT-ICP: Real-time Elastic LiDAR Odometry with Loop Closure"
languages: C++ (CMake), Python (binding, unused)
ros: none (ROS 1 wrapper in ros/ not built)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/prepare_kitti04.sh, docker/kitti_bin_to_ply.py, docker/kitti_raw_04.yaml.in, docker/check_metrics.py, docker/eval_kitti_rte.py, docker/run_tests.sh, docker/baseline_kiss_icp.sh
base_image: ubuntu:20.04
gpu_required: "no"
data: downloaded KITTI raw 2011_09_30_drive_0016_sync (= KITTI odometry seq 04, 271 scans, 1.13 GB) + data_odometry_poses.zip (1.3 MB) from the public KITTI S3 mirror
demo: run_odometry (paper's driving profile) on KITTI seq 04 raw scans converted to the repo's PLY layout, checks the built-in KITTI RTE plus an independent devkit-style RTE; gtest unit tests
run_command: docker build --progress=plain -t osrr/jedeschaud__ct_icp:demo . && docker run --rm --cpus=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo
result: success
result_detail: "KITTI seq 04 (raw): RTE 0.413 % (independent re-eval 0.412 %) vs paper 0.43 % (KITTI-raw) / 0.39 % (corrected); 154 ms/scan 1 thread, 113 ms/scan 3 threads (paper 65 ms) at host load 8-23; gtest 57/57 passed; KISS-ICP reference 0.458 %"
fixes: Superbuild pinned to 08e0fea and built directly with --target install (interface libs tclap/colormap/tinyply are only installed by the install target); --parallel 6 lowered to 3; pip CMake 3.24 for CT-ICP (cmake/external.cmake get_target_property on INTERFACE targets fails with CMake 3.16); KITTI .bin to PLY frames converter with azimuth timestamps
image_size: 634 MB
build_minutes: 14
work_minutes: 35
date: "2026-12-06"
---

## Summary

CT-ICP builds in Docker (Ubuntu 20.04, Kitware Superbuild pinned) and runs headless on CPU. On KITTI odometry
sequence 04, using the raw un-motion-corrected scans (the paper's "KITTI-raw" setting), the repository's
`run_odometry` with the paper's driving profile reaches a KITTI relative translation error of **0.413 %**. The paper's
Table I gives 0.43 % (KITTI-raw seq 04) and 0.39 % (KITTI-corrected seq 04). An independent re-implementation of the
KITTI devkit metric gives 0.412 % on the saved trajectory. The run is deterministic: two runs gave identical
metrics. Runtime is 154 ms/scan with one Ceres thread and 113 ms/scan with three, against the paper's 65 ms
single-thread figure. The host was heavily loaded (load average 8-23 on 16 cores, container limited to 3 CPUs). All
57 gtest unit tests pass. As a reference that is not in the paper, KISS-ICP 1.3.0 on the same scans gives 0.458 % at 30 ms/scan.

## Repository

- `src/ct_icp` (odometry, CT-ICP Ceres solver, voxel-hash maps, datasets) and `src/SlamCore` (types, PLY I/O,
  KITTI evaluation). `command/` contains `run_odometry`, `test/` the gtest suites, and `ros/` a ROS 1 wrapper.
- Dependencies come from Kitware's "MappingResearchKEU Superbuild" (gitlab, `GIT_TAG master` in `superbuild/`):
  glog 0.5, Eigen 3.3.7, Ceres 2.0, yaml-cpp 0.6.3, gtest, tclap, robin-map, tinyply, nanoflann, colormap and cereal.
- This is the July 2022 `master` (d467813). The README says the article's results are tied to the tag `icra_2022`
  (70cea30, not in the local clone) and that this branch does not guarantee them.
- Datasets: the authors' repackaged PLY datasets are on a password-protected Nextcloud share (password published in
  the README). The share now redirects to a login on cloud.minesparis.psl.eu, so I used the public KITTI files instead.

## Steps

1. Read the README, CMake files, `dataset.cpp` (expected layout `<root>/<seq>/frames/frame_%04d.ply` with `x y z timestamp`,
   ground truth `<root>/<seq>/<seq>.txt`, GT timestamps (i+0.5)*0.1 s), `odometry_runner.cpp` (writes `metrics.yaml`
   with `MEAN_RPE` = KITTI RTE in %) and the paper (arXiv 2109.12979, Table I).
2. Data: KITTI odometry seq 04 == raw drive `2011_09_30_drive_0016_sync` frames 0-270. Downloaded from the public KITTI S3
   mirror (no account). The zips were hard-linked from another replication's scratch on this host. The download
   script (`docker/prepare_kitti04.sh`) is the same as the one used there. `docker/kitti_bin_to_ply.py` writes the PLY frames.
   Timestamps are estimated linearly from the azimuth, as the paper does for KITTI-raw: alpha = (pi - atan2(y,x)) / 2pi,
   t = 0.1 (i + alpha).
3. First build: I built the pinned Superbuild with the default target. CT-ICP's configure then failed:
   `Could not find a package configuration file provided by "tclap"`. The header-only dependencies (FetchContent) are
   only installed by the `install` target. Fix: `cmake --build ... --target install`, which is also what ct_icp's own
   `superbuild/CMakeLists.txt` does.
4. Second build: `CMake Error at cmake/external.cmake:13 (get_target_property): INTERFACE_LIBRARY targets may only have
   whitelisted properties. The property "IMPORTED_RELEASE_LOCATION" is not allowed.` CMake 3.16 (Ubuntu 20.04) rejects
   this; CMake 3.19 and later allow it. Fix: pip `cmake==3.24.3` in a layer after the Superbuild. Third build succeeded.
   Build time: apt 5.5 min (slow mirror), Superbuild 4-6 min, CT-ICP 2 min. Ceres was built with `--parallel 3`
   (the Superbuild's hard-coded `--parallel 6` was patched in the Docker layer). The external projects were built one at a time.
5. Tests: `all_tests` 57/57 passed. My first `run_tests.sh` used a relative path and reported a false FAIL; fixed.
6. Demo run 1: odometry OK. My `check_metrics.py` looked for key `04`, but the repo writes `KITTI_raw_04`; fixed. The
   `success`/`finished` fields are never set by `slam::kitti::EvaluatePoses` and stay false, so they are ignored.
7. Added `docker/eval_kitti_rte.py`, an independent devkit-style RTE. It interpolates the PLY trajectory at the GT
   timestamps and maps it to the camera frame with seq 04's `Tr`, which I checked against `calib.txt`. 0.412 % vs the repo's 0.413 %.
8. Extra runs:
   - With `THREADS=3` (ceres `ls_num_threads: 3`): same RTE, 113 ms/scan.
   - Exploratory ablation: `motion_compensation: CONSTANT_VELOCITY` + `parametrization: SIMPLE`, otherwise the same
     config, gave RTE 7.27 % (re-eval 6.82 %). This is much worse than the paper's ablation (KITTI-raw average 0.55 to
     0.79 %). It is probably not equivalent to the paper's setting on this rewritten branch, so I report it only as an observation.
   - KISS-ICP 1.3.0 (pip, `python:3.10-slim`, deskew on, `--cpus=3`) on the same scans: 0.458 %, 30 ms/scan.

## Result

```
[prepare] seq 04: 271 PLY frames, 271 GT poses
[demo] run_odometry on KITTI seq 04 (ceres threads: 1, CPUs visible: 16)
KITTI_raw_04:
  MAX_APE: 1.4194096336960198
  MEAN_APE: 0.92794401415890015
  MEAN_RPE: 0.41303312631996081
  ...
  Average(ms): 154.10666542592585
[demo] run_odometry exit code 0, wall time 46.5 s
[eval] independent devkit-style RTE: 0.412 % over 43 segments, 270 poses, length 392.0 m, mean ATE 0.93 m
[demo] seq 04: KITTI RTE 0.413 % (paper 0.43 %), mean APE 0.93 m, max APE 1.42 m, 154.1 ms/scan (paper 65 ms)
[demo] RESULT: PASS (threshold RTE <= 1.00 %)
```
uptime during this run: load average 8.06 at the start and 14.62 at the end (16 cores); the container was limited with `--cpus=3`.

| KITTI seq 04 | RTE % | ms/scan | notes |
|---|---|---|---|
| paper CT-ICP, KITTI-raw | 0.43 | 65 (1 thread) | Table I |
| paper CT-ICP, KITTI-corrected | 0.39 | 60 | Table I |
| this run, CT-ICP master, 1 thread | 0.413 (re-eval 0.412) | 154 | load 8-15 |
| this run, CT-ICP master, 3 threads | 0.413 | 113 | load 15-21 |
| paper baselines KITTI-raw seq 04: IMLS-SLAM / MULLS / pyLiDAR F2M | 0.51 / 0.57 / 0.45 | 1070 / 80 / 530 | Table I (not rerun) |
| KISS-ICP 1.3.0 (later method, reference only) | 0.458 | 30 (3 threads) | load ~22 |

Unit tests: `[==========] 57 tests from 33 test suites ran. [  PASSED  ] 57 tests. [tests] RESULT: PASS`

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jedeschaud__ct_icp.git
cd jedeschaud__ct_icp
docker build --progress=plain -t osrr/jedeschaud__ct_icp:demo .        # ~15 min, at most 3 compile jobs
docker run --rm --cpus=3 osrr/jedeschaud__ct_icp:demo /ct_icp/docker/run_tests.sh
# KITTI seq 04: downloads ~1.14 GB into <data>/dl (or pre-place the zips there), results in <data>/out
docker run --rm --cpus=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo
docker run --rm --cpus=3 -e THREADS=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo   # 3 ceres threads
# optional KISS-ICP reference on the same scans (also needs data_odometry_calib.zip, fetched automatically)
docker run --rm --cpus=3 -v <data>:/data -v $PWD/docker:/scripts:ro python:3.10-slim bash /scripts/baseline_kiss_icp.sh
```

## Limitations / notes

- I built `master` (d467813), not the `icra_2022` tag the README points to for exact paper numbers. On seq 04 the
  result still matches the paper (0.413 vs 0.43 %).
- Only one sequence (04, 271 scans, 392 m) was evaluated. It is the shortest KITTI sequence and fits the < 2 GB data
  limit. Other sequences need multi-GB raw drives (e.g. seq 00, 2011_10_03_drive_0027, ~18 GB).
- The scans are KITTI raw "sync" velodyne scans, which the paper treats as uncorrected ("KITTI-raw"). The paper's own
  repackaged PLY files could not be used because the Nextcloud share now requires a login. The timestamps here come
  from my own azimuth estimate, which follows the paper's description; the authors' exact timestamping may differ.
- Timing is about 2.4x slower than the paper's 65 ms. The host was heavily loaded and the CPU is shared, so this is not
  a like-for-like timing comparison. The repository reports registration time only.
- The CONSTANT_VELOCITY/SIMPLE ablation (7.3 %) does not reproduce the paper's ablation figure. It may not be the
  same configuration as the paper's on this branch; I did not investigate further.
- Not built: viz3d GUI, ROS 1 wrapper, Python binding (marked broken upstream), loop closure (the evaluation is pure odometry).
