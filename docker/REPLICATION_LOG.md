---
venue: ICRA
year: 2026
repo: TUM-PercInS__CFEAR-TR
url: https://github.com/TUM-PercInS/CFEAR-TR
commit: "712041b"
paper: "CFEAR-Teach-and-Repeat: Fast and Accurate Radar-only Localization"
languages: C++, Python
ros: ROS 2 Jazzy
upstream_docker: "Dockerfile no longer builds, December 2026 (unpinned pip packages now ask for NumPy 2 and cannot uninstall Debian's 1.26.4); prebuilt image maxhilger/cfear_tr_docker works unchanged"
replication_files: docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/demo/run_demo.sh, docker/demo/check_localization.py, docker/demo/fetch_boreas.py
base_image: ros:jazzy-perception
gpu_required: "no"
data: "downloaded: Boreas radar images, calibration and radar_poses.csv of 2020-11-26-13-58 and 2020-12-01-13-26 (3.03 GB, public S3 bucket, no account); for the mean also 2021-06-17-17-52, 2021-07-20-17-33 and 2021-10-22-11-36 (8.7 GB)"
demo: "teach pass on Boreas 2020-11-26, repeat pass on 2020-12-01 with the authors' scripts and configs, evaluation with pyboreas, RMSE against fixed limits"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/tum-percins__cfear-tr:demo . && docker run --rm -v <data>/boreas:/rosbags/boreas:ro osrr/tum-percins__cfear-tr:demo"
result: partial
result_detail: "mean RMSE of four training sequences (2020-12-01, 2021-06-17, 2021-07-20, 2021-10-22) in the map of 2020-11-26, all 17327 frames: lateral 0.051 m, longitudinal 0.080 m, heading 0.087 deg (paper, Table III, mean over the training sequences, list not given: 0.053/0.080/0.085); odometry of five sequences 0.40 % / 0.13 deg/100 m (Table II: 0.46 / 0.14); a subset of the 27 or 30 sequences that the paper probably averages; Table V has no public ground truth"
fixes: "Python packages pinned to the versions of the authors' image (their Dockerfile no longer builds; numpy<2 in its first pip3 install is enough); own HTTPS downloader instead of aws-cli; no change to code, configs or scripts"
image_size: 6.1 GB
build_minutes: 8
work_minutes: 115
date: "2026-12-23"
---

## Summary

CFEAR-TR localizes a car with one spinning radar: a teach pass builds a pose graph of oriented surface points, and a
repeat pass registers each scan to the nearest five map keyframes and the last three live keyframes together. The code,
configs and scripts run unchanged on the authors' prebuilt image. On the pair of the README (teach 2020-11-26, repeat
2020-12-01) the errors are 0.044 m lateral, 0.047 m longitudinal and 0.066 deg heading, and two complete runs agree to
0.1 mm. The paper gives only means over its training sequences, so three more of them were localized in the same map: the mean
of the four is 0.051 m, 0.080 m and 0.087 deg, against 0.053 m, 0.080 m and 0.085 deg in Table III. The result is **partial**:
these are four of the 27 or 30 sequences that the paper probably averages, and the test sequences of Table V have no public
ground truth.

## Repository

- `tbv_slam/`: `tbv_slam_online` (teach pass: odometry + TBV loop closure), `topometric_localization` (repeat pass),
  configs, scripts and the authors' Dockerfile.
- `cfear_radarodometry/`, `coral_alignment_quality/`, `place_recognition_radar/`, `radar_kitti_benchmark/`: odometry,
  alignment classifier, Scan Context, KITTI metrics.
- The shipped `boreas_localization.yaml` has the paper's final setting: `localization_window_size: 5` is s_m (map frames)
  and `submap_scan_size: 3` is s_l (live frames) (`FormatScans`, `odometrykeyframefuser.cpp`).
- One branch with two commits (the first one adds a single file, the second one the code), no issues (checked 2026-12-23).

## Steps

1. **Target.** Table V lists ten test sequences, but Boreas does not publish their ground truth: `applanix/` of
   2021-03-09 and 2020-12-04 holds only `dmi.csv` and `imu_raw.csv`, and none of the ten has `radar_poses.csv`. The
   programs need that file too (first pose, and the reader stops when the poses end). The usable reference is the training
   mean of Tables III/IV.
2. **Criterion**, written before the first run and not changed: in each of two complete runs lateral <= 0.070 m and
   heading <= 0.119 deg (worst rows of Table V), longitudinal <= 0.120 m (1.5 x training mean), with an estimate for
   every frame.
3. **Data.** Only `radar/*.png`, `calib/` and `radar_poses.csv` were taken (3.03 GB, 59 min at 0.86 MB/s with four
   connections). `boreas_sample_download.sh` was not run: it needs aws-cli and also takes 0.57 GB of other logs in `applanix/`.
   The Boreas changelog of 2026-12-18 corrects ground truth of 2021 sequences only; the two pose files used here
   date from 2023.
4. **Authors' Dockerfile**: fails at the first `pip3 install`:
   ```
   Attempting uninstall: numpy
     Found existing installation: numpy 1.26.4
   ERROR: Cannot uninstall numpy 1.26.4, RECORD file not found. Hint: The package was installed by debian.
   ```
   The packages are not pinned, and pip now takes versions that need NumPy 2. The image `maxhilger/cfear_tr_docker` was built
   from the same steps in May 2026, when this still worked. Tested later: `"numpy<2"` added to this first `pip3 install` is
   enough, the complete Dockerfile builds again (`--ignore-installed`, as in its second `pip3 install`, also works). In both
   images a map and a localization of 60 frames are bit-identical to those of `Dockerfile.demo`, and pyboreas gives the same
   errors for run A.
5. **Authors' image**: the colcon command of the README builds the five packages (8 min 46 s, two jobs, warnings only).
   `run_mapping.sh`, the odometry evaluation, `run_localization.sh` and the localization evaluation then ran unchanged
   (run A).
6. **Own image** `docker/Dockerfile.demo`: same content, Python packages pinned to the versions of the authors' image,
   workspace built in, non-root user. `run_demo.sh` calls the same scripts in a fresh container (run C, second complete
   run). After run C only the line that copies the logs to `OUT_DIR` was changed.
7. **Conventions checked**: pyboreas matches every estimate to the radar pose of the same time stamp and to the radar pose
   of the map node, and it reports errors in the vehicle frame (x lateral, y longitudinal). The program's own check, which
   uses other code and only the yaw of the ground truth, gives 0.0437 m and 0.0472 m.
8. **More training sequences**, for the mean (runs of 2026-12-23, evening). A second criterion (`criterion_mean.md`) was
   written before the first of these downloads and not changed; the first one stays as it is.
   - *What the paper averages.* Certain: Table II is "on all training sequences" and Table III "on Boreas training sequences",
     localized in the odometry map of 2020-11-26. No list is given. Inferred: the official split of pyboreas has 31 odometry
     training sequences, the same 31 as in `run_mapping_all.sh`, and 28 localization training sequences, so Table III is
     probably a mean over 27 or 30 sequences.
   - *Sequences.* `run_localization.sh` names five of them as "Test sequences with gt". Four were used, in the order of the
     script: 2020-12-01, 2021-06-17, 2021-07-20 (not in the official localization split, but in the lists of the authors) and
     2021-10-22. The fifth, 2021-11-23 (4.9 GB), was left out before any run because of our download limit of 10 GB. In
     Table V the longitudinal error grows with the time since the map, so it would probably raise our mean.
   - 2024-12-03 is also named there, "with doppler", but it is in no official split and in no `*_all.sh` list, and the
     alternating chirp sign for such data is commented out in `Compensate()` (`utils.cpp:20-22`). It was not run.
   - *Limits for the mean*: lateral 0.064 m (+20 %), longitudinal 0.100 m (+25 %), heading 0.102 deg (+20 %), all frames.
   - *Runs.* `run_localization.sh` and the configuration unmodified, in our image, with the existing map of run A.

## Result

Boreas 2020-12-01-13-26 (3848 frames, 7.95 km) in the map of 2020-11-26-13-58, RMSE:

| | lateral [m] | longitudinal [m] | heading [deg] |
| --- | --- | --- | --- |
| Paper, training mean, map from odometry (Table III "full") | 0.053 | 0.080 | 0.085 |
| Paper, range of the ten test sequences (Table V) | 0.043-0.070 | 0.050-0.182 | 0.072-0.119 |
| Run A, authors' image, map with loop closure | 0.0436 | 0.0471 | 0.0656 |
| Run C, own image, new map | 0.0435 | 0.0471 | 0.0655 |
| Run D, authors' image, map of run A without loop closure | 0.0434 | 0.0470 | 0.0645 |

Without registration, the matched map node is 2.51 m (RMS) and 2.76 deg away from the car, so the small errors come from the
method. The largest single errors are 0.30 m, 0.28 m and 0.46 deg.

### Mean over four training sequences

RMSE with pyboreas (lateral [m] / longitudinal [m] / heading [deg]), every frame has an estimate:

| Repeat sequence | frames | `full_graph.pgh` (shipped script) | `simple_graph.sgh` (map from odometry, as in Table III) |
| --- | --- | --- | --- |
| 2020-12-01-13-26 (runs A and D) | 3848 | 0.0436 / 0.0471 / 0.0656 | 0.0434 / 0.0470 / 0.0645 |
| 2021-06-17-17-52 | 4939 | 0.0536 / 0.0759 / 0.0877 | 0.0535 / 0.0758 / 0.0880 |
| 2021-07-20-17-33 | 4498 | 0.0493 / 0.0827 / 0.0809 | 0.0501 / 0.0838 / 0.0811 |
| 2021-10-22-11-36 | 4042 | 0.0588 / 0.1149 / 0.1133 | 0.0785 / 0.1153 / 0.1206 |
| **Mean of the four** | 17327 | **0.0513 / 0.0802 / 0.0869** | **0.0564 / 0.0805 / 0.0885** |
| Paper, Table III "full", training mean | | | 0.053 / 0.080 / 0.085 |

- The second criterion is met: PASS, also with the map without loop closure (secondary). That the means agree this well is
  partly chance, because the longitudinal error goes from 0.047 to 0.115 m between the sequences. The mean depends on which
  sequences are taken.
- The error grows with the time since the map, as in Table V.
- With the loop closure the mean lateral error is lower (0.051 against 0.056 m), as in Fig. 5. The difference comes almost only
  from 2021-10-22.
- All sequences were checked with a separate script, from the raw estimates and `radar_poses.csv`, without pyboreas. With the
  error of the benchmark (translation part of T_est T_gt^-1, ground truth reduced to 2D) it gives the same values to
  0.0001 m. With the position error at the car, the lateral error of 2021-07-20 is 0.052 m instead of 0.049 m and the other
  values change less.
- The largest single errors are 0.39 m lateral (2021-06-17), 0.42 m longitudinal and 2.2 deg (2021-10-22).
- The ground truth of 2021-10-22 was generated again by Boreas on 2026-12-18 (corrected velocities), after the paper.

### Odometry

pyboreas; the paper gives only means, Table II: 0.46 % and 0.14 deg/100 m on all training sequences.

| Sequence | translation [%] | rotation [deg/100 m] |
| --- | --- | --- |
| 2020-11-26 | 0.40 | 0.14 |
| 2020-12-01 | 0.39 | 0.16 |
| 2021-06-17 | 0.41 | 0.12 |
| 2021-07-20 | 0.36 | 0.14 |
| 2021-10-22 | 0.45 | 0.10 |
| **Mean of the five** | **0.40** | **0.13** |

The odometry of 2020-11-26 is bit-identical in three runs (A, B, C) and in both images. The loop closure runs in threads and
varies a little (1061 or 1062 accepted loops). It lowers the ATE of the map from 74 m to 2.7 m. The
localization error on this pair is the same with and without it (runs A and D); the paper reports a slightly lower lateral
error with it on average (Fig. 5).

Time per frame in localization: 72-76 ms on three shared cores of an i7-11700KF with load about 12, against 34 ms in the
paper on an i9-13980HX. This is only an indication; it is still about three times faster than the radar (4 Hz).

```
[demo] boreas-2020-12-01-13-26 in the map of boreas-2020-11-26-13-58, RMSE:
[demo]   lateral      0.0435 m   (limit 0.070, paper's training mean 0.053) ok
[demo]   longitudinal 0.0471 m   (limit 0.120, paper's training mean 0.080) ok
[demo]   heading      0.0655 deg (limit 0.119, paper's training mean 0.085) ok
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TUM-PercInS__CFEAR-TR.git
cd TUM-PercInS__CFEAR-TR
python3 docker/demo/fetch_boreas.py <data>/boreas        # 3.0 GB, can be restarted
docker build -f docker/Dockerfile.demo -t osrr/tum-percins__cfear-tr:demo .
docker run --rm -v <data>/boreas:/rosbags/boreas:ro osrr/tum-percins__cfear-tr:demo
```

About 13 minutes; 19 with `-e DEMO_ODOM=1`, which adds the odometry of the second sequence (run C used it).

## Limitations / notes

- Four localization sequences and five odometry sequences of the training set were run, not all of them, and none of Table V
  (ground truth not public). Six of the 31 training sequences were recorded in October and November 2021, the hardest ones for
  this map, and only one of them was run.
- The README says the code has changed since the paper; the ablations of Tables II-IV and Fig. 5 were not repeated, apart
  from the runs without loop closure.
- `tbv_slam_online` sometimes aborts at exit (`malloc_consolidate(): ...`), after all results are written: in one of our four
  complete mapping runs, and in 7 of about 130 runs with only 60 frames. A debugger shows the abort in the exit handlers after the
  end of `main`, while the thread of `loopclosure` is still running (it is never joined, nor are those of `PoseGraph`). With
  `rclcpp::shutdown()` and one second of waiting before the end of `main` there was no abort in 100 runs, against 4 in 100
  alternating runs without it. This suggests the threads, but it is not proof (Fisher test p = 0.12), so the cause is not
  confirmed.
- `run_localization.sh` uses `est_dir` and `gt_dir` without setting them, so the program reads "--gt_directory" as the output
  folder. In practice only the file `time_statistics.txt` is lost, and the same numbers are printed. The estimates are
  identical when both variables are exported by the user, and then the file is written (tested with 60 frames).
- The clone URL in the README has an underscore (`TUM_PercInS`) and gives 404; the right name is `TUM-PercInS`.
- `run_docker.sh` was not tested (it needs a display and expects the local tag `cfear_tr_docker`). RViz was not used.
- Every container ran with `--cpus=3`; builds used two jobs. The full download used an earlier version of
  `fetch_boreas.py`; the final one was tested on the second sequence with three images, the calibration and the poses
  missing, and completed it to an identical copy.
- The raw outputs of all runs and both criterion files are kept by us and can be shared on request.

## Reviewer note (2026-12-23)

- **Result changed from `success` to `partial`.** The run is complete and its errors are small, but no number of the paper was compared like for like: the paper gives only the mean over its training sequences (0.053 m / 0.080 m / 0.085 deg) and rows for test sequences without public ground truth. One sequence below the mean does not show that the mean is right. Running the other training sequences with public poses, which are listed in `run_localization.sh`, would allow a direct comparison with Tables II and III. (Done later the same day for three of them, see "Mean over four training sequences".)
- The errors were computed again from the raw estimates and `radar_poses.csv` with a separate script (full 3D rotations, no pyboreas): lateral 0.0436 m, longitudinal 0.0473 m and heading 0.066 deg for run A, the same to 0.0001 m for run C, all 3848 frames.
- The criterion file is older than the first run (18:56, first build finished at 19:00).
- `run_localization.sh` uses `est_dir` and `gt_dir` without setting them: seen in the source.
