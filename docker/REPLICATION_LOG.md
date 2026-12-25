---
venue: IROS
year: 2025
repo: PRBonn__kiss-slam
url: https://github.com/PRBonn/kiss-slam
commit: 3d4d1fa
paper: "KISS-SLAM: A Simple, Robust, and Accurate 3D LiDAR SLAM System With Enhanced Generalization Capabilities"
languages: Python, C++
ros: none
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/fetch_data.py, docker/run_demo.sh, docker/evaluate.py
base_image: ubuntu:22.04
gpu_required: "no"
data: "downloaded NCLT 2012-01-08: all 28127 LiDAR scans of the complete sequence (last 7.5 GB of the 18.3 GB archive) and its ground truth (0.1 GB)"
demo: "KISS-SLAM and KISS-ICP alone, with default configuration, on the complete NCLT 2012-01-08 sequence (6.5 km), scored against Table I of the paper, with the KITTI function of KISS-ICP and with the evo settings that the authors posted in issue #50"
run_command: docker build -t osrr/prbonn__kiss-slam:demo . && python3 docker/fetch_data.py <data> && docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/prbonn__kiss-slam:demo
result: partial
result_detail: "NCLT 2012-01-08, two complete runs on two computers: ATE 3.02 m both times (paper 3.00), KISS-ICP alone 4.23 m, 10 and 11 loop closures; relative error with the evo settings the authors posted in issue #50: 0.563 % (paper 0.61); with the KITTI function that the repo prints, our criterion, 1.367 and 1.363 % (limit 0.7625), not met. 1 sequence of 5 datasets; no other SLAM systems, no 2D localisation"
fixes: "scikit-build-core pinned to 0.11.5 (1.x refuses cmake.minimum-version); KISS-ICP 1.2.3 and MapClosures 2.0.2 pinned to the time of the IROS25 tag; only the scans fetched, by decompressing the .tar.gz from the middle"
image_size: 3 GB
build_minutes: 6
work_minutes: 103
date: "2026-12-23"
---

## Summary

KISS-SLAM is a LiDAR-only SLAM system: KISS-ICP odometry, local maps, loop detection with MapClosures and a pose graph. The paper runs it with one configuration on five datasets.

It ran on the complete NCLT sequence 2012-01-08, the only one in Table I. **The absolute error agrees with the paper: 3.02 m against 3.00 m.** Loop closing works: 10 closures were accepted, and KISS-ICP alone has 4.23 m.

**The relative error does not agree with the metric I had chosen:** 1.367 % against 0.61 %. That metric is the KITTI function that the repository prints. The criterion was fixed before the first build, so it stays not met and the result is `partial`.

**The reason is the metric, and the authors have published theirs.** In issue #50 of the repository they show the evaluation code of the paper: `point_distance_error_ratio` of evo, not the KITTI function. With exactly those settings, a second complete run on another computer gives 0.563 % (paper: 0.61 %). This was found after the first run, so it is reported as information next to the unchanged criterion. See the reviewer note.

## Repository

- `kiss_slam/slam.py`: the method. A new local map starts 100 m (straight line) from the origin of the current one; only then is a loop searched. `kiss_slam/loop_closer.py`: MapClosures candidate, ICP with Open3D, 40 % overlap test. `kiss_slam/kiss_slam_pybind/`: voxel map, g2o and occupancy grid in C++.
- `kiss_slam_pipeline` reads the datasets with the loaders of KISS-ICP and prints the KISS-ICP metrics.
- The tag `IROS25` marks the code of the paper. The commit used here differs from it only in the occupancy mapper, its call in `pipeline.py` and the documentation, so the poses come from the paper's code.
- No Docker files, tests, data or evo evaluation upstream.

## Steps

1. **Target.** What I found about the data of the paper:

   | table | dataset | access |
   |---|---|---|
   | I | NCLT 2012-01-08 | open; LiDAR archive 18.3 GB, of which **7.5 GB** are needed |
   | II, III | MulRan, HeLiPR | request form |
   | IV | Apollo SouthBay | download not checked |
   | V | Newer College 2020 01-short | open; LiDAR 18.9 GB, not downloaded because of its size |
   | V | Newer College 2021 | open, 6 to 16 GB per bag set; small sites, where the 100 m local map would probably never end, so no loop search (not tested) |

   NCLT 2012-01-08 is complete, 6.5 km long, revisits many places, and has its own row in the paper.
2. **Pass criterion, written before the first build, unchanged.** Every run: a pose for each scan; ATE (evo, rigid alignment) at most 1.25 times the paper (3.75 m); relative translation error (KITTI, KISS-ICP function) at most 1.25 times the paper (0.7625 %); at least one accepted loop closure; ATE lower than KISS-ICP alone. The last point is an extra check: the paper compares with KISS-ICP only on MulRan.
3. **Data.** The archive is a `.tar.gz` with 17.5 GB of raw packets first and the scans after them. `docker/fetch_data.py` downloads only the end and starts decompressing in the middle.
   - It decodes twice with different guesses for the unknown history and uses only what follows the last difference, 3 kB before the first scan.
   - It checks each tar header and the total size in the gzip trailer. The size check failed twice at first: my script lost the first scan, and then my size formula was wrong by one header. Both are fixed. The CRC of the archive cannot be checked this way.
   - Result: 28127 complete scans. The authors' loader uses the 27903 that lie inside the ground truth.
4. **Build.** The first build failed: `ERROR: Use cmake.version instead of cmake.minimum-version with scikit-build-core >= 0.8`. Fixed by pinning the build tools. Without pins, pip would also take KISS-ICP 1.3 and MapClosures 2.2, both newer than the paper.
5. **Evaluator check.** Ground truth against itself gives zeros, also after a rigid motion; a 2 % scale error gives 4.37 m and 0.93 %.
6. **Runs.** Two attempts were stopped by hand after about 2400 scans, because the machine was overloaded (load 23 and 17) and a run would have taken hours. A test of the whole script on the first 1200 scans worked. Then came **one complete run**, with 8 CPUs allowed but shared with other jobs. There was no second one, because a run was too long for the present load.
7. **Repeatability.** After the complete run I ran the first 1200 scans again with both programs. The KISS-ICP poses differ from the complete run by at most 2e-13 m. Those of KISS-SLAM differ by up to 5 cm; the complete run also moves the early poses when it optimises the graph, so this does not measure repeatability. Loop closing was not repeated.
8. **Analysis of the relative error**, on the saved poses. See below.

**Time:** 103 minutes of work, without the pause during the complete run.

## Result

First complete run, output of the demo as it was then (it now prints each criterion, see the reviewer note):

```
[demo] kiss_slam: load average at start 1.75 5.84 8.61
[demo] kiss_slam: 3068 s, load average at end 13.62 13.13 13.02
[demo] kiss_icp: load average at start 12.77 12.96 12.97
[demo] kiss_icp: 4088 s, load average at end 21.25 17.01 17.06
[demo] paper, Table I, NCLT 2012-01-08: ATE 3.00 m, relative 0.61 %
[demo] KISS-SLAM: 27903 poses for 27903 scans, 6500 m
[demo] KISS-SLAM: ATE 3.02 m, relative 1.367 %
[demo] KISS-SLAM: extra: rotation 0.974 deg/100m, relative with evo 1.280 %, ATE of the KISS-ICP function 3.02 m
[demo] KISS-ICP: 27903 poses for 27903 scans, 6500 m
[demo] KISS-ICP: ATE 4.23 m, relative 1.371 %
[demo] KISS-ICP: extra: rotation 0.953 deg/100m, relative with evo 1.265 %, ATE of the KISS-ICP function 4.23 m
[demo] loop closures: 10 accepted, 7 rejected by the overlap test
[demo] limits: ATE 3.75 m, relative 0.7625 %, at least one closure, ATE lower than KISS-ICP
[demo] RESULT: FAIL
```

| NCLT 2012-01-08 | paper, Table I | KISS-SLAM | KISS-ICP alone | limit | |
|---|---|---|---|---|---|
| ATE (m) | 3.00 | 3.02 | 4.23 | 3.75 | met |
| relative translation, KITTI function of KISS-ICP (%) | 0.61 | 1.367 | 1.371 | 0.7625 | **not met** |
| accepted loop closures | not given | 10 | - | 1 | met |
| ATE lower than KISS-ICP | not given | yes | - | yes | met |

Average time per scan: 108 ms for KISS-SLAM and 145 ms for KISS-ICP, on a shared i7-7700T. KISS-SLAM contains KISS-ICP, so the order only shows the changing load. NCLT has 200 ms between scans.

### Why is the relative error twice the paper's?

**All of this was computed after seeing the result. None of it is part of the criterion.** It was written before issue #50 was read; the reviewer note gives the confirmed answer. Mean errors in %, on the same poses, over segments of 100 to 800 m unless stated:

| definition or change | KISS-SLAM | KISS-ICP |
|---|---|---|
| KISS-ICP function (criterion) | 1.367 | 1.371 |
| the same, a segment from every scan instead of every 10th | 1.380 | - |
| the same, only segments that start in motion | 1.339 | - |
| the same, ground truth 0.05 s later (best shift) | 1.311 | 1.314 |
| the same, constant rotation between the two frames removed (0.7, 0.8, 0.8 deg) | 1.187 | 1.185 |
| both of the last two (shift 0.075 s) | 1.117 | 1.112 |
| horizontal part only | 1.020 | 1.016 |
| displacements compared in the world frame, orientations unused | 0.845 | 1.043 |
| evo, `translation_part`, all pairs | 1.280 | 1.265 |
| evo, `translation_part`, 100 m, consecutive pairs | 2.024 | - |
| **evo, `point_distance_error_ratio`, all pairs** | **0.604** | **0.580** |

What this shows:

- Noise at the ends of the segments, a time offset and a small rotation between the frames explain only a part. The corrections were fitted to this result, and still leave 1.12 %.
- `point_distance_error_ratio` compares only the length of the straight line between the two ends of a segment, in percent of that length. It ignores direction and orientation. It matches the paper to 0.01.
- The match alone is weak evidence, because I tried many definitions, and this metric with other settings gives values from 0.29 to 0.72 for segments of 100 m or more.
- **Table V gives independent evidence.** It lists MULLS on 02-long with an ATE of 8.47 m and a relative error of 4633.62 %. A KITTI error cannot reach that: with this ATE, the error of a segment is limited to roughly twice its length, about 200 %. A ratio can, because its denominator goes to zero when the path returns to its starting point.
- The paper says that both metrics come from evo, which has no KITTI metric of its own, and does not name the function or the settings. The authors name them in issue #50.
- **Against this explanation:** the text and the captions of the paper's tables call it the "relative KITTI odometry metric". The straight-line ratio is not that metric. Issue #50 settles this: the ratio was used.
- Review: an independent script (own alignment and segment code, one start in ten) on the saved poses gives an ATE of 3.015 m and 4.232 m, and a ratio of 0.608 % and 0.587 %.

So the KITTI function of the repository is probably not the metric of the tables. (Confirmed afterwards by issue #50.)

With either metric, loop closing does not improve the relative error here; its gain is in the ATE. Table II of the paper shows the same for KISS-ICP on MulRan (for example 0.31 % against 0.34 % on KAIST).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/PRBonn__kiss-slam.git
cd PRBonn__kiss-slam
docker build -t osrr/prbonn__kiss-slam:demo .
python3 docker/fetch_data.py <data>       # 7.6 GB; needs about 25 GB of disk while it runs; can be resumed
mkdir -p <out>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/prbonn__kiss-slam:demo
```

`<data>` and `<out>` are absolute paths. The run takes about two hours. It prints each criterion; the one on the relative error with the KITTI function is not met. The exit code is 0 when all the others are met; `-e STRICT=1` asks for all of them. `<out>` gets the logs, `result.txt`, and in `slam/` and `icp/` the poses, the graph, the local maps and a plot with the closures.

To score saved poses again: add `python3 /opt/kiss-slam/docker/evaluate.py /out 2012-01-08` to the `docker run` command.

## Limitations / notes

- One of the paper's sequences was run, twice. The other datasets, the other SLAM systems and the localisation experiment with the 2D map (Table VII, own robot data) were not.
- `docker/evaluate.py` changed after the first run: more output lines, and an exit code that leaves out the criterion on the relative error (see the reviewer note). The limits did not change.
- `docker/fetch_data.py` was tested from zero on the second computer: 7.6 GB, 28127 scans, size check passed.
- Run times were measured on a shared machine and say little about the paper's claim of running faster than the sensor.
- The option `--refuse-scans` (occupancy grids) does not work with the pinned versions, see the reviewer note.
- The NCLT loader gives no time stamps inside a scan, so the scans are not deskewed.

## Reviewer note (2026-12-24)

The build, the download from zero and the complete demo were repeated on a second computer (3 CPUs of a shared i7-11700KF, no GPU).

**The metric of the paper.** In issue #50 an author writes that `kiss_slam_pipeline` uses the metrics of KISS-ICP, while "for the metrics reported in the paper, we use the evo_rpe tool", and shows the code: `point_distance_error_ratio`, lengths of 100 to 800 m, `pairs_from_reference=False`, evo's default of consecutive pairs, the mean for each length and then the mean of these means. `docker/evaluate.py` now prints this value as information. The criteria and their limits did not change.

| NCLT 2012-01-08 | paper | first run | second run | today's versions |
|---|---|---|---|---|
| ATE (m) | 3.00 | 3.02 | 3.02 | 3.17 |
| relative error, settings of issue #50 (%) | 0.61 | not computed | 0.563 | 0.556 |
| relative error, KITTI function (%) | - | 1.367 | 1.363 | 1.369 |
| accepted loop closures | - | 10 | 11 | 11 |
| KISS-ICP alone: ATE (m) | - | 4.23 | 4.23 | not run |
| KISS-ICP alone: relative error, settings of issue #50 (%) | - | not computed | 0.473 | not run |

- The two runs of KISS-SLAM are not identical (10 and 11 closures), but the scores agree to 0.01 m and 0.004 %. We did not look for the cause.
- The value of the paper rests on few segments, 73 of 100 m and only 8 of 800 m. Leaving out the first 20 to 380 scans moves it between 0.49 and 0.56 %. With all pairs instead of consecutive ones it is 0.608 %.
- The author explains the difference between the two metrics by the averaging. On this sequence that is a small part: the KITTI errors averaged first per length give 1.351 % instead of 1.363 %. The rest comes from the function, which compares only the straight-line distance between the ends of a segment.
- The 4633.62 % of MULLS in Table V (checked on the page) fits this function: the reference distance can be close to zero when a segment ends near its start.
- Loop closing improves the ATE here, not the relative error, with either metric.

**Verdict of the demo.** The first version ended with `RESULT: FAIL`. The demo now prints each criterion with the same limits: 4 of 5 are met. The exit code leaves out C3, the relative error with the KITTI function, because it is not the metric of the paper; `-e STRICT=1` includes it. The time limit per program is now 4 hours instead of 1.5.

**Versions.** `main` has not moved since the tested commit. The authors do not list the exact versions of the paper. KISS-ICP 1.2.3 and MapClosures 2.0.2 were the newest releases when `IROS25` was tagged, and are the lowest that `pyproject.toml` allows. Are the pins still needed?

- *Build tools: yes.* Since scikit-build-core 1.0 (July 2026), `pip install .` stops on `cmake.minimum-version`, and then on `cmake.verbose`. With `cmake.version = ">=3.22"` and `build.verbose = false` it builds. The `pyproject.toml` of the tag `IROS25` is the same.
- *KISS-ICP and MapClosures: only to stay with the versions of the paper.* With this two-line change and no pins, pip took KISS-ICP 1.3.0, MapClosures 2.2.0 and Open3D 0.20.0 (which also needs `libegl1`). The complete sequence then gives the last column of the table.
- `--refuse-scans` on `main` calls `get_ground_alignment_from_id`, which MapClosures 2.0.2 does not have, so it stops with an `AttributeError` in this image. With 2.2.0 it wrote the occupancy grids of the first 600 scans.

**Not done:** a second sequence.
