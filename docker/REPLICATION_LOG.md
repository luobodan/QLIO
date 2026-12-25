---
venue: IROS
year: 2025
repo: luobodan__QLIO
url: https://github.com/luobodan/QLIO
commit: 2466f4f
paper: "QLIO: Quantized LiDAR-Inertial Odometry"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/qlio_headless.launch, docker/run_demo.sh, docker/ate.py, docker/fetch_mcd_d02.sh, docker/livox_ros_driver/
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "MCD-NTU ntu_day_02 (the paper's D02): Livox Mid70 bag (196 MB), VN100 bag (12 MB), ground truth pose_inW.csv"
demo: plays the MCD ntu_day_02 Mid70 + VN100 bags into QLIO, headless, with the released Mid70 launch parameters, with float_or_fixed=false, and without quantization (rQrs on and off), then ATE RMSE against the MCD ground truth
run_command: "docker build -t qlio:demo . && docker run --rm -v <data>:/data:ro qlio:demo"
result: partial
result_detail: "MCD D02 Mid70, criterion ATE <= 0.48 m with the upstream launch parameters: FAIL, diverged in 3/3 runs with rQrs on and 3/3 with it off (float_or_fixed=true selects a point quantizer that returns ~1e-37 at 8 bits); with float_or_fixed:=false rQrs on gives 0.322/0.908/0.340/0.795/0.340 m, off 0.503/0.503/0.595 m; without quantization (use_r:=false, the 96 bits/point of Table II) rQrs on 0.275/0.321/0.294 m (paper 0.24), off 0.296/0.297/0.296 m (paper 0.31)"
fixes: ROS apt source snapshots.ros.org -> packages.ros.org with current key; livox_ros_driver replaced by message-only package (CustomMsg/CustomPoint); headless launch without rviz and without /home/<author> save_dir; source tree chowned to non-root user because the node writes to FAST_LIO-main/Log; message headers built first (Pose6D.h build race); optional launch argument float_or_fixed:=false works around the broken 8-bit float quantizer (not the default)
image_size: 4.01 GB
build_minutes: 2
work_minutes: 150
date: "2026-12-24"
---

## Summary

QLIO is a FAST-LIO2 fork that quantizes point-to-plane residuals (and optionally points) and uses rQ-vector-based resampling ("rQrs") to choose the points that enter the filter update. The image builds the node on ROS Noetic, plays the paper's D02 sequence (MCD ntu_day_02, Livox Mid70 + VN100) and computes the ATE.

- **With the upstream Mid70 launch file as published, QLIO diverges** (kilometres of error, 3 of 3 runs, rQrs on and off). The pass criterion fails.
- **Cause:** this launch file sets `float_or_fixed=true`. The 8-bit float quantizer then turns every point coordinate into about 1e-37, so the scans carry almost no rotation information. Changing only that argument to `false`, the value in every other launch file that sets it, makes QLIO track the whole sequence.
- **Without quantization** (`use_r:=false`, the 96 bits per point that Table II lists for "Mid" and "Mid-rQrs") the ATE is close to Table I: 0.275 to 0.321 m with rQrs (paper 0.24 m) and 0.296 to 0.297 m without (paper 0.31 m). The improvement the paper reports for rQrs on this sequence was not seen.

Result `partial`: the paper's method on the paper's data comes close to the paper's numbers only after changing a launch argument, and the criterion fixed beforehand fails.

## Repository

- Single catkin package `FAST_LIO-main/` (`fast_lio`), node `fastlio_mapping` (`src/laserMapping.cpp`), vendored ikd-Tree and IKFoM.
- MCD configs: `config/mcdviral_atv_livox.yaml` (Mid70, `/livox/lidar`, `/vn100/imu`), `config/mcdviral_atv_ouster.yaml`. Launches `launch/mapping_mid70_MCD_ntu.launch` and `launch/mapping_ouster128_MCD_ntu.launch` start rviz and have `/home/<author>/...` save_dir defaults.
- Outputs: `<save_dir>/fastlio_tum.txt` (IMU pose per scan), `res_nums.txt` (one row per filter iteration: avg time, bits, original size, points used, residuals kept, planes; `laserMapping.cpp:1449-1471`), `beside_after.txt`; debug files under `ROOT_DIR/Log/`.
- No upstream Dockerfile, bundled data, reference trajectories or evaluation script. Paper: arXiv 2503.07949.

## Steps

1. Read the README and the paper. Table I (ATE in metres; checked on the page image as well as in the extracted text), D02: OS 0.27, OS-rQrs 0.23, Mid 0.31, Mid-rQrs 0.24.
2. **Target and pass criterion (written before any run, unchanged since):** MCD ntu_day_02, Mid70 + VN100, upstream `mapping_mid70_MCD_ntu.launch` parameters, rQrs on: ATE RMSE <= 0.48 m (2 x the paper's 0.24 m); rQrs off as the baseline (paper 0.31 m).
3. First attempt (2026-12-21): Google Drive answered "Quota exceeded" for every MCD file. Substitute runs on two public Livox Avia bags without ground truth diverged, but upstream FAST-LIO (commit 7cc4175) diverged on the same bags, so they said nothing about QLIO. They are superseded by the runs below.
4. Dockerfile on `ros:noetic-perception-focal`: the 403 snapshots.ros.org apt source replaced by packages.ros.org with the current key; `livox_ros_driver` replaced by a message-only package with the driver v2.6.0 `CustomMsg`/`CustomPoint` (its md5 `e4d6829b...` equals the one in the MCD bag). A parallel `catkin_make` sometimes stops with `fast_lio/Pose6D.h: No such file or directory`, because the node has no dependency on the generated messages (the same as in FAST-LIO); the image builds the message headers first. Runs as non-root user `qlio`.
5. Data check (2026-12-24), `rosbag info`: Mid70 bag 195.9 MB, 228 s, 2289 `CustomMsg` scans, largest gap 0.101 s; VN100 bag 12.3 MB, 228 s, 90881 IMU messages (about 400 Hz), largest gap 0.010 s. The MCD page gives 196 MB, 12 MB and 3m49s, so both bags are complete. Ground truth: 2274 poses, 227.3 s, path 641.8 m.
   sha256: mid70 `4e70fe8b...2749a0beb` and vn100 `17e24c90...4e3c55` (first and last digits).
6. **Frame convention.** The MCD user manual (https://mcdviral.github.io/UserManual.html, "Coordinate systems") says that in the NTU sequences the body frame coincides with the VN100 IMU and that the ground-truth CSVs are poses of the body frame. QLIO writes the pose of the IMU, so the lever arm is zero and no correction is applied. Checks:
   - `extrinsic_T/R` in the QLIO config equal the `T_B` of the Livox published by the MCD author in https://github.com/brytsknguyen/slict (`config/mcdviral_livox_atv.yaml`). The calibration file itself is on Google Drive and was not downloaded.
   - The estimated and true orientations differ by a constant body rotation of only 0.75 to 0.87 deg (runs B1 to B3 and C1 to C3).
   - Adding the IMU-to-Mid70 lever arm (4 cm) on purpose changes the ATE by at most 7 mm.
   - Livox header stamps are the start of the scan, as the manual says and as QLIO assumes.
7. **Evaluator.** `docker/ate.py`: SE(3) Umeyama alignment, nearest-stamp association within 0.05 s, RMSE. On a synthetic trajectory with sigma = 0.1 m noise it gave 0.172 m (expected 0.173 m); `evo_ape -a --t_max_diff 0.05` (evo 1.38.3) agrees within 5 mm on all 12 trajectories compared. Ground truth and scans are both 10 Hz but not synchronous: evo's default 0.01 s tolerance finds no match (tried on run B1), and nearest-stamp matching adds some vehicle motion to the error. The ATE with interpolated ground truth is therefore printed too, for information; the verdict uses the original evaluator.
8. **Upstream parameters (setting A):** diverged. In run 1 the estimate is 50 m from the start after 12 s and 1.65 km after 36 s, with 4520 "No Effective Points" warnings.
9. **Diagnosis.** The Mid70 launch file has `float_or_fixed=true`, so the filter Jacobian uses `PointCloudCompressor::quantizeFloat` (`laserMapping.cpp:142`). For 8 bits it keeps the *top* 3 exponent bits (line 148) and writes them back in the *lowest* positions (line 153), so the value collapses. The class compiled on its own gives:

   ```
      1.500  quantizeFloat(8 bit)=7.05297e-38  quantizeFixedRange(8 bit)=0.784314
     20.000  quantizeFloat(8 bit)=1.17549e-37  quantizeFixedRange(8 bit)=19.6078
      1.500  quantizeFloat(16 bit)=1.5
   ```

   With the points at zero, the rotation part of the Jacobian keeps only the 4 cm lever arm. The launch files `mapping_avia`, `mapping_nclt`, `mapping_velodyne` and `mapping_ouster128_MCD_ntu` all set `float_or_fixed=false`.
10. **Two diagnostic settings, chosen before either ran; no other parameter was changed:** B = A + `float_or_fixed:=false`; C = A + `use_r:=false` (no quantization). C is my reading of Table I, because Table II gives 96 bits per measurement for "Mid" and "Mid-rQrs"; the paper does not state the launch arguments. After B2 gave 0.908 m, I added two more rQrs-on repeats of B.
11. **Run conditions.** 2 CPU cores, one container at a time. Run 1 at 0.5x, all others at 1.0x. The node queues messages (queue length 200000) instead of dropping them: 2285 or 2286 poses for 2289 scans in every run except A3 with rQrs off, where the already diverged node fell behind and had written 1021 poses (102 s) when the bag ended. The playback rate does not matter: A with rQrs off gives the same ATE (69949.449 m) at 0.5x and 1.0x. One further run (upstream parameters, 0.5x) was stopped by me after 3 minutes to switch to 1.0x, and is not counted.

## Result

ATE RMSE in metres on D02 with the Mid70, all runs:

| Setting | rQrs on | rQrs off |
| --- | --- | --- |
| **Paper, Table I** | **0.24** (Mid-rQrs) | **0.31** (Mid) |
| A: upstream launch file (**the criterion**) | 78618 / 59372 / 69809: **FAIL** | 69949 / 69949 / 10702 (102 s only) |
| B: A + `float_or_fixed:=false` | 0.322 / 0.908 / 0.340 / 0.795 / 0.340 | 0.503 / 0.503 / 0.595 |
| C: A + `use_r:=false` | 0.275 / 0.321 / 0.294 | 0.296 / 0.297 / 0.296 |

With interpolated ground truth (information only):

| Setting | rQrs on | rQrs off |
| --- | --- | --- |
| B | 0.232 / 0.939 / 0.249 / 0.817 / 0.324 | 0.512 / 0.512 / 0.612 |
| C | 0.214 / 0.278 / 0.235 | 0.186 / 0.188 / 0.186 |

- Rotation RMSE (evo, first three runs of B and C): 0.020 to 0.022 rad; the paper's Tables III and IV give 0.02 rad for Mid on D02.
- Quantized QLIO in the paper (Mid, l_n = 3, D02): 0.29 m in Table III; Table IV has 0.29 m for l_z = 2. In B with rQrs, 3 of 5 runs are at 0.32 to 0.34 m and 2 of 5 at 0.80 to 0.91 m (median 0.340 m).
- **rQrs against the baseline.** The paper reports 0.24 against 0.31 m. In C the means are equal (0.297 and 0.296 m), and with interpolated ground truth rQrs is slightly worse (0.242 against 0.187 m). What rQrs does deliver is the same order of accuracy with far fewer points.

Points and bits:

| Quantity | Paper | Ours |
| --- | --- | --- |
| Points per scan, Mid (Table II) | 2799.16 | 2681 to 2696 (C) |
| Points per scan, Mid-rQrs (Table II) | 248.98 | 174 (B and C) |
| Reduction in points used | 91% | 94% |
| Bits per point with rQrs, 8-bit points | 10.84 (Table VI, Ouster) | 12.11 (B, Mid70) |
| Bits per frame with rQrs | below 1.5 kB (D10, up to 12 bits, Ouster) | about 2100 bits = 0.26 kB (B) |

Our figures are means over the filter iterations (4 rows per scan) of D02; the paper does not say over which sequences Table II averages.

Output of run A2 (upstream parameters):

```
[ate] rqrs_on: matched 2145/2285 poses, ATE RMSE 59371.590 m, mean 51366.989 m, max 135420.044 m (criterion <= 0.48 m: FAIL)
[ate] rqrs_off: matched 2145/2285 poses, ATE RMSE 69949.449 m, mean 60613.404 m, max 159379.174 m (criterion <= 0.48 m: FAIL)
```

Output of run B5 (final image, `QLIO_ARGS="float_or_fixed:=false"`, `RQRS=on`):

```
[demo] run on finished in 248 s; poses: 2285
[ate] rqrs_on: mean points/scan in estimation 173.4, mean bits/frame 2099, mean residuals kept 1300.9, mean planes 1300.6
[ate] rqrs_on: matched 2145/2285 poses, ATE RMSE 0.340 m, mean 0.315 m, max 0.672 m (criterion <= 0.48 m: PASS)
[ate] rqrs_on: ATE RMSE 0.324 m with interpolated ground truth (information)
```

The `PASS` in that output applies the same threshold to a changed setting; it is not the criterion of step 2.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/luobodan__QLIO.git
cd luobodan__QLIO
docker build -t qlio:demo .
pip install gdown && docker/fetch_mcd_d02.sh <data>   # Google Drive may answer "quota exceeded": retry later
docker run --rm -v <data>:/data:ro qlio:demo
```

`<data>` must contain `ntu_day_02_mid70.bag`, `ntu_day_02_vn100.bag` and `pose_inW.csv`.

The branch above holds the first version of the demo: by default it runs only the released parameters (rQrs on and off, bags at 0.5x) and ends in `RESULT: FAIL`; the other two settings need `-e RATE=1.0 -e QLIO_ARGS="float_or_fixed:=false"` or `-e RATE=1.0 -e QLIO_ARGS="use_r:=false"`. The version next to this log runs the three settings in one go at 1.0x (about 17 minutes), prints every ATE with the same limit of 0.48 m, and its exit code covers only the two runs without quantization (`-e STRICT=1`: all runs). `RUNS` selects the runs, for example `-e RUNS="fixed:on fixed:off"`.

## Limitations / notes

- Only D02 with the Mid70 was run. The other five sequences, the Ouster and the INT8/Draco comparisons of Tables I and II were not; `grep -i "dacro\|draco\|int8"` over `src/*.cpp` finds no such code path.
- The resampling picks a random point per voxel with an unseeded generator (`laserMapping.cpp:1292`), and the order of the points depends on the threads: see the additional tests. The runs with rQrs off repeat within 1 mm in C but not fully in B (0.503 and 0.595 m); that difference is unexplained.
- Question on the bit counts: `temp_mea` charges `bits_p + bit_disr` = 10 bits per selected point (`laserMapping.cpp:1301`, `1429`), that is 8 bits for all three coordinates together. Table VI shows the same pattern: one more bit of l_p costs 3 bits per point without rQrs and only 1 with it. Eq. 18 of the paper has 3 x l_p for the case without rQrs. Should the rQrs rows count it too?
- The upstream code was not changed in the image; the workaround is a launch argument.
- The CMakeLists enables OpenMP with 3 threads on hosts with more than 4 cores; the runs here had 2 CPUs. The headless launch file also switches off the timing log (`runtime_pos_log_enable`), which the released Mid70 launch file has on.
- `run_demo.sh` deletes old outputs in its output folder, because the node appends to `fastlio_tum.txt`.

## Additional tests for the pull request (2026-12-24)

These runs use a test build with a changed `laserMapping.cpp`; the image of the demo does not contain these changes. Bags at 1.0x, 2 CPU cores, 2285 poses in every run.

**Repaired float quantizer.** The released launch parameters (`float_or_fixed=true`, 8 bits) with this change in `quantizeFloat`, which re-biases the short exponent so that the range ends just below 256 m, and leaves 15 and 16 bits as they are:

```diff
@@ -143,6 +143,13 @@
         std::string binary = floatToBinary(value);
         int exponentBits = calculateExponentBits(bits);
         int mantissaBits = bits - exponentBits - 1; // 1 bit for sign
+        if (exponentBits < 8) {  // small float: re-bias the exponent so that the largest value is just below 256 m
+            const int max_exp = 7, min_exp = max_exp - (1 << exponentBits) + 2;
+            const float v = std::fabs(value);
+            const int ex = v > 0.f ? std::max(std::ilogb(v), min_exp) : min_exp;
+            const float step = std::ldexp(1.f, ex - mantissaBits);
+            return std::copysign(std::min(std::round(v / step) * step, 256.f - std::ldexp(1.f, max_exp - mantissaBits)), value);
+        }
 
         std::string sign = binary.substr(0, 1);
         std::string exponent = binary.substr(1, exponentBits);
```

| Quantizer, 8 bits | rQrs on | rQrs off |
| --- | --- | --- |
| Float, repaired | 0.577 / 0.334 / 0.896 | 0.749 / 0.724 / 0.665 |
| Fixed range (setting B) | 0.322 / 0.908 / 0.340 / 0.795 / 0.340 | 0.503 / 0.503 / 0.595 |

With interpolated ground truth, the repaired version gives 0.593 / 0.307 / 0.905 m and 0.772 / 0.746 / 0.686 m. QLIO no longer diverges, so 8 bits with 4 mantissa bits are not too coarse to track. The largest error of a coordinate is 3 % above 2 m and 0.06 m below, against 0.78 m at any range with the fixed-range quantizer. The ATE is still not better. The paper (Section IV-A) describes a fixed-point quantization, so `float_or_fixed=false` in the launch file is the safer change.

**Repeatability with rQrs on** (setting B, seed 1 at every call instead of `std::random_device`):

| Seed | OpenMP threads | ATE of two runs |
| --- | --- | --- |
| fixed | 3 (as released) | 0.881 / 0.285 |
| fixed | 1 | 0.298 / 0.298, identical trajectory files |

A fixed seed alone is not enough: the threads fill the points of each cell in a different order, so the same random index selects another point.

**Run of the demo in this branch** (unchanged upstream code, default options, 16.5 minutes): released parameters, rQrs on, 60173 m (not met); `float_or_fixed:=false`, rQrs on, 0.269 m; without quantization 0.305 m with rQrs and 0.309 m without. With interpolated ground truth: 0.184, 0.216 and 0.207 m. `RESULT: PASS`, because the exit code covers only the last two. A build from a fresh clone, with only the released parameters and `STRICT=1`, diverged as well and ended in `RESULT: FAIL`, as expected. With these runs included, the means without quantization are 0.299 m with rQrs and 0.300 m without (four runs each), and 0.236 and 0.192 m with interpolated ground truth.

## Reviewer note (2026-12-24)

- All 20 ATE values (both evaluators) were recomputed from the raw trajectories with an own script: equal to the last digit shown. The 8-bit quantizer was emulated from its source lines: 1.5 becomes 7.05e-38 and 20 becomes 1.18e-37, while 16 bits is exact.
- Table I (0.31 and 0.24 m on D02) was checked in the text of the paper. The criterion was not changed after the divergence; the plan for the settings B and C is dated 14:30, before they ran.
- The result stays `partial`: the published Mid70 launch file diverges, and the settings that work were chosen by us. With 3 runs per setting, no statement on the benefit of rQrs is possible beyond "not seen on this sequence".
