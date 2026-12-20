---
venue: RAL
year: 2022
repo: UMich-BipedLab__global_pose_estimation_for_optimal_shape
url: https://github.com/UMich-BipedLab/global_pose_estimation_for_optimal_shape
commit: 1bfc25c
paper: Optimal Target Shape for LiDAR Pose Estimation
languages: MATLAB (run in GNU Octave 9.4)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/octave/run_demo.m, docker/octave/gpe_estimate_sim_pose.m, docker/octave/gpe_setup_paths.m, docker/octave/gpe_parse_list.m, docker/octave/patches/ (7 files), docker/octave/shims/ (9 files)
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: "synthetic (authors' lidar_simulator, as in the paper's Table I); bundled template data/original_shape.mat and reference results paper_results/2021/simulation"
demo: "Table I (noise-free simulation): authors' LiDAR simulator scans the optimal-shape target at 13 poses, edge points + authors' iterative global SDP pose solver (CVX replaced by direct SeDuMi), RMSE/e_t/e_r vs Table I and the authors' results CSV"
run_command: docker build --progress=plain -t osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_gpe osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
result: success
result_detail: "Table I 13/13 rows within tolerance (e.g. face-on 30 m: RMSE 0.028 m, e_t 0.025 m, e_r 0.86 deg vs paper 0.03/0.03/1.09; 20/30/30 deg 31.93 m failure case reproduced: e_r 34.95 vs 34.72); matches the authors' bundled results_noise_free.csv to <=1e-4 m and 0.001 deg on all 40 noise-free poses; RESULT: PASS"
fixes: CVX (MATLAB-only) replaced by the same dual SDP given to SeDuMi directly; Octave shims for string/contains/maxk/mink/normrnd/procrustes/matlab.mixin.*; patched copies avoiding repmat and dot-calls on classdef object arrays, MATLAB string arrays and string concatenation (7 dependency functions); abstract Correspondence base class replaced; headless driver without plots/pause/parpool; matlab_utils pinned to 74ff0a9 (2021-06)
image_size: 4.33 GB
build_minutes: 1
work_minutes: 85
date: "2026-12-20"
---

# UMich-BipedLab / global_pose_estimation_for_optimal_shape (RA-L 2022)

## Summary

The repository is the MATLAB implementation of the pose and vertex estimator for the optimal LiDAR target shape (Huang, Clark, Grizzle, RA-L 2022, DOI 10.1109/LRA.2021.3138779). It needs MATLAB, CVX, several toolboxes and three external packages. I ran it in GNU Octave 9.4 with no MATLAB or licence:

- The authors' `lidar_simulator` generates the scans, and the authors' `global_sim3_solver` does the fitting.
- The CVX call is replaced by a direct SeDuMi call that poses exactly the same dual SDP.
- Octave shims and patched copies of a few dependency functions cover the remaining MATLAB-only features.

The paper's Table I (noise-free simulation) was reproduced: all 13 rows are within the pre-set tolerance. On all 40 noise-free poses, the results agree with the authors' own bundled results CSV to 4 decimals.

## Repository

- Commit `1bfc25c` (2021-09-06). The repo has 30 MATLAB files, the paper PDF, `data/*.mat`, and stored paper results under `paper_results/2021/simulation/` (CSV and MATLAB `table` .mat files).
- Main script: `estimate_pose_of_optimal_target.m`.
  - With `opts.dataset = 0` it simulates; the poses come from `getAngleNTranslationList.m`: lists 1-20 are face-on at 2-40 m, 21-40 are at roll/pitch/yaw 20/30/30 deg, and +100..+400 add noise.
  - With `opts.dataset = 6..9` it uses the experimental data, which is read from `/home/brucebot/workspace/...` (`loadDatasetInfo.m`) and is not released.
- `gen_sim_table.m` and `gen_exp_table.m` only print and plot stored results.
- Dependencies (README "Required Packages"): `matlab_utils`, `global_sim3_solver` and `lidar_simulator` (UMich-BipedLab GitHub), and CVX. The README also lists the Optimization, Phased Array, Statistics and Parallel Computing toolboxes and Polyspace.
  - In the simulation path, toolbox use reduces to `rotx/roty/rotz` (built into Octave), `normrnd`, `procrustes`, `parfor` (which runs serially in Octave) and the plotting.
- No Dockerfile upstream; the `.gitmodules` entry (mMath) is commented out.

## Steps

1. **Paper and target.** I extracted the bundled PDF with `pdftotext`.
   - Table I gives, for the noise-free simulation, the distance, number of points, e_q, RMSE, e_t and e_r for 7 face-on rows (2, 4, 6, 8, 16, 30, 32 m) and 6 extreme-angle rows (1.94-31.93 m).
   - The CSV `paper_results/2021/simulation/results_noise_free.csv` (148 rows) holds the authors' per-pose results. Its last 40 rows are a complete run over lists 1-40.
   - **Pass criterion, written down before the first full run:** every Table I row within 0.02 m in RMSE and e_t, and within 1.0 deg in e_r. The deviation from the authors' CSV is reported but does not gate the result.
2. **Dependencies.** I cloned `matlab_utils`, `global_sim3_solver`, `lidar_simulator` and SeDuMi (`sqlp/sedumi`).
   - In `global_sim3_solver`, CVX is used only in `solvers/SDP/solve_dual_template.m`, for an SDP in CVX's SDP mode, solved with SeDuMi at precision 'best'.
   - The problem there is: maximize lam_g subject to Q_ + P(lam) PSD (10x10), where P is linear in 22 dual variables (`build_penalizationMat`).
   - CVX does not run in Octave, so `docker/octave/patches/solve_dual_template.m` builds P(e_i) for each unit vector with the unchanged upstream `build_penalizationMat` and passes the dual-form SDP to `sedumi(A, b, c, K)` with `pars.eps = 1e-12`. The rest of the solver is the upstream code: `method_RCQP`, `marginalize`, `solve_PrimalFromDual`, `project_rotation`.
3. **Octave errors and their fixes, in order:**
   - `class not found: matlab.mixin.Copyable`: added shim classes `+matlab/+mixin/Copyable.m` and `Heterogeneous.m`, both `< handle`.
   - `external methods are only allowed in @-folders` (Correspondence.m declares abstract method signatures): replaced it with an empty `Correspondence < handle` base class.
   - `octave_base_value::reshape (): wrong type argument 'object'`: Octave cannot `repmat` classdef objects. Patched copies of `findLineAsCorrespondence.m` (the paper configuration: num_per_point = 1, closest line) and `solveRCQP.m` build the arrays by indexed assignment. The scaling-by-1 `transform([correspondences.point], ...)` steps are no-ops for s = 1 and are skipped, with an assert that s == 1. `centroid_t` is computed directly.
   - `can't perform indexing operation on array of Point2Line objects` (`correspondences.signed_cost(...)`): patched `solveRCQPAndSignedCost.m` uses the function-call syntax instead.
   - `'string' undefined`, `convertCharsToStrings`, `maxk`, `contains`, `normrnd`, `procrustes` missing: added shims. `procrustes` is a Kabsch fit without scaling or reflection, returning MATLAB's `d`, `Z` and `transform.T/c`. `parseLiDARStruct.m` is patched to use char concatenation.
   - `error: No such LiDAR type: r`: the MATLAB string array `["rotating-head", "solid-state"]` becomes one char row in Octave. Patched `simulateLiDAR.m` and `genLiDARNoiseModel.m` select the mechanism by index.
4. **Driver.** `docker/octave/gpe_estimate_sim_pose.m` follows the simulation branch of `estimate_pose_of_optimal_target.m` (lines ~185-850):
   - It runs the same template construction, LiDAR simulation, edge-point extraction, procrustes ground truth, 15-iteration loop with the cost-decrease and `Log_SE3 < 1e-5` stopping rules, and the error formulas (RMSE (19), e_t and e_r (20)).
   - It leaves out the plots, `parpool`, file caching and `pause`, and does not compute the printed-only `original_cost`, which uses Point2Plane object concatenation.
   - First test, list 15 (face-on, 30 m): 28 points, RMSE 0.027806 m, e_t 0.025274 m, e_r 0.8558 deg. The authors' CSV has 0.0278 / 0.0253 / 0.8558.
   - The result is the same with `matlab_utils` at 74ff0a9 (2021-06-15) and at HEAD 17a8304 (2022-05-13), so 74ff0a9, which predates the repo's last commit, is pinned.
5. **Image.** `FROM gnuoctave/octave:9.4.0`. It clones the dependencies at pinned commits, compiles the SeDuMi MEX files (`install_sedumi -nopath`), copies the repo's `.m`, `data/` and `paper_results/2021/`, and runs as the non-root user `gpe`.
   - Build: 21 s (the base image was already local). `MAKEFLAGS=-j3`; all runs used `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`.
6. **Run 1** (default, 13 Table I rows): 5 min 55 s, PASS (below).
7. **Run 2** (`GPE_TARGETS=1:40`, all noise-free poses): 18 min 53 s, PASS; same numbers as run 1 on the shared rows.

## Result

Run 1 (from the run logs):

```
list    rpy  dist[m]   pts  iter |    RMSE   et[m] er[deg] | csvRMSE   csvEt   csvEr | papRMSE   papEt   papEr | Table I check
   1  0/0/0     2.00  2530     4 |  0.0094  0.0023   0.670 |  0.0094  0.0023   0.670 |    0.01   0.002    0.71 | ok
   2  0/0/0     4.00  1015     3 |  0.0330  0.0048   2.408 |  0.0330  0.0048   2.408 |    0.03   0.005    2.45 | ok
   3  0/0/0     6.00   548     3 |  0.0235  0.0071   1.656 |  0.0235  0.0071   1.656 |    0.02   0.010    1.77 | ok
   4  0/0/0     8.00   338     3 |  0.0206  0.0116   1.256 |  0.0206  0.0116   1.256 |    0.02   0.010    1.58 | ok
   8  0/0/0    16.00    96     3 |  0.0343  0.0337   0.495 |  0.0343  0.0337   0.495 |    0.04   0.030    0.68 | ok
  15  0/0/0    30.00    28     3 |  0.0278  0.0253   0.856 |  0.0278  0.0253   0.856 |    0.03   0.030    1.09 | ok
  16  0/0/0    32.00    26     3 |  0.0552  0.0534   1.032 |  0.0552  0.0534   1.032 |    0.06   0.050    1.20 | ok
  21 20/30/30     1.94  1734     6 |  0.0131  0.0079   0.768 |  0.0131  0.0079   0.767 |    0.01   0.010    0.71 | ok
  22 20/30/30     3.93   716     6 |  0.0212  0.0171   0.922 |  0.0212  0.0171   0.923 |    0.03   0.030    0.95 | ok
  24 20/30/30     7.93   258     6 |  0.0357  0.0324   1.114 |  0.0357  0.0324   1.114 |    0.04   0.030    0.96 | ok
  28 20/30/30    15.93    70     9 |  0.0498  0.0462   1.387 |  0.0498  0.0462   1.387 |    0.05   0.050    1.37 | ok
  35 20/30/30    29.93    21     8 |  0.1196  0.0901   5.806 |  0.1196  0.0901   5.806 |    0.12   0.090    5.65 | ok
  36 20/30/30    31.93    17     3 |  0.4704  0.0637  34.953 |  0.4704  0.0637  34.953 |    0.47   0.060   34.72 | ok
[demo] max |ours - authors csv|: RMSE 0.0000 m, e_t 0.0000 m, e_r 0.001 deg
[demo] RESULT: PASS (13/13 Table I rows within 0.02 m RMSE/e_t and 1.0 deg e_r)
```

Run 2 (from the run logs, `GPE_TARGETS=1:40`, 18 min 53 s):
- The run covers all 40 noise-free poses: face-on at 2-40 m, and 20/30/30 deg at 1.94-39.93 m.
- Every pose matches the authors' CSV: `max |ours - authors csv|: RMSE 0.0000 m, e_t 0.0000 m, e_r 0.001 deg`.
- The point counts match Table I. The same 13/13 Table I rows pass.
- The failure cases in the authors' data are reproduced as well:
  - face-on 38 and 40 m: e_r 11.40 and 10.01 deg;
  - 20/30/30 deg beyond about 20 m: e_r 8-35 deg, while e_t stays at or below 0.094 m.
- The largest relative duality gap over all iterations and poses was 4.9e-6, so the dual relaxation was tight.

```
  19  0/0/0    38.00    15     3 |  0.1758  0.0845  11.399 |  0.1758  0.0845  11.399 |     NaN     NaN     NaN | -
  20  0/0/0    40.00    15     3 |  0.1596  0.0844  10.014 |  0.1596  0.0844  10.014 |     NaN     NaN     NaN | -
  30 20/30/30    19.93    45     5 |  0.1285  0.0308   9.222 |  0.1285  0.0308   9.222 |     NaN     NaN     NaN | -
  40 20/30/30    39.93    12     3 |  0.4103  0.0519  30.401 |  0.4103  0.0519  30.401 |     NaN     NaN     NaN | -
[demo] max |ours - authors csv|: RMSE 0.0000 m, e_t 0.0000 m, e_r 0.001 deg
[demo] RESULT: PASS (13/13 Table I rows within 0.02 m RMSE/e_t and 1.0 deg e_r)
```

Paper (Table I) vs ours, selected rows:

| Case | Paper pts / RMSE / e_t / e_r | Ours pts / RMSE / e_t / e_r |
| --- | --- | --- |
| Face-on 2 m | 2530 / 0.01 / 0.002 / 0.71 | 2530 / 0.0094 / 0.0023 / 0.670 |
| Face-on 30 m | 28 / 0.03 / 0.03 / 1.09 | 28 / 0.0278 / 0.0253 / 0.856 |
| Face-on 32 m | 26 / 0.06 / 0.05 / 1.20 | 26 / 0.0552 / 0.0534 / 1.032 |
| 20/30/30, 29.93 m | 21 / 0.12 / 0.09 / 5.65 | 21 / 0.1196 / 0.0901 / 5.806 |
| 20/30/30, 31.93 m | 17 / 0.47 / 0.06 / 34.72 | 17 / 0.4704 / 0.0637 / 34.953 |

Units: m, deg. The point counts match Table I exactly on every row. RMSE and e_t agree to the table's 2-3 decimals. e_r agrees exactly with the authors' CSV, but on the face-on rows it is 0.04-0.32 deg lower than the e_r printed in Table I (for example 8 m: 1.256 vs 1.58). The CSV itself has the same values as our run, so the gap lies between the authors' CSV and the printed table, not in this replication. Was Table I produced by an earlier solver run, or from the `table_cell_noise_free.mat` files, which Octave cannot read because they hold MATLAB `table` objects? Not confirmed.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UMich-BipedLab__global_pose_estimation_for_optimal_shape.git
cd UMich-BipedLab__global_pose_estimation_for_optimal_shape
docker build --progress=plain -t osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo .
docker run --rm --cpus=3 osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo   # Table I, ~6 min
# all 40 noise-free poses, results.csv written to <out>
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e GPE_TARGETS=1:40 -e GPE_OUT=/out -v <out>:/out \
  osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
```

On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is needed.

## Limitations / notes

- **Synthetic data, as in the paper.** Table I is itself a simulation with the same `lidar_simulator`, so the synthetic data does not lower the result.
- **Not replicated: the experimental results** (Table II, Fig. 13/14). The M-Air/atrium LiDAR scans and mocap ground truth are not released: `loadDatasetInfo.m` points to `/home/brucebot/...`, and only the processed result tables `data/exp_result-*.mat` (MATLAB `table` objects) are bundled.
- **Not replicated: the noisy simulation levels** (Fig. 10, noise 1/2). The simulator draws unseeded Gaussian noise, so per-pose numbers cannot match the CSV. They could be run with `GPE_TARGETS=101:140` and similar, but were not.
- **CVX replaced by SeDuMi.** It is the same SDP and the solver CVX was told to use. The relative duality gap per iteration was at most 4.9e-6 over the 40 poses (`max_rel_gap` column in results.csv), and the primal is recovered by the upstream `solve_PrimalFromDual` (SZEP check).
- **Driver is a copy, not the upstream script.** The demo runs a headless copy of the main script's simulation branch, not the script itself, which needs figures, `parpool('eight-threading')` and `pause`. `original_cost` (printed only) is not computed.
- **Octave patches.** Seven dependency or repo functions are shadowed by patched copies in `docker/octave/patches/`. Each file header says what changed. No upstream tracked file was edited.
- **Run time.** Each pose takes about 27 s of Octave LiDAR simulation (900 azimuths x 32 rings) and about 5 s of solver time.

## Reviewer note (2026-12-20)
The run logs of runs 1 and 2 both print `[demo] RESULT: PASS` (13/13 Table I rows); the criterion was written before the first full run. Independent check: 20 of our 40 noise-free poses could be matched to rows of the authors' paper_results/2021/simulation/results_noise_free.csv by roll/pitch/yaw/x (the other 20 use a distance that does not map onto the CSV's x by a simple key), and all 20 agree within 1e-4 in rmse, geo_dis, trans_error and geo_rot (deg). Success kept: the paper's own simulation table is compared, using the authors' simulator and solver code. CVX→SeDuMi is the same SDP and the same backend CVX was configured to use. Experimental Table II and the noisy levels were not run (data not released, unseeded noise); this is disclosed. The face-on e_r gap (0.04–0.32 deg) is between the authors' CSV and their printed table.
