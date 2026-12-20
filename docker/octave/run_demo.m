% Headless replication demo: Table I of "Optimal Target Shape for LiDAR Pose
% Estimation" (RA-L 2022), noise-free simulation.
%
% For each row of Table I the UltraPuck LiDAR scan of the optimal-shape
% target is simulated with the authors' lidar_simulator, the edge points
% are extracted and the pose is estimated with the authors' global SDP
% solver (SeDuMi instead of CVX). The estimate is compared with Table I and
% with the authors' bundled paper_results/2021/simulation/results_noise_free.csv.
%
% Environment: GPE_TARGETS (e.g. "1:40" for all noise-free poses; default:
% the 13 Table I rows), GPE_OUT (directory for results.csv; default: a new
% temporary directory).
gpe_setup_paths();
repo = getenv('GPE_REPO');
if isempty(repo), repo = '/opt/gpe'; end

% Table I (paper): target list number, distance [m], points, RMSE [m],
% e_t [m], e_r [deg]. Face-on rows use list 1-20 (2 m steps), the extreme
% angle (20, 30, 30) rows use list 21-40.
paper = [ ...
   1  2.00 2530 0.01 0.002 0.71
   2  4.00 1015 0.03 0.005 2.45
   3  6.00  548 0.02 0.01  1.77
   4  8.00  338 0.02 0.01  1.58
   8 16.00   96 0.04 0.03  0.68
  15 30.00   28 0.03 0.03  1.09
  16 32.00   26 0.06 0.05  1.20
  21  1.94 1734 0.01 0.01  0.71
  22  3.93  716 0.03 0.03  0.95
  24  7.93  258 0.04 0.03  0.96
  28 15.93   70 0.05 0.05  1.37
  35 29.93   21 0.12 0.09  5.65
  36 31.93   17 0.47 0.06 34.72];
% Pass criterion (fixed before the first full run): every Table I row
% within 0.02 m in RMSE and e_t and within 1.0 deg in e_r.
tol_rmse = 0.02; tol_et = 0.02; tol_er = 1.0;

% Authors' bundled results (last 40 rows = most recent complete noise-free
% run: lists 1-20 face-on, then 21-40 extreme angle).
csv = dlmread(fullfile(repo, 'paper_results', '2021', 'simulation', 'results_noise_free.csv'), ',', 1, 0);
csv = csv(end-39:end, :); % columns: x y z r p h rmse rmse% geo_dis geo_rot et et%

targets_env = getenv('GPE_TARGETS');
if isempty(targets_env)
  targets = paper(:, 1)';
else
  targets = gpe_parse_list(targets_env);
end
out_dir = getenv('GPE_OUT');
if isempty(out_dir)
  out_dir = tempname();
end
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

printf('[demo] %d simulated poses, global SDP solver (SeDuMi)\n', numel(targets));
printf('%4s %6s %8s %5s %5s | %7s %7s %7s | %7s %7s %7s | %7s %7s %7s | %s\n', ...
  'list', 'rpy', 'dist[m]', 'pts', 'iter', 'RMSE', 'et[m]', 'er[deg]', ...
  'csvRMSE', 'csvEt', 'csvEr', 'papRMSE', 'papEt', 'papEr', 'Table I check');
fid = fopen(fullfile(out_dir, 'results.csv'), 'w');
fprintf(fid, 'list,roll,pitch,yaw,distance,points,edge_points,iterations,rmse,rmse_pct,geo_dis,geo_rot_deg,trans_error,trans_error_pct,max_rel_gap,solver_s\n');
n_rows = 0; n_ok = 0; max_dev_csv = [0 0 0];
for k = 1:numel(targets)
  tn = targets(k);
  T = gpe_estimate_sim_pose(tn);
  fprintf(fid, '%d,%g,%g,%g,%.4f,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3g,%.2f\n', ...
    tn, T.rpy(1), T.rpy(2), T.rpy(3), T.target_distance, T.num_point_on_target, ...
    T.num_edge_points, T.iterations, T.RMSE, T.RMSE_percentage, T.geo_dis, ...
    T.geo_rot, T.trans_error, T.trans_error_percentage, T.max_rel_gap, T.solver_seconds);
  c = csv(tn, :);
  dev = abs([T.RMSE - c(7), T.trans_error - c(11), T.geo_rot - c(10)]);
  max_dev_csv = max(max_dev_csv, dev);
  row = find(paper(:, 1) == tn, 1);
  if isempty(row)
    pap = [NaN NaN NaN]; check = '-';
  else
    pap = paper(row, 4:6);
    ok = abs(T.RMSE - pap(1)) <= tol_rmse && abs(T.trans_error - pap(2)) <= tol_et && ...
         abs(T.geo_rot - pap(3)) <= tol_er;
    n_rows = n_rows + 1; n_ok = n_ok + ok;
    if ok, check = 'ok'; else, check = 'OUT'; end
  end
  printf('%4d %6s %8.2f %5d %5d | %7.4f %7.4f %7.3f | %7.4f %7.4f %7.3f | %7.2f %7.3f %7.2f | %s\n', ...
    tn, sprintf('%d/%d/%d', T.rpy), T.target_distance, T.num_point_on_target, T.iterations, ...
    T.RMSE, T.trans_error, T.geo_rot, c(7), c(11), c(10), pap(1), pap(2), pap(3), check);
  fflush(stdout);
end
fclose(fid);
printf('[demo] results written to %s\n', fullfile(out_dir, 'results.csv'));
printf('[demo] max |ours - authors csv|: RMSE %.4f m, e_t %.4f m, e_r %.3f deg\n', max_dev_csv);
if n_rows == 0
  printf('[demo] RESULT: DONE (no Table I rows selected)\n');
elseif n_ok == n_rows
  printf('[demo] RESULT: PASS (%d/%d Table I rows within %.2f m RMSE/e_t and %.1f deg e_r)\n', ...
    n_ok, n_rows, tol_et, tol_er);
else
  printf('[demo] RESULT: FAIL (%d/%d Table I rows within %.2f m RMSE/e_t and %.1f deg e_r)\n', ...
    n_ok, n_rows, tol_et, tol_er);
end

