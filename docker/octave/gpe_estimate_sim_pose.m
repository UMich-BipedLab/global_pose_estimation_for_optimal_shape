function T = gpe_estimate_sim_pose(target_num, max_iter)
  % Headless Octave version of the simulation branch (opts.dataset = 0,
  % opts.use_best_shape = 1) of estimate_pose_of_optimal_target.m:
  % simulate an UltraPuck LiDAR scan of the optimal-shape target at the
  % pose given by getAngleNTranslationList(target_num), extract the edge
  % points, and run the iterative global SDP fit. Plotting, saving and the
  % pause() between targets are left out; the numerical steps follow the
  % original line by line. Returns the same quantities as the original's
  % results table (distance, eq, points, RMSE, et, er).
  if nargin < 2, max_iter = 15; end
  opts.dataset = 0;
  opts.target_num = target_num;
  opts.target_occlusion = 0;
  opts.remove_rings = 21:22;
  opts.filename = 'original_shape.mat';
  opts = loadDatasetInfo(opts);
  [LiDAR_opts, boundary] = loadLiDARProperties(opts);

  %% target pose (simulation, optimal shape)
  vertices = load(opts.filename);
  vertices.original_shape = moveByRPYXYZ(vertices.original_shape, [300 0 0], [0 0 0]);
  vertices.original_shape = vertices.original_shape(1:3, :);
  [angle_list, translation_list] = getAngleNTranslationList(opts.target_position_list);
  object_list = createOptimalShape(angle_list, translation_list, vertices.original_shape);

  %% LiDAR simulation (always regenerated here)
  [object_list, LiDAR_opts] = genLiDARPointsGivenObjectList(opts, object_list, LiDAR_opts, boundary);
  original_pc.object_list = object_list;
  original_pc.LiDAR_opts = LiDAR_opts;
  org_num_points = size(original_pc.object_list.points_mat, 2);
  assert(org_num_points > 10, 'the number of points are too less');

  %% options of the original script
  opts.max_iter = max_iter;
  opts.use_edge_points = 1;
  opts.debug = 0;
  opts.ncorrespondences.num_per_point = 1;
  opts.ncorrespondences.mode = 1;

  %% template
  template = load('original_shape.mat');
  template.original_shape = moveByRPYXYZ(template.original_shape, [300 0 0], [0 0 0]);
  template.original_shape = template.original_shape(1:3, :);
  centroid = mean(template.original_shape, 2);
  ideal_object_list = createOptimalShape([0, 0, 0], -centroid', template.original_shape);

  %% edge points
  [edge_points, ~] = findEdgePointsFromLiDARPoints(opts, original_pc);
  num_edge_points = size(edge_points, 2);

  cur_pc = original_pc;
  rpy = [0, 0, 0];
  xyz = [0, 0, 0];
  cur_pc.object_list = createOptimalShape(rpy, xyz, ...
      convertXYZstructToXYZmatrix(cur_pc.object_list.object_vertices));
  H_trans = constructHByRPYXYZMovingPoints(rpy, xyz);
  cur_pc.object_list.points_mat = H_trans * convertToHomogeneousCoord(edge_points(1:3, :));
  original_pc_points = original_pc.object_list.points_mat;
  original_pc.object_list = createOptimalShape(rpy, xyz, ...
      convertXYZstructToXYZmatrix(original_pc.object_list.object_vertices));
  original_pc.object_list.points_mat = H_trans * convertToHomogeneousCoord(original_pc_points(1:3, :));
  mode_list = ones(1, opts.max_iter);

  %% ground truth
  [d, ~, transform] = procrustes(original_pc.object_list.object_vertices_mat', ...
      ideal_object_list.object_vertices_mat', 'scaling', false, 'reflection', false);
  assert(d < 1e-5, 'gt is not correct: %.4f', d);
  original_pc.object_list.H = [transform.T' transform.c(1, :)'; 0 0 0 1];

  ideal_object_list = computeLineEquations(ideal_object_list);

  solver.H_final = eye(4);
  solver.H_previous = eye(4);
  solver.cost_pre = 1e5;
  solver.computation_time = 0;
  n_iter = 0;
  gaps = [];
  for iter = 1:opts.max_iter
    n_iter = iter;
    opts.ncorrespondences.mode = mode_list(iter);
    t_start = cputime;
    cur_pc.object_list.centroid = mean(cur_pc.object_list.points_mat(1:3, :), 2);
    cur_pc.object_list.centered_points = cur_pc.object_list.points_mat(1:3, :) - ...
        cur_pc.object_list.centroid;
    correspondences = findLineAsCorrespondence(opts, cur_pc, ideal_object_list, []);
    s = 1;
    opts.quite = 1;
    opts.show_statistic = 0;
    out_t = solveRCQPAndSignedCost(opts, correspondences, [], s);
    solver.computation_time = solver.computation_time + (cputime - t_start);
    gaps(end+1) = out_t.gap; %#ok<AGROW>
    solver.optimized_cost = out_t.sum_cost;
    if solver.optimized_cost < solver.cost_pre
      H = out_t.H.T;
      scaling = diag([out_t.s, out_t.s, out_t.s, 1]);
      affine = H * scaling * constructHByRotationTranslation(eye(3), -cur_pc.object_list.centroid);
      solver.cost_pre = solver.optimized_cost;
    else
      affine = eye(4);
    end
    transformed_pc = affine * converToHomogeneousCoord(cur_pc.object_list.points_mat(1:3, :));
    solver.H_final = affine * solver.H_final;
    estimated_vertices = solver.H_final \ converToHomogeneousCoord(ideal_object_list.object_vertices_mat_h);
    if norm(Log_SE3(affine \ solver.H_previous)) < 1e-5
      break;
    end
    cur_pc.object_list.points_mat = transformed_pc;
    solver.H_previous = affine;
  end

  %% results (same formulas as the original)
  target_distance = norm(object_list.centroid);
  T.target_num = target_num;
  T.rpy = angle_list;
  T.target_distance = target_distance;
  T.num_point_on_target = size(original_pc.object_list.points_mat, 2);
  T.num_edge_points = num_edge_points;
  T.quantization_error = deg2rad(LiDAR_opts.properties.az_resolution) * target_distance;
  T.RMSE = sqrt(norm(estimated_vertices - original_pc.object_list.object_vertices_mat_h, 'fro').^2 / 4);
  T.RMSE_percentage = T.RMSE / target_distance * 100;
  gt_H_LT = original_pc.object_list.H;
  est_H_LT = inv(solver.H_final);
  T.geo_dis = norm(Log_SE3(gt_H_LT / est_H_LT));
  T.geo_rot = rad2deg(norm(Log_SO3(gt_H_LT(1:3, 1:3) / est_H_LT(1:3, 1:3))));
  T.trans_error = norm(gt_H_LT(1:3, 4) - est_H_LT(1:3, 4));
  T.trans_error_percentage = T.trans_error / target_distance * 100;
  T.iterations = n_iter;
  T.max_rel_gap = max(abs(gaps));
  T.solver_seconds = solver.computation_time;
end
