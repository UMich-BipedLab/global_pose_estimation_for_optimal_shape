function [correspondences, centroid_t, sim, H, dstar, f, gap] = ...
        solveRCQP(opts, correspondences, scaling)
  % Octave copy of global_sim3_solver/solveRCQP.m. The original scales the
  % points by `scaling` before solving and back afterwards via
  % transform([correspondences.point], ...). Octave cannot build that
  % classdef handle array, and the pose estimator always calls it with
  % scaling = 1, so the scaling must be 1 here and that step is skipped.
  assert(scaling == 1, 'Octave solveRCQP: only scaling = 1 is supported');
  q = compress_quadData(correspondences);
  [R, t, dstar, ~] = method_RCQP(correspondences, 'header_all');
  sim = SimPose(t, R, scaling);
  H = Pose(t, R);
  % transformPoints()/computeCentroid() preallocate with repmat on
  % classdef objects (unsupported in Octave); same quantity computed here:
  % centroid_t.point = mean of H applied to the correspondence points.
  acc = zeros(3, 1);
  for i = 1:numel(correspondences)
    acc = acc + R * correspondences(i).point.x + t;
  end
  centroid_t.point = Point(acc / numel(correspondences));
  f = q.eval(vec(H));
  gap = (f - dstar) / dstar;
  if ~opts.quite
    fprintf('Optimality gap is f^star-d^star=%E\n', gap);
  end
end
