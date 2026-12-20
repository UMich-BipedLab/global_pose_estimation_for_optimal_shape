function correspondences = findLineAsCorrespondence(opts, original_pc, template_lines, axes_h) %#ok<INUSD>
  % Octave copy of findLineAsCorrespondence.m (repository root), reduced to
  % the configuration used for the paper (num_per_point = 1, mode 1 =
  % closest template line, no debug plots). The original preallocates with
  % repmat(Point2Line(), ...), which Octave cannot do for classdef objects;
  % here the array grows by indexed assignment instead.
  assert(opts.ncorrespondences.num_per_point == 1, 'only num_per_point = 1');
  num_points = size(original_pc.object_list.points_mat, 2);
  num_lines = size(template_lines.line, 2);
  for i = 1:num_points
    point = Point(original_pc.object_list.centered_points(1:3, i));
    best = 0;
    if opts.ncorrespondences.mode == 1
      best_dis = 1e5;
      for j = 1:num_lines
        dis = template_lines.line(j).distSq(point);
        if dis < best_dis
          best_dis = dis;
          best = j;
        end
      end
    else
      best_dis = -1;
      for j = 1:num_lines
        dis = template_lines.line(j).distSq(point);
        if dis > best_dis
          best_dis = dis;
          best = j;
        end
      end
    end
    correspondences(i) = Point2Line(point, template_lines.line(best)); %#ok<AGROW>
  end
end
