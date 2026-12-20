function [ring, ordered_ring] = parseLiDARStruct(LiDAR_structure, prefix, num_beam)
  % Octave copy of matlab_utils parseLiDARStruct.m: the field name is built
  % with char concatenation instead of convertCharsToStrings(prefix) + ...
  num_beam_from_struct = numel(fieldnames(LiDAR_structure.elevation_struct));
  if num_beam ~= num_beam_from_struct
    error('Inconsistent beam number: in structure %i; user specified %i', ...
          num_beam_from_struct, num_beam);
  end
  ring(num_beam).angle = struct();
  for i = 0:num_beam-1
    key = [char(prefix) num2str(i)];
    ring(i+1).angle = LiDAR_structure.elevation_struct.(key);
    ring(i+1).height = LiDAR_structure.height.(key);
    ring(i+1).ring = num2str(i);
  end
  [~, idx] = sort([ring.angle]);
  ordered_ring = ring(idx);
end
