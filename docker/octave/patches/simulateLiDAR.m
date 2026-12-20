function [objects, LiDAR_points, all_points] = simulateLiDAR(objects, boundary, LiDAR_opts)
    % Octave patch of lidar_simulator/simulateLiDAR.m: MATLAB string arrays
    % ["rotating-head", "solid-state"] become one char row in Octave, so the
    % mechanism is selected by its index (1: rotating head, 2: solid state).
    if LiDAR_opts.mechanism.type == 1
        [objects, LiDAR_points, all_points] = simulateRotatingHeadLiDAR(objects, boundary, LiDAR_opts);
    elseif LiDAR_opts.mechanism.type == 2
        [objects, LiDAR_points, all_points] = simulateSimpleSolidStateLiDAR(objects, boundary, LiDAR_opts);
    else
        error("No such type of LiDAR supported.")
    end
end
