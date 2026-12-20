function ring_noise_model = genLiDARNoiseModel(segmentation_type, LiDAR_opts)
    % Octave patch of lidar_simulator/genLiDARNoiseModel.m: select the
    % mechanism by index (MATLAB string arrays are char rows in Octave).
    if LiDAR_opts.mechanism.type == 1
        ring_noise_model = genRotatingHeadLiDARNoiseModel(segmentation_type, LiDAR_opts);
    elseif LiDAR_opts.mechanism.type == 2
        ring_noise_model = genSolidStateLiDARNoiseModel(segmentation_type, LiDAR_opts);
    else
        error("No such LiDAR type: %d", LiDAR_opts.mechanism.type)
    end
end
