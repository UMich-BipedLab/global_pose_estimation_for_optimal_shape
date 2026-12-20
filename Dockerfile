# Replication image for "Optimal Target Shape for LiDAR Pose Estimation"
# (Huang, Clark, Grizzle, RA-L 2022) in GNU Octave, without MATLAB.
#
# The default command reproduces Table I (noise-free simulation): the
# authors' LiDAR simulator generates UltraPuck scans of the optimal-shape
# target, edge points are extracted, and the authors' global SDP pose solver
# (CVX replaced by a direct SeDuMi call) estimates the pose; RMSE, e_t and
# e_r are compared with Table I and with the authors' bundled results CSV.
# It ends with "[demo] RESULT: PASS|FAIL". CPU only.
#
# Build:
#   docker build -t osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo .
# Run (13 Table I rows, about 8 minutes on 3 CPUs):
#   docker run --rm --cpus=3 osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
# All 40 noise-free poses (face-on and 20/30/30 deg, 2-40 m), keeping results.csv:
#   docker run --rm --cpus=3 -e GPE_TARGETS=1:40 -e GPE_OUT=/out -v "$PWD/out:/out" \
#     osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
#
# Dependencies (pinned): matlab_utils, global_sim3_solver and lidar_simulator
# from UMich-BipedLab, SeDuMi from sqlp. Octave compatibility shims and
# patched copies of a few dependency functions live in docker/octave/.
FROM gnuoctave/octave:9.4.0

ARG MATLAB_UTILS_COMMIT=74ff0a9
ARG SIM3_SOLVER_COMMIT=2c00f84917bd115c6e3c302ca52c1044d684547e
ARG LIDAR_SIM_COMMIT=0f72ba83cda3884396a8355dc42fac8ae17a38d1
ARG SEDUMI_COMMIT=daef0b7ee87c727a6d97bc1ca892f48b599166d7
ENV MAKEFLAGS=-j3 \
    GPE_REPO=/opt/gpe \
    GPE_DEPS=/opt/deps

WORKDIR /opt/deps
RUN git clone https://github.com/UMich-BipedLab/matlab_utils.git \
 && git -C matlab_utils checkout -q ${MATLAB_UTILS_COMMIT} \
 && git clone https://github.com/UMich-BipedLab/global_sim3_solver.git \
 && git -C global_sim3_solver checkout -q ${SIM3_SOLVER_COMMIT} \
 && git clone https://github.com/UMich-BipedLab/lidar_simulator.git \
 && git -C lidar_simulator checkout -q ${LIDAR_SIM_COMMIT} \
 && git clone https://github.com/sqlp/sedumi.git \
 && git -C sedumi checkout -q ${SEDUMI_COMMIT} \
 && rm -rf matlab_utils/.git global_sim3_solver/.git lidar_simulator/.git sedumi/.git \
 && cd sedumi && octave-cli --eval "install_sedumi -nopath"

WORKDIR /opt/gpe
COPY *.m ./
COPY data ./data
COPY paper_results/2021 ./paper_results/2021
COPY docker/octave ./docker/octave

RUN useradd -m -u 1000 -s /bin/bash gpe 2>/dev/null || useradd -m -s /bin/bash gpe
USER gpe
WORKDIR /home/gpe
CMD ["octave-cli", "--path", "/opt/gpe/docker/octave", "/opt/gpe/docker/octave/run_demo.m"]
