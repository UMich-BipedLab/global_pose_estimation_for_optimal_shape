function gpe_setup_paths()
  % Octave path set-up equivalent to the "Add dependencies" block of
  % estimate_pose_of_optimal_target.m (without the CVX check of
  % global_sim3_solver/setup.m, since CVX is replaced by SeDuMi).
  % GPE_REPO and GPE_DEPS default to the locations used in the image.
  repo = getenv('GPE_REPO');
  if isempty(repo), repo = '/opt/gpe'; end
  deps = getenv('GPE_DEPS');
  if isempty(deps), deps = '/opt/deps'; end
  here = fileparts(mfilename('fullpath'));
  warning('off', 'all');
  addpath(genpath(fullfile(deps, 'matlab_utils')));
  g = fullfile(deps, 'global_sim3_solver');
  addpath(genpath(fullfile(g, 'solvers')));
  addpath(fullfile(g, 'geometry'), fullfile(g, 'lib'), fullfile(g, 'data'), ...
          fullfile(g, 'mMath'), g);
  addpath(genpath(fullfile(deps, 'lidar_simulator')));
  addpath(fullfile(deps, 'sedumi'));
  addpath(fullfile(repo, 'data'));
  addpath(repo);
  % Octave compatibility layer goes first on the path.
  addpath(fullfile(here, 'shims'));
  addpath(fullfile(here, 'patches'));
end
