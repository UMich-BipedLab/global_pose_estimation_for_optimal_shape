function [d, Z, G, lam, time] = solve_dual_template(q, header)
  % Replacement for global_sim3_solver/solvers/SDP/solve_dual_template.m.
  %
  % The original states the Lagrangian dual of the rotation-constrained
  % quadratic program in CVX (SDP mode, solver SeDuMi, precision 'best'):
  %     maximize lam_g  s.t.  Z = Q_ + P(lam) >= 0   (10x10 PSD)
  % CVX does not run in GNU Octave, so the same SDP is passed to SeDuMi
  % directly. P(lam) is linear in the 22 dual variables (it is built by the
  % unchanged upstream build_penalizationMat), so it is assembled column by
  % column from unit vectors and given to SeDuMi in its dual form
  %     max b'y  s.t.  c - A'y in K,   c = vec(Q_), A'(:,i) = -vec(P(e_i)).
  if nargin < 2
    header = 'header_all';
  end
  if ~strcmp(header, 'header_all')
    error('solve_dual_template (Octave): only header_all is implemented');
  end
  if ~all(size(q.Q_) == [10 10])
    error('solve_dual_template (Octave): only the marginalized 10x10 case is implemented');
  end
  t_start = cputime;
  n = 22;
  dim = size(q.Q_, 1);
  At = zeros(dim * dim, n);
  for i = 1:n
    e = zeros(n, 1);
    e(i) = 1;
    Pi = build_penalizationMat(Clam_RCQP(e));
    At(:, i) = -reshape(symmetrize(Pi), [], 1);
  end
  c = reshape(symmetrize(q.Q_), [], 1);
  b = zeros(n, 1);
  b(n) = 1; % maximize lam_g (last entry of the stacked dual vector)
  K.s = dim;
  pars.fid = 0;
  pars.eps = 1e-12;
  [x, y, info] = sedumi(At', b, c, K, pars); %#ok<ASGLU>
  if info.pinf || info.dinf
    warning('SeDuMi reports infeasibility (pinf=%d, dinf=%d)', info.pinf, info.dinf);
  end
  lam = Clam_RCQP(y);
  Z = symmetrize(q.Q_ + build_penalizationMat(lam));
  G = reshape(x, dim, dim);
  d = y(n);
  time = cputime - t_start;
end
