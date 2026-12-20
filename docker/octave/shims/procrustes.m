function [d, Z, transform] = procrustes(X, Y, varargin)
  % Octave shim for MATLAB procrustes(X, Y, 'scaling', false,
  % 'reflection', false): rigid (Kabsch) fit of the rows of Y onto X.
  % Returns Z = Y*T + c and d = SSE(X, Z) / SSE(X, mean(X)).
  muX = mean(X, 1);
  muY = mean(Y, 1);
  X0 = X - muX;
  Y0 = Y - muY;
  [U, ~, V] = svd(Y0' * X0);
  D = eye(size(X, 2));
  D(end, end) = sign(det(U * V'));
  T = U * D * V';
  c = muX - muY * T;
  Z = Y * T + c;
  d = sum(sum((X - Z).^2)) / sum(sum(X0.^2));
  transform.T = T;
  transform.b = 1;
  transform.c = repmat(c, size(X, 1), 1);
end
