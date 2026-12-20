function [B, I] = maxk(A, k, dim)
  % Octave shim for MATLAB maxk (vectors and matrices along dim).
  if nargin < 3
    dim = find(size(A) ~= 1, 1);
    if isempty(dim), dim = 1; end
  end
  [S, J] = sort(A, dim, 'descend');
  idx = repmat({':'}, 1, ndims(A));
  idx{dim} = 1:min(k, size(A, dim));
  B = S(idx{:});
  I = J(idx{:});
end
