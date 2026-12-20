function r = normrnd(mu, sigma, varargin)
  % Minimal Octave shim for normrnd (statistics package not installed).
  if isempty(varargin)
    sz = size(mu + sigma);
  elseif numel(varargin) == 1
    sz = varargin{1};
    if isscalar(sz), sz = [sz sz]; end
  else
    sz = [varargin{:}];
  end
  r = mu + sigma .* randn(sz);
end
