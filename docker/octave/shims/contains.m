function tf = contains(str, pattern, varargin)
  % Octave shim for MATLAB contains() on char arrays / cellstr.
  ignore_case = false;
  for k = 1:2:numel(varargin)
    if strcmpi(varargin{k}, 'IgnoreCase')
      ignore_case = logical(varargin{k+1});
    end
  end
  if ~iscell(pattern)
    pattern = {pattern};
  end
  if iscell(str)
    tf = cellfun(@(s) contains(s, pattern, 'IgnoreCase', ignore_case), str);
    return
  end
  str = char(str);
  tf = false;
  for k = 1:numel(pattern)
    p = char(pattern{k});
    if ignore_case
      hit = ~isempty(strfind(lower(str), lower(p)));
    else
      hit = ~isempty(strfind(str, p));
    end
    tf = tf || hit;
  end
end
