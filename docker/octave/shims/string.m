function s = string(x)
  % Octave shim for MATLAB string(): Octave has no string class, so this
  % returns a char array (numbers are converted with num2str).
  if ischar(x)
    s = x;
  elseif iscellstr(x)
    s = char(x);
  elseif isnumeric(x) || islogical(x)
    s = num2str(x);
  else
    s = char(x);
  end
end
