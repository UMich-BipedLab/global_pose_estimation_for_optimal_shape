function v = gpe_parse_list(s)
  % Parse "1:40", "21:2:39" or "1,2,15" into a row vector (no eval()).
  s = strtrim(s);
  if any(s == ':')
    p = str2double(strsplit(s, ':'));
    if numel(p) == 2
      v = p(1):p(2);
    else
      v = p(1):p(2):p(3);
    end
  else
    v = str2double(strsplit(s, ','));
  end
end
