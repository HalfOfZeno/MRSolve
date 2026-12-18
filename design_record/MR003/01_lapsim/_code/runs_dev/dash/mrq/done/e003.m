fs = dir(fullfile(pwd,'runs','_dev','dash','root','**','*.view.mat'));
for i=1:numel(fs)
  S = load(fullfile(fs(i).folder, fs(i).name)); disp(fs(i).name);
  q = {{S, ''}}; nE = 0; nT = 0;
  while ~isempty(q)
    s = q{1}{1}; p = q{1}{2}; q(1) = [];
    if isstruct(s)
      for k=1:numel(s), f = fieldnames(s); for j=1:numel(f), q{end+1} = {s(k).(f{j}), [p '.' f{j}]}; end, end
    elseif iscell(s)
      for j=1:min(numel(s),600), x = s{j};
        if ischar(x) || isstring(x), nT = nT+1; if isempty(strtrim(char(x))), nE = nE+1; if nE<15, fprintf('  empty string at %s{%d}\n', p, j); end, end
        elseif iscell(x) || isstruct(x), q{end+1} = {x, p}; end
      end
    end
  end
  fprintf('  strings %d, empty %d\n', nT, nE);
end
