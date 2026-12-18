fs = dir(fullfile(pwd,'runs','_dev','dash','root','**','*.view.mat'));
for i=1:numel(fs)
  S = load(fullfile(fs(i).folder, fs(i).name)); disp(fs(i).name); disp(fieldnames(S)');
  chk(S, '');
end
function chk(s, p)
  if isstruct(s)
    for k=1:numel(s), f = fieldnames(s);
      for j=1:numel(f), chk(s(k).(f{j}), [p '.' f{j}]); end, end
  elseif iscell(s)
    e = cellfun(@(x) (ischar(x)||isstring(x)) && isempty(strtrim(char(x))), s(:));
    if numel(s)>3 && nnz(e)>0, fprintf('%s: cell %d, empty strings %d\n', p, numel(s), nnz(e)); end
    for j=1:min(numel(s),400), if isstruct(s{j}) || iscell(s{j}), chk(s{j}, p); end, end
  end
end
