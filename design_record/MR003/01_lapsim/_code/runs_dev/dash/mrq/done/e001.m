disp(datetime('now'));
fs = dir(fullfile(pwd,'runs','_dev','dash','root','**','*.view.mat'));
for i=1:numel(fs)
  S = load(fullfile(fs(i).folder, fs(i).name)); disp(fs(i).name);
  vv = fieldnames(S); V = S.(vv{1}); if isfield(V,'V'), V = V.V; end
  tn = fieldnames(V);
  for j=1:numel(tn)
    t = V.(tn{j});
    if istable(t) || iscell(t)
      c = t; if istable(c), c = table2cell(c); end
      e = cellfun(@(x) (ischar(x)||isstring(x)) && strlength(strtrim(string(x)))==0, c);
      n = cellfun(@(x) isnumeric(x) && any(isnan(x(:))), c);
      fprintf('  %s: %dx%d empty %d nan %d\n', tn{j}, size(c,1), size(c,2), nnz(e), nnz(n));
    end
  end
end
