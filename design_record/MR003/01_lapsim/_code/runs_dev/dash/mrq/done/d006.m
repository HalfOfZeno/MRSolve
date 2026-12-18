for fn = {'stageScore', 'stageLayoutMass'}
    s = splitlines(string(fileread(which(fn{1})))); fprintf('===== %s (%d lines)\n', fn{1}, numel(s));
    i = find(startsWith(strtrim(s), 'function ')); 
    for k = i'
        nm = s(k); if contains(nm, 'definition') || contains(nm, 'Inputs') || contains(nm, 'inputs') || contains(nm, 'gate') || contains(nm, 'summ')
            j = i(find(i > k, 1)); if isempty(j), j = numel(s) + 1; end
            for q = k:min(j - 1, k + 45), fprintf('%4d: %s\n', q, extractBefore(s(q) + " ", min(strlength(s(q)) + 1, 260))); end
        end
    end
end
type(which('suiteRoot')); type(which('slRoot')); type(which('slHashFiles'));
help stageCache
% clean the unzip scratch (duplicates of runs/_dev/aero_revA; made by d001)
ex = fullfile(pwd, 'runs', '_dev', 'dash', '_ref'); if isfolder(ex), rmdir(ex, 's'); end, fprintf('scratch removed: %d\n', ~isfolder(ex));
d = dir(fullfile('runs', '*')); d = d([d.isdir]); fprintf('%s ', d.name); fprintf('\n');
T = RunStore().list(); disp(T(1:min(8, height(T)), {'runId', 'specId', 'solveline', 'status', 'nDone', 'nStages', 'pointsCapped', 'created'}));
