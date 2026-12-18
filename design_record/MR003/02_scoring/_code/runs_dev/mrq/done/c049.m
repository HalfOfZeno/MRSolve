D = [dir(fullfile(R0,'runs','_dev','dash','mrq','done','*.m')); dir(fullfile(R0,'runs','_dev','mass','mrq','done','*.m')); dir(fullfile(R0,'runs','_dev','mex','mrq','done','*.m')); dir(fullfile(R0,'runs','_dev','cadpack','tabs','*.m')); dir(fullfile(R0,'runs','_dev','tabs','*.m'))];
for f = 1:numel(D)
    p = fullfile(D(f).folder, D(f).name); s = fileread(p);
    if contains(s, 'tabCheck(') || contains(s, 'tab_design') || contains(s, 'tabs.csv')
        L = splitlines(string(s)); fprintf('%s: %d lines, %d chars; tabCheck( %d, tab_design %d, tabs.csv %d, r61 %d, car5 %d, load( %d\n', strrep(p, R0, ''), numel(L), strlength(s), count(s, 'tabCheck('), count(s, 'tab_design'), count(s, 'tabs.csv'), count(s, 'r61'), count(s, 'car5'), count(s, 'load('));
        for j = 1:min(numel(L), 4), t = L(j); if strlength(t) > 200, t = extractBefore(t, 200) + " ..."; end, fprintf('     %s\n', t); end
    end
end
