root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
D = [dir(fullfile(root,'runs','_dev','frame2','*.m')); dir(fullfile(root,'runs','_dev','frame','*.m')); dir(fullfile(root,'runs','_dev','mass','*.m')); dir(fullfile(root,'runs','_dev','cadpack','tabs','*.m')); dir(fullfile(root,'runs','_dev','mrq','done','c03*.m')); dir(fullfile(root,'runs','_dev','mrq','done','c02*.m'))];
pat = {'r6_inputs', 'LC5', 'frameLoadCasesFE', 'BCP', 'DCP', 'rocker', 'damper', 'actuation', 'hpFront', 'hpRear'};
for f = 1:numel(D)
    p = fullfile(D(f).folder, D(f).name); L = readlines(p); n = 0; first = true;
    for i = 1:numel(L)
        s = L(i); hit = false; for q = 1:numel(pat), if contains(s, pat{q}), hit = true; end, end
        if hit && n < 14
            if first, fprintf('\n=== %s (%d lines)\n', strrep(p, root, ''), numel(L)); first = false; end
            fprintf('%4d: %s\n', i, extractBefore(s + " ", min(strlength(s) + 1, 210))); n = n + 1;
        end
    end
end
w = whos; fprintf('\nworkspace: %s\n', strjoin({w.name}, ' '));
H = load(fullfile(root,'runs','_dev','cadpack','actuation','hp_F04G_R05B.mat')); disp(fieldnames(H)'); disp(H.hpFront); disp(H.hpRear);
try, disp(H.runs); catch, end
