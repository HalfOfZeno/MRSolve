% e018 (task 3 prep): pullrod support in the ranked actuation code; seed script; actuation fields of the F04G hp
t = splitlines(string(fileread(which('rankedActuationVariables')))); h = find(contains(t, {'upper', 'arm', 'isPull', 'pull'})); for j = h(:)', fprintf('RAV %d: %s\n', j, extractBefore(strtrim(t(j)) + " ", min(strlength(strtrim(t(j))) + 1, 220))); end
fprintf('RAV lines %d\n', numel(t));
for f = {'evaluateCornerR', 'rankedParams', 'hpToCorner', 'cornerToHp'}, w = which(f{1}); if isempty(w), continue, end, t = splitlines(string(fileread(w))); h = find(contains(t, {'pushrod.arm', 'isPull', 'pullrod'})); for j = h(:)', fprintf('%s %d: %s\n', f{1}, j, extractBefore(strtrim(t(j)) + " ", min(strlength(strtrim(t(j))) + 1, 200))); end, end
t = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\h11_seed.m'); fprintf('---- h11_seed.m\n%s\n', t(1:min(end, 2500)));
Z = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\hp_F04G_R05B.mat'); fprintf('hp vars: %s\n', strjoin(fieldnames(Z)', ' ')); hp = Z.hpFront; fprintf('hpFront fields: %s\n', strjoin(fieldnames(hp)', ' '));
for f = {'pushrod', 'rocker', 'damper', 'upper', 'lower'}, if isfield(hp, f{1}), fprintf('%s: %s\n', f{1}, jsonencode(hp.(f{1}))); end, end
