% e017 (task 3 prep): which rp fields evaluateActuationR reads (transmission angle, misalignment, pivot-load cap, lever, motion ratio band), and how the rod point is defined (pushrod on the lower arm?)
S17 = struct(); S17.f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11\evaluateActuationR.m'; t = splitlines(string(fileread(S17.f))); fprintf('%d lines\n', numel(t));
h = find(contains(t, {'transm', 'misalign', 'pivotLoad', 'leverM', 'mrBand', 'motionRatio', 'lower.', 'upper.', 'pullrod', 'Pullrod', 'pushrodArm', 'rp.'}) & ~startsWith(strtrim(t), '%'));
u = unique(regexp(strjoin(t(h), ' '), 'rp\.[A-Za-z0-9_]+', 'match')); fprintf('rp fields: %s\n', strjoin(u, ' '));
for j = h(contains(t(h), {'transm', 'pullrod', 'Pullrod', 'lower.', 'pushrodArm'}))', s = strtrim(t(j)); fprintf('%d: %s\n', j, extractBefore(s + " ", min(strlength(s) + 1, 200))); end
w = which('rankedActuationVariables'); fprintf('%s\n', w); t2 = splitlines(string(fileread(w))); fprintf('%s\n', strjoin(t2(1:min(30, end)), newline));
