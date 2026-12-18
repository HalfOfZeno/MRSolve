f = which('bfeR3Solve'); disp(f);
if isempty(f), f = fullfile('runs', '_dev', 'frame', 'bfeR3Solve.m'); end
s = splitlines(string(fileread(f))); fprintf('%d lines\n', numel(s));
i = find(contains(s, 'ieMargin') | contains(s, 'ko.ie') | contains(s, 'clr') | contains(s, 'filterMargin') | contains(s, 'capsule', 'IgnoreCase', true) | contains(s, 'function '));
keep = false(numel(s), 1); for k = i', keep(max(1, k - 2):min(numel(s), k + 3)) = true; end
for k = find(keep)', fprintf('%4d: %s\n', k, extractBefore(s(k) + " ", min(strlength(s(k)) + 1, 330))); end
Q = load(fullfile('runs', '_dev', 'frame2', 'r6_final_clear.mat')); c = Q.Rc.clear;
disp(c(61:end, {'member', 'cls', 'tube', 'ieMargin_mm', 'ieCapsule'}));
disp(Q.Rc.info);
