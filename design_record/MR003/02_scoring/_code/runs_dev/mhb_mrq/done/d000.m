% d000: where does the K floor of the r6 sizing come from; which sizer functions exist
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); MH = fullfile(R0, 'runs', '_dev', 'mhb'); addpath(MH, '-begin');
dd = [dir(fullfile(F2, '*.m')); dir(fullfile(R0, 'runs', '_dev', 'frame', '*.m')); dir(fullfile(R0, 'runs', '_dev', 'mrq', 'done', '*.m')); dir(fullfile(R0, 'structure', 'bfe', '*.m')); dir(fullfile(R0, 'opt', '*.m')); dir(fullfile(R0, 'docs', '*.md')); dir(fullfile(F2, '*.md'))];
pat = {'749', 'Kfloor', 'Kmin', 'K_floor', 'kFloor', 'stiffness floor', 'K floor', 'floorK', 'Kreq', 'K >= ', 'K>='};
for k = 1:numel(dd), fn = fullfile(dd(k).folder, dd(k).name); L = splitlines(string(fileread(fn))); hit = find(contains(L, pat)); n = 0;
    for j = hit', s = strtrim(L(j)); if strlength(s) > 230, p = regexp(s, strjoin(regexptranslate('escape', pat), '|'), 'once'); a = max(1, p - 90); s = extractBetween(s, a, min(strlength(s), a + 220)); end
        fprintf('%s:%d: %s\n', strrep(fn, R0, ''), j, s); n = n + 1; if n >= 4, break, end, end
end
d2 = dir(fullfile(F2, '*.m')); fprintf('frame2: %s\n', strjoin({d2.name}, ' ')); d3 = dir(fullfile(F2, '*.mat')); fprintf('frame2 mat: %s\n', strjoin({d3.name}, ' '));
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62; Ms = r62.Ms; T = Ms.members(~ismember(Ms.members.cls, {'engine', 'plate'}), {'a', 'b', 'mirror', 'cls', 'tube'}); disp(unique(T.cls)');
for k = 1:height(T), fprintf('%s-%s %s %s %s | ', T.a{k}, T.b{k}, T.mirror{k}, T.cls{k}, T.tube{k}); end, fprintf('\n');
try, type(which('fsPointsSensitivity')); catch, end
d4 = dir(fullfile(R0, 'runs', '_dev', '**', '*sens*')); for k = 1:min(numel(d4), 15), fprintf('%s\n', fullfile(d4(k).folder, d4(k).name)); end
