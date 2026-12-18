% b016: INSTALL the body / cooling / undertray code into the tracked tree (lead's approval relayed by the coordinator),
% after the shadow tests (b013: 10 / 10) and the reproduction (b008 R0: 575.000 / 605.7937 / 413.5713, times equal).
% Backup of every replaced file, tests (tests/aero, tests/scoring, tests/app), reproduction on the TRACKED code,
% restore on any failure. No commit.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); SC = fullfile(BD, 'code'); W_ = fullfile(BD, 'work');
stamp = char(datetime('now', 'Format', 'yyyyMMdd''T''HHmmss')); BK = fullfile(BD, ['backup_' stamp]); mkdir(BK);
logf = fullfile(BD, ['install_' stamp '.log']); lf = fopen(logf, 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(lf, varargin{:})];
% ---- 0. no other job may be using the tracked files
busy = {};
for qd = {'mhb', 'dash2', 'mrq'}
    hb = fullfile(R0_, 'runs', '_dev', qd{1}, 'mrq', 'heartbeat.txt'); if strcmp(qd{1}, 'mrq'), hb = fullfile(R0_, 'runs', '_dev', 'mrq', 'heartbeat.txt'); end
    if isfile(hb), w = strtrim(fileread(hb)); say('queue %s: %s\n', qd{1}, w); if startsWith(w, 'busy'), busy{end + 1} = qd{1}; end, end %#ok<SAGROW>
end
if ~isempty(busy), say('ABORT: queue(s) %s busy - nothing installed\n', strjoin(busy, ', ')); fclose(lf); return, end
% ---- 1. files
F = {'aeroVlmGround.m', 'aero'; 'aeroFloor.m', 'aero'; 'aeroFloorDefaults.m', 'aero'; 'aeroFloorShape.m', 'aero'; 'aeroFloorRules.m', 'aero';
     'aeroBodyDrag.m', 'aero'; 'aeroBodyDefaults.m', 'aero'; 'aeroCoolingCore.m', 'aero'; 'aeroCoolingDuct.m', 'aero'; 'aeroCoolingDefaults.m', 'aero';
     'aeroCoolingDesign.m', 'aero'; 'aeroMapParts.m', 'aero'; 'test_aero_body_floor_cooling.m', fullfile('tests', 'aero')};
installed = {}; replaced = {};
ok = true; msg = '';
try
    for k = 1:size(F, 1)
        dst = fullfile(R0_, F{k, 2}, F{k, 1});
        if isfile(dst), copyfile(dst, fullfile(BK, F{k, 1})); replaced{end + 1} = dst; say('backed up %s\n', dst); end %#ok<SAGROW>
        copyfile(fullfile(SC, F{k, 1}), dst); installed{end + 1} = dst; %#ok<SAGROW>
    end
    dd = fullfile(R0_, 'data', 'car', 'MR003'); dst = fullfile(dd, 'MR003_body_aero_r0.mat');
    if isfile(dst), copyfile(dst, fullfile(BK, 'MR003_body_aero_r0.mat')); replaced{end + 1} = dst; end
    copyfile(fullfile(W_, 'MR003_body_aero_r0.mat'), dst); installed{end + 1} = dst;
    writelines([{sprintf('backup %s: files replaced by install %s (empty = all files were new):', BK, stamp)}, replaced, {'installed:'}, installed], fullfile(BK, 'MANIFEST.txt'));
    say('installed %d files, replaced %d (backup %s)\n', numel(installed), numel(replaced), BK);
    % ---- 2. path: tracked code only (study helpers bodyBaseCar / bodyBuildCar from a helpers-only folder)
    rmpath(SC); HP = fullfile(W_, 'helpers'); if ~isfolder(HP), mkdir(HP); end
    copyfile(fullfile(SC, 'bodyBaseCar.m'), HP); copyfile(fullfile(SC, 'bodyBuildCar.m'), HP); addpath(HP); rehash; clear functions; %#ok<CLFUNC>
    w1 = which('aeroFloor'); say('which aeroFloor: %s\n', w1);
    if ~startsWith(w1, fullfile(R0_, 'aero')), error('install:path', 'aeroFloor does not resolve to the tracked aero folder'); end
    % ---- 3. tests
    T1 = runtests(fullfile(R0_, 'tests', 'aero')); say('tests/aero: %d passed, %d failed, %d incomplete\n', sum([T1.Passed]), sum([T1.Failed]), sum([T1.Incomplete]));
    T2 = runtests(fullfile(R0_, 'tests', 'scoring')); say('tests/scoring: %d passed, %d failed, %d incomplete\n', sum([T2.Passed]), sum([T2.Failed]), sum([T2.Incomplete]));
    T3 = runtests(fullfile(R0_, 'tests', 'app')); say('tests/app: %d passed, %d failed, %d incomplete\n', sum([T3.Passed]), sum([T3.Failed]), sum([T3.Incomplete]));
    TT = [T1 T2 T3]; for k = find([TT.Failed]), say('FAIL %s\n', TT(k).Name); end
    if any([TT.Failed]), error('install:tests', '%d test(s) failed', sum([TT.Failed])); end
    % ---- 4. reproduction on the tracked code
    r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
    [cR, ~] = bodyBuildCar(car0, info0, struct('trace', tr)); SR = fsScoreCar(cR, ctx, 'qss');
    say('TRACKED R0 (body terms zeroed): capped %.3f uncapped %.4f FSG %.4f times %s\n', SR.pointsCapped.total, SR.pointsUncapped.total, SR.stretch.pointsCapped.total, mat2str(round(SR.times(:)', 3)));
    rep = abs(SR.pointsCapped.total - 575.00) < 0.006 && abs(SR.pointsUncapped.total - 605.794) < 0.0006 && abs(SR.stretch.pointsCapped.total - 413.571) < 0.0006 && all(abs(round(SR.times(:)', 3) - [3.824 4.779 69.095 66.895]) < 1e-9);
    if ~rep, error('install:repro', 'the tracked code does not reproduce 575.00 / 605.794 / 413.571'); end
    Lb = load(fullfile(W_, 'b015_BA1.mat')); [cB, ~] = bodyBuildCar(car0, info0, Lb.dzBA1); SB = fsScoreCar(cB, ctx, 'qss');
    say('TRACKED BA1: capped %.3f uncapped %.4f FSG %.4f times %s (shadow %.4f / %.4f / %.4f)\n', SB.pointsCapped.total, SB.pointsUncapped.total, SB.stretch.pointsCapped.total, mat2str(round(SB.times(:)', 3)), ...
        Lb.SBA1.pointsCapped.total, Lb.SBA1.pointsUncapped.total, Lb.SBA1.stretch.pointsCapped.total);
    if abs(SB.pointsUncapped.total - Lb.SBA1.pointsUncapped.total) > 1e-6, error('install:shadow', 'tracked BA1 differs from the shadow score'); end
    % the data file rebuilds the same maps without any study helper
    D_ = load(fullfile(R0_, 'data', 'car', 'MR003', 'MR003_body_aero_r0.mat')); m1 = aeroMapParts(info0.m0f, D_.MR003_body_aero_r0.P, 'full', 90, 'BA1');
    say('data-file map vs scored map: max |dClA| %.3g |dCoP| %.3g\n', max(abs(m1.ClA(:) - cB.aero.maps.full.ClA(:))), max(abs(m1.CoP(:) - cB.aero.maps.full.CoP(:))));
catch e
    ok = false; msg = e.message;
end
if ~ok
    say('INSTALL FAILED: %s -> restoring\n', msg);
    for k = 1:numel(installed)
        [~, n, x] = fileparts(installed{k}); b = fullfile(BK, [n x]);
        if isfile(b), copyfile(b, installed{k}); else, delete(installed{k}); end
    end
    rehash; say('RESTORED: %d file(s) removed / restored\n', numel(installed));
else
    say('INSTALL OK (no commit)\n');
end
fclose(lf);
