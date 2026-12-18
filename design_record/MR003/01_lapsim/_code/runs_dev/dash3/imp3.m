% imp3.m (22 Nov 2026, SHADOW runs/_dev/dash3) - MRSolve dashboard run 'import3' for MR003 car (d2): score + laps (d2), frame r6.3e record +
% per-case pickup loads, corners F05C + variant144 + RR5, intake / exhaust capsules rev H (the H2 capsule CSV was lost with the cloud workspace),
% aero package (r4 family attempted, rev A fallback), Monte Carlo (d2). Nothing tracked is edited: shadow code in dash3\code is put first on the path.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); C3 = fullfile(DD, 'code'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
addpath(C3, '-begin'); for k = {'frame', 'frame2'}, addpath(fullfile(R0, 'runs', '_dev', k{1})); end; rehash;
% ---- record files
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); c2 = L2.cM; save(fullfile(DD, 'MR003_d2_car.mat'), 'c2');
E = load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')); r63b = E.r63e; save(fullfile(DD, 'r6p3e_as_r63b.mat'), 'r63b');
K = load(fullfile(DD, 'd2data.mat')); H = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'actuation', 'hp_F04G_R05B.mat'));
nm = {'FPRO', 'FBCP', 'FBCPR', 'FBCDA', 'FDCP', 'TRI', 'TRO', 'RPRO', 'RBCP', 'RBCPR', 'RBCDA', 'RDCP'};
gp = @(h, n) pick(h, n); old = zeros(12, 3); new = old;
for i = 1:12, if nm{i}(1) == 'R', old(i, :) = gp(H.hpRear, nm{i}); new(i, :) = gp(K.hpR, nm{i}); else, old(i, :) = gp(H.hpFront, nm{i}); new(i, :) = gp(K.hpF, nm{i}); end, end
pts = table(nm', old, new, vecnorm(new - old, 2, 2), 'VariableNames', {'name', 'old_F04G_R05B', 'new_F05C_RR5', 'moved_mm'});
axs = table({'FBCP'; 'RBCP'}, [H.hpFront.bellcrank.axisDir; H.hpRear.bellcrank.axisDir], [K.hpF.bellcrank.axisDir; K.hpR.bellcrank.axisDir], ...
    [H.hpFront.bellcrank.halfSpan; H.hpRear.bellcrank.halfSpan], [K.hpF.bellcrank.halfSpan; K.hpR.bellcrank.halfSpan], ...
    'VariableNames', {'pivot', 'axis_old', 'axis_new', 'halfSpan_old', 'halfSpan_new'});
ck = H.check; ax = {'front', 'rear'}; lab = {'F05C', 'RR5'}; KK = {K.K.F, K.K.R};
for a = 1:2
    c = ck.(ax{a}); fn = fieldnames(c);
    for q = 1:numel(fn), v = c.(fn{q}); if isnumeric(v) && ~strcmp(fn{q}, 'nRows'), c.(fn{q}) = NaN(size(v)); end, end
    c.label = lab{a}; c.feasible = a == 1; c.violated = {}; c.nViolated = NaN; c.worstRow = 'clearance rows not imported (see runs/_dev/pullrod/F05C_seed_report.txt, runs/_dev/rearact5/RR5p_polish_report.txt)';
    if a == 2, c.gMax = 0.34; end, ck.(ax{a}) = c;
    m = ck.([ax{a} 'Metrics']); fm = fieldnames(m); for q = 1:numel(fm), if isnumeric(m.(fm{q})), m.(fm{q}) = NaN(size(m.(fm{q}))); end, end
    T_ = KK{a}; [~, i0] = min(abs(T_.wheelTravel_mm)); m.motionRatio = T_.MR(i0); m.progression = T_.MR(end) / T_.MR(1); m.bump = max(T_.wheelTravel_mm); m.droop = -min(T_.wheelTravel_mm);
    ck.([ax{a} 'Metrics']) = m;
end
hpFront = K.hpF; hpRear = K.hpR; if isfield(H.hpRear, 'driveshaft'), hpRear.driveshaft = H.hpRear.driveshaft; end
REC = struct('hpFront', hpFront, 'hpRear', hpRear, 'points', pts, 'axes', axs, 'check', ck); REC.runs = struct('F05C', 'issued 20 Nov 2026 (skeleton r6.3e POINT rows)', 'RR5', 'mhb e128 (runs/_dev/rearact5/RR5p_seed.mat), lead-accepted 21 Nov 2026', ...
    'layout', 'L04B', 'frame', 'r6.3e', 'rows', 'kinematics: runs/_dev/dash3/d2data.m');
save(fullfile(DD, 'hp_F05C_RR5.mat'), '-struct', 'REC');
% skeleton r6.3e with the RR5 rear actuation and variant144 tie-rod POINT rows (both sides)
sk = readlines('C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv'); sk = sk(strlength(sk) > 0);
for i = 1:12
    for sd = 'LR'
        p = new(i, :); if sd == 'R', p(2) = -p(2); end; nmS = [nm{i} '_' sd]; j = find(startsWith(sk, "POINT," + nmS + ","), 1);
        if isempty(j), continue, end; v = split(sk(j), ','); v(4:6) = compose('%.4f', p);
        v(7) = "dash3 22 Nov 2026: issued point (F05C / variant144 / RR5)"; sk(j) = strjoin(v(1:7), ',');
    end
end
sk(end + 1) = "META,dash3,r6.3e skeleton with the RR5 rear actuation (rearact5/issue, e128) and variant144 tie-rod POINT rows (runs/_dev/dash3/imp3.m, 22 Nov 2026)";
SK = fullfile(DD, 'MR003_frame_r6p3e_RR5_v144_skeleton.csv'); writelines(sk, SK);
% ---- the run
TF = fullfile(DD, 'MR003_d2_traces_dash.mat'); IEH = fullfile(R0, 'runs', '_dev', 'dash2', 'mr003a_ie_revH_inputs.mat'); A4 = fullfile(R0, 'runs', '_dev', 'aero_r4', 'r4');
fso = struct('frameFile', fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat'), 'skeletonFile', SK, 'membersFile', '', 'tabsFile', '', ...
    'pickupLoadsFile', fullfile(R0, 'runs', '_dev', 'mhb', 'final', 'r6p3e_pickup_loads_by_case.csv'), 'tabsDocFile', '', 'scoreFile', '', 'consoleFile', '');
so = struct('layoutMass', struct('frameFile', fullfile(DD, 'r6p3e_as_r63b.mat'), 'carFile', fullfile(DD, 'MR003_d2_car.mat'), 'verifyFile', '', 'partsFile', '', 'notesFile', ''), ...
    'score', struct('tracesFile', TF, 'car', 'd2'), 'lapTraces', struct('tracesFile', TF, 'car', 'd2'), 'frameStructure', fso, ...
    'aeroPackage', struct('skeletonFile', SK, 'indexFile', fullfile(A4, 'aero_map_MR003_r4_index.csv'), 'geometryFile', fullfile(A4, 'MR003_aero_geometry_r4.csv')), ...
    'intakeExhaust', struct('skeletonFile', SK, 'clearFile', '', 'ieFile', IEH), 'cornersPack', struct('hpFile', fullfile(DD, 'hp_F05C_RR5.mat'), 'verifyFile', '', 'skeletonFile', SK, 'docFile', ''), ...
    'cadPackage', struct('packageDir', 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package'), ...
    'monteCarlo', struct('mcFile', fullfile(RD, 'mc_mr003_d2.mat'), 'note', 'MC of car (d2), mhb/rad/mc_mr003_d2.m (dash3 e134)'));
run3 = [];
for attempt = 1:2
    try
        run3 = runSolveline(struct('id', 'MR003A'), 'import3', struct('registry', 'importStages', 'stageOpts', so, 'quiet', true));
        fprintf('attempt %d: RUN %s status %s\n', attempt, run3.runId, run3.status);
        for k = 1:numel(run3.stages), s = run3.stages(k); fprintf('  %-14s %-10s | %s\n', s.name, s.status, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end
        bad = {run3.stages(~ismember({run3.stages.status}, {'done', 'cached'})).name};
    catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); bad = {'(error)'}; end
    if isempty(bad), break, end
    fprintf('not done: %s -> aero package back to its rev A defaults (skeleton kept)\n', strjoin(bad, ', ')); so.aeroPackage = struct('skeletonFile', SK);
end
if ~isempty(run3), writelines(string(run3.runId), fullfile(DD, 'run_id_import3.txt')); end
% ---- every page hidden (component tree only)
if ~isempty(run3)
    try
        app1 = MRSolve(RunStore(), run3.runId, '', struct('visible', false)); fprintf('banner: %s\n', app1.bannerText());
        for key = MRSolve.IMPLEMENTED
            app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); pp = P1.panel; nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
            a_ = findall(pp, 'Type', 'axes'); nA = 0; for q = 1:numel(a_), nA = nA + ~isempty(a_(q).Children); end
            t_ = findall(pp, 'Type', 'uitable'); nT = 0; for q = 1:numel(t_), nT = nT + ~isempty(t_(q).Data); end
            fprintf('page %-14s | axes with content %d of %d | tables with rows %d of %d | note "%s"\n', key{1}, nA, numel(a_), nT, numel(t_), nt);
        end
        delete(app1);
    catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end, end
    cmd = sprintf('cd(''%s''); setup; addpath(''%s'', ''-begin''); app = MRSolve([], ''%s'');', R0, C3, run3.runId); writelines(string(cmd), fullfile(DD, 'launch_import3.txt')); fprintf('launch: %s\n', cmd);
end
disp('imp3 DONE');
function p = pick(h, n)
switch n
    case {'FPRO', 'RPRO'}, p = h.pushrod.inboardOnArm;
    case {'FBCP', 'RBCP'}, p = h.bellcrank.pivot;
    case {'FBCPR', 'RBCPR'}, p = h.bellcrank.pushrodArmPoint0;
    case {'FBCDA', 'RBCDA'}, p = h.bellcrank.damperArmPoint0;
    case {'FDCP', 'RDCP'}, p = h.damper.chassisPoint;
    case 'TRI', p = h.tie.inner0;
    case 'TRO', p = h.tie.outer0;
end
p = p(:)';
end
