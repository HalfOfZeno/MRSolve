% st_issue.m (script; 21 Nov 2026, SHADOW runs/_dev/steer) - lead decision: adopt the e083 best feasible balanced steering (footwell >= 17) for r6.3e, PROVISIONAL
% until the ergonomics r2 foot / shin capsules. (1) re-check st_eval on the adopted point with the keep-out file ST_KO (default: the r6.3e cockpit file);
% (2) frame FE with the moved rack (RK / RS nodes follow the TRI X / Z shift) and the new TRI / TRO in hpFront (pass rules as r6.3e);
% (3) per-case chassis pickup loads and FRONT-LEFT UPRIGHT joint loads (upLoads.m = tabPickupLoads statics) on the new geometry vs r6.3e as issued;
% (4) steering hardpoint CSV. Outputs in runs/_dev/steer/issue (+ OneDrive r6p3e_transfer copies only when ST_ISSUE = true).
clear st_eval upLoads; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; OUTS = fullfile(ST, 'issue'); if exist('ST_TAG', 'var') && ~isempty(ST_TAG), OUTS = fullfile(OUTS, ST_TAG); end; if ~exist(OUTS, 'dir'), mkdir(OUTS); end
fid = fopen(fullfile(OUTS, 'st_issue_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
if exist('ST_KO', 'var') && ~isempty(ST_KO)
    Kt = readtable(ST_KO, 'TextType', 'char', 'CommentStyle', '#', 'Delimiter', ','); K = struct('id', {}, 'type', {}, 'p1', {}, 'p2', {}, 'r', {}, 'margin', {});
    for k = 1:height(Kt), K(end + 1) = struct('id', Kt.id{k}, 'type', Kt.type{k}, 'p1', [Kt.x1(k) Kt.y1(k) Kt.z1(k)], 'p2', [Kt.x2(k) Kt.y2(k) Kt.z2(k)], 'r', Kt.r_mm(k), 'margin', Kt.margin_mm(k)); end %#ok<SAGROW>
    STB.K = K; say('keep-out file: %s (%d capsules)\n', ST_KO, numel(K));
else, say('keep-out file: r6.3e cockpit MR003_footwell_keepout.csv (%d capsules)\n', numel(STB.K)); end
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00);
Z3 = load(fullfile(ST, 'st_solve3.mat')); j3 = find(strcmp({Z3.MX.test}, 'no relaxation, footwell >= 17 (r6.3e) balanced'), 1); m3 = Z3.MX(j3); v = [m3.TRI([1 3 2]) m3.TRO];
if exist('ST_V', 'var') && ~isempty(ST_V), m3.TRI = ST_V(1:3); m3.TRO = ST_V(4:6); v = [m3.TRI([1 3 2]) m3.TRO]; say('POINT OVERRIDE (ST_V): TRI %s TRO %s\n', mat2str(m3.TRI, 8), mat2str(m3.TRO, 8)); end
pm = @(t, m) say('%-30s Ack FL %5.1f %% (mean %5.1f) | bump RMS %.3f, toe@+30 %+.3f | tie %4.1f deg (off-axis %3.0f N) | clr %5.2f (%s) | keep-out %6.1f | head r %.1f ear r %.1f | suite viol %d\n  TRI %s TRO %s\n', ...
    t, m.ackFL, m.ackMean, m.bumpRMS, m.toe30, m.tie, m.offAxis_N, m.clr, m.clrName, m.ko, m.rHead, m.rEar, m.nViol, mat2str(m.TRI, 8), mat2str(m.TRO, 8));
for km = [17 10 0]
    [~, cin, m] = st_eval(v, STB, struct('koMargin', km, 'tieMax', 10)); pm(sprintf('adopted, footwell >= %d: %s', km, fsb(max(cin) <= 1e-3)), m);
end
[~, ~, m0] = st_eval([STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer], STB, struct('koMargin', 17, 'tieMax', 10)); pm('r6.3e as issued', m0);
% variant (coordinator 21 Nov): TRI Y FIXED at 144.75 (NARRco clevis pins, no rack-end extension); balanced J re-solve, same rows (footwell >= 17, tie <= 10)
Ov = struct('koMargin', 17, 'tieMax', 10); foV = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 900, 'MaxIterations', 120, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [130 300 150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-5);
lbV = [-166.72 240 144.75 v(4) - 60 v(5) - 30 v(6) - 60]; ubV = [-122.72 380 144.75 v(4) + 40 600 v(6) + 40]; mV = []; stV = {[v(1:2) 144.75 v(4:6)], [STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer], [v(1) v(2) - 15 144.75 v(4:6)]};
for q = 1:numel(stV)
    vq = fmincon(@(x) stObj(x, STB, Ov), stV{q}, [], [], [], [], lbV, ubV, @(x) stCon(x, STB, Ov), foV); [Jq, cq, mq] = st_eval(vq, STB, Ov); mq.feasible = max(cq) <= 1e-3; mq.J = Jq;
    if isempty(mV) || mq.feasible > mV.feasible || (mq.feasible == mV.feasible && Jq < mV.J), mV = mq; vV = vq; end
end
pm(sprintf('VARIANT TRI Y 144.75 balanced: %s J %.2f', fsb(mV.feasible), mV.J), mV); [Ja, ~, ma] = st_eval(v, STB, Ov);
say('  variant - adopted: Ack %+.1f %%, bump RMS %+.3f deg, tie %+.1f deg, frame clr %+.2f mm, keep-out %+.1f mm, J %+.2f (adopted J %.2f)\n', mV.ackFL - ma.ackFL, mV.bumpRMS - ma.bumpRMS, mV.tie - ma.tie, mV.clr - ma.clr, mV.ko - ma.ko, mV.J - Ja, Ja);
try, say('  rocker / links clearance: adopted %.2f (%s), variant %.2f (%s)\n', ma.rkClr, ma.rkName, mV.rkClr, mV.rkName); catch, end
say('  variant point: TRI %s TRO %s\n', mat2str(mV.TRI, 8), mat2str(mV.TRO, 8));
% ergonomics r2 footwell capsules (tapered, shoe incl., margin 10), both sides, full rack travel x heave
clear fwCheck; capsF = fullfile(ST, 'MR003_footwell_capsules_r2.csv'); FW = struct();
say('\nFOOTWELL r2 (ergonomics r2 capsules, margin 10; clearance < 0 = clash):\n  adopted (TRI Y 164.75):\n'); FW.adopted = fwCheck(v, STB, capsF, say);
say('  variant (TRI Y 144.75):\n'); FW.variant = fwCheck(vV, STB, capsF, say);
say('  r6.3e as issued:\n'); FW.asIssued = fwCheck([STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer], STB, capsF, say);
save(fullfile(OUTS, 'st_issue_fw.mat'), 'FW', 'mV', 'vV');
% ---------- (2) frame FE with the moved rack
addpath(fullfile(R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
E = getfield(load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); r62 = getfield(load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); ref = getfield(load(fullfile(R0, 'runs', '_dev', 'mhb', 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
hp = E.car.geometry.hpFront; sy = sign(hp.tie.inner0(2)); so_ = sign(hp.tie.outer0(2)); dR = [m3.TRI(1) - hp.tie.inner0(1), 0, m3.TRI(3) - hp.tie.inner0(3)];
say('\nhpFront.tie: inner0 %s -> %s | outer0 %s -> %s | rack shift %s mm (RK / RS follow)\n', mat2str(hp.tie.inner0, 8), mat2str(m3.TRI .* [1 sy 1], 8), mat2str(hp.tie.outer0, 8), mat2str(m3.TRO .* [1 so_ 1], 8), mat2str(dR, 5));
carS = E.car; hp.tie.inner0 = m3.TRI .* [1 sy 1]; hp.tie.outer0 = m3.TRO .* [1 so_ 1]; carS.geometry.hpFront = hp;
M = E.Ms; nd = M.nodes; ir = ismember(nd.name, {'RK', 'RS'}); nd.x(ir) = nd.x(ir) + dR(1); nd.z(ir) = nd.z(ir) + dR(3); M.nodes = nd;
fa = fieldnames(M.allNodes); for k = 1:numel(fa), if any(strcmp(fa{k}, {'RK', 'RS', 'RS_', 'RK_'})), M.allNodes.(fa{k}) = M.allNodes.(fa{k}) + dR; end, end
say('moved FE nodes: %s\n', strjoin(nd.name(ir)', ' '));
tg = {'r6.3e FINAL (as issued)', 'r6.3e + adopted steering'}; MM = {E.Ms, M}; CC = {E.car, carS}; res = struct();
for vv = 1:2
    F = bfeBuild(MM{vv}); so = struct('chain', true, 'Sy', 305, 'aero', E.aero, 'cases', E.cases, 'rackNode', 'RS', 'rel', E.rel); Q = bfeGussetCredit(mhbStrength(MM{vv}, r62.I.S, CC{vv}, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, E.rel)})); Mn = MM{vv}; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, E.rel(end - 2:end))}));
    gt = Q.gtable; isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'}); q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'});
    tube = ref.tubeKg + sum(7.85e-6 * F.A(q) .* F.L(q)) - ref.mnh; hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT); [wm, jw] = max(gt.utilG .* isT);
    ue = max(Q.utilEnd, [], 3); H = cell(0, 4); for e = find(any(ue > 1, 2))', jj = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(jj) || ~isT(jj), continue, end, for en = 1:2, if ue(e, en) > 1, H(end + 1, :) = {Q.lab{e}, en, ue(e, en), gt.status{jj}}; end, end, end %#ok<SAGROW>
    rk = contains(gt.member, 'RK') | contains(gt.member, 'RS'); rkS = strjoin(cellfun(@(a, b) sprintf('%s %.3f', a, b), gt.member(rk), num2cell(gt.utilG(rk)), 'UniformOutput', false)', ' | ');
    say('%s: tubes %.3f + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f | FAIL %d | worst %.3f (%s) | hot ends ungusseted %d\n  rack members: %s\n', tg{vv}, tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, wm, gt.member{jw}, ...
        nnz(~strcmp(H(:, 4), 'gusset')), rkS);
    res(vv).K = [T1.K T2.K]; res(vv).nf = nf; res(vv).H = H; res(vv).wm = wm;
end
P = struct('FAIL0', res(2).nf == 0, 'allHotGusseted', isempty(res(2).H) || all(strcmp(res(2).H(:, 4), 'gusset')), 'K_ge_r63d', res(2).K(1) >= 924.2 - 0.05 && res(2).K(2) >= 832.1 - 0.05); say('pass rules (adopted steering): %s\n', jsonencode(P));
% ---------- (3) pickup + upright loads
[T0, U0, fm0] = upLoads(E.car, E.cases); [TS, US, fmS] = upLoads(carS, E.cases);
say('\ncornerMemberForces output (first FL row, adopted): %s\n', strjoin(fmS, ' ; '));
fac = @(k) 1.5 * strcmp(k, 'ggv') + 1.15 * strcmp(k, 'design');
TS.factor = fac(TS.kind); TS.Fx_design = TS.Fx .* TS.factor; TS.Fy_design = TS.Fy .* TS.factor; TS.Fz_design = TS.Fz .* TS.factor; TS.F_design = TS.F_N .* TS.factor;
US.factor = fac(US.kind); US.Fx_design = US.Fx .* US.factor; US.Fy_design = US.Fy .* US.factor; US.Fz_design = US.Fz .* US.factor; US.F_design = US.F_N .* US.factor;
writetable(TS, fullfile(OUTS, 'r6p3e_steer_pickup_loads_by_case.csv')); writetable(US, fullfile(OUTS, 'MR003_front_upright_loads_r6p3e_steer.csv'));
U0.factor = fac(U0.kind); writetable(U0, fullfile(OUTS, 'MR003_front_upright_loads_r6p3e_asissued.csv'));
say('%d upright rows, %d cases | max |resid| %.3g N (statics closure)\n', height(US), numel(unique(US.case)), max(US.F_N(strcmp(US.joint, 'resid'))));
for jn = {'CP', 'UBJ', 'LBJ', 'TRO'}
    a = strcmp(U0.joint, jn{1}); b = strcmp(US.joint, jn{1}); [m0_, i0] = max(U0.F_N(a) .* U0.factor(a)); [mS_, iS] = max(US.F_design(b)); c0_ = U0.case(a); cS_ = US.case(b);
    say('  %-4s max design %7.0f N (%s) -> %7.0f N (%s)\n', jn{1}, m0_, c0_{i0}, mS_, cS_{iS});
end
for pk = {'TRI_L', 'FBCP_L', 'FLFAI_L', 'FUFAI_L'}
    a = strcmp(T0.pickup, pk{1}); b = strcmp(TS.pickup, pk{1}); say('  chassis %-8s max raw %6.0f -> %6.0f N\n', pk{1}, max(T0.F_N(a)), max(TS.F_N(b)));
end
% ---------- (4) hardpoints
fh = fopen(fullfile(OUTS, 'MR003_steering_hardpoints_r6p3e_steer.csv'), 'w');
fprintf(fh, '# MR003 r6.3e steering geometry adopted 21 Nov 2026 (lead): e083 best feasible balanced, footwell >= 17, PROVISIONAL until the ergonomics r2 foot / shin capsules. Car axes X rearward from the front axle, Y left, Z up, mm. SolidWorks _rh copies: Y_sw = -Y.\n');
fprintf(fh, 'point,x,y,z,was_x,was_y,was_z\n'); w0 = [STB.c0.tie.inner; STB.c0.tie.outer];
for sd = [1 -1], sfx = 'L'; if sd < 0, sfx = 'R'; end
    fprintf(fh, 'TRI_%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', sfx, m3.TRI .* [1 sd 1], w0(1, :) .* [1 sd 1]); fprintf(fh, 'TRO_%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', sfx, m3.TRO .* [1 sd 1], w0(2, :) .* [1 sd 1]);
end
fprintf(fh, 'RACK_AXIS_CENTRE,%.4f,0,%.4f,%.4f,0,%.4f\n', m3.TRI(1), m3.TRI(3), w0(1, 1), w0(1, 3)); fprintf(fh, 'RACK_SHIFT,%.4f,0,%.4f,0,0,0\n', dR(1), dR(3)); fclose(fh);
save(fullfile(OUTS, 'st_issue.mat'), 'm3', 'carS', 'M', 'res', 'P', 'TS', 'US', 'U0', 'dR');
if exist('ST_ISSUE', 'var') && ST_ISSUE
    d8 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\r6p3e_transfer';
    for f8 = {'MR003_steering_hardpoints_r6p3e_steer.csv', 'MR003_front_upright_loads_r6p3e_steer.csv', 'r6p3e_steer_pickup_loads_by_case.csv'}, copyfile(fullfile(OUTS, f8{1}), fullfile(d8, f8{1}), 'f'); end; say('ISSUED: transfer copies written\n');
else, say('not issued (ST_ISSUE false): outputs in %s only\n', OUTS); end
fclose(fid);

function s = fsb(b)
if b, s = 'FEAS'; else, s = 'infe'; end
end
function J = stObj(v, B, O)
[J, ~] = stCache(v, B, O);
end
function [c, ceq] = stCon(v, B, O)
[~, c] = stCache(v, B, O); ceq = [];
end
function [J, c, m] = stCache(v, B, O)
persistent lv lJ lc lm lO
if ~isempty(lv) && isequal(lv, v) && isequal(lO, O), J = lJ; c = lc; m = lm; return, end
[J, c, m] = st_eval(v, B, O); if ~isfinite(J), J = 1e3; end; c(~isfinite(c)) = 1e3; lv = v; lJ = J; lc = c; lm = m; lO = O;
end
