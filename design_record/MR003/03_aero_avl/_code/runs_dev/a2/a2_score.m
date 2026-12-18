% a2_score.m (script; 21 Nov 2026, SHADOW runs/_dev/a2; queue job) - ergonomics r1 package A2 vs r6.3e, NOTHING ISSUED:
%  (1) frame: r6.3e skeleton stretched (nodes with X > 780 moved +60 mm, as the ergonomics r1 pictures; RK / RS mount nodes to the forward rack X -284), beam FE with the
%      same load set (rear hardpoints / wing mounts +60, TRI X -284) and the r6.3e pass rules -> ESTIMATE (the new rack-mount tubes are the stretched PU-RK / RK-RS);
%  (2) mass / CG / weight split / yaw inertia (massProperties) with the +60 mm moves and the added parts [A rows below];
%  (3) lap-sim points and event times (fsScoreCar qss, FS2027_ctx_v2c) on the body-aero BA1 car: wheelbase 1610, rear hardpoints +60, aero parts rebuilt with
%      WB 1.610 (shadow copy of aero/aeroMapParts with WB as a parameter), rear wing +60, diffuser start / end +60 (floor stretched, its mass row follows).
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0_); A2D = fullfile(R0_, 'runs', '_dev', 'a2'); BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work');
addpath(fullfile(R0_, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'mhb'), '-begin'); addpath(fullfile(W_, 'helpers'), '-begin');
src = fileread(fullfile(R0_, 'aero', 'aeroMapParts.m')); n1 = numel(strfind(src, 'WB = 1.550;')); src = strrep(src, 'function m = aeroMapParts(', 'function m = aeroMapPartsWB('); src = strrep(src, 'WB = 1.550;', 'WB = getfield_or(P, ''WB'', 1.550);');
f_ = fopen(fullfile(A2D, 'aeroMapPartsWB.m'), 'w'); fwrite(f_, src); fclose(f_); addpath(A2D, '-begin'); rehash path; fid = fopen(fullfile(A2D, 'a2_score_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
say('aeroMapPartsWB: %d WB line(s) parameterised\n', n1);
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); r62 = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); ref = getfield(load(fullfile(R0_, 'runs', '_dev', 'mhb', 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
dX = 60; xCut = 780; rackX = -284;
% ---------- (1) frame FE
M = E.Ms; nd = M.nodes; sh = nd.x > xCut; nd.x(sh) = nd.x(sh) + dX; ir = ismember(nd.name, {'RK', 'RS'}); nd.x(ir) = rackX; M.nodes = nd;
fa = fieldnames(M.allNodes); for k = 1:numel(fa), v = M.allNodes.(fa{k}); if isnumeric(v) && numel(v) == 3, if any(strcmp(fa{k}, {'RK', 'RS', 'RS_'})), v(1) = rackX; elseif v(1) > xCut, v(1) = v(1) + dX; end, M.allNodes.(fa{k}) = v; end, end
say('stretched nodes: %d moved +%d (X > %d): %s | RK / RS to X %d\n', nnz(sh), dX, xCut, strjoin(nd.name(sh)', ' '), rackX);
carE = E.car; carA = carE; carA.geometry.hpRear = shiftHP(carE.geometry.hpRear, [dX 0 0]); carA.geometry.hpFront.tie.inner(1) = rackX; carA.geometry.wheelbase_m = carE.geometry.wheelbase_m + dX / 1000;
if isfield(carA.geometry, 'wheelbaseBallJoint_mm'), carA.geometry.wheelbaseBallJoint_mm = carA.geometry.wheelbaseBallJoint_mm + dX; end
aeroA = E.aero; aeroA.RW{2}(1) = aeroA.RW{2}(1) + dX; aeroA.RW{4}(1) = aeroA.RW{4}(1) + dX; aeroA.c(3) = aeroA.c(3) + dX;
res = struct(); tg = {'r6.3e FINAL', 'A2 stretched (estimate)'}; MM = {E.Ms, M}; CC = {carE, carA}; AA = {E.aero, aeroA};
for v = 1:2
    F = bfeBuild(MM{v}); so = struct('chain', true, 'Sy', 305, 'aero', AA{v}, 'cases', E.cases, 'rackNode', 'RS', 'rel', E.rel); Q = bfeGussetCredit(mhbStrength(MM{v}, r62.I.S, CC{v}, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, E.rel)})); Mn = MM{v}; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, E.rel(end - 2:end))}));
    gt = Q.gtable; isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'}); q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'});
    hoopL = sum(F.L(strcmp(F.cls(:), 'hoop')));
    tube = ref.tubeKg + sum(7.85e-6 * F.A(q) .* F.L(q)) - ref.mnh; hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT); [wm, jw] = max(gt.utilG .* isT);
    say('%s: tubes %.3f (+ hoop length %.0f mm in the hoop row) + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f Nm/deg | FAIL %d | worst %.3f (%s) | buckling %.3f\n', tg{v}, tube, hoopL, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, wm, gt.member{jw}, max(Q.table.buckling));
    res(v).tube = tube; res(v).hot = hot; res(v).K = [T1.K T2.K]; res(v).nf = nf; res(v).worst = wm; res(v).hoopL = hoopL;
end
say('A2 - r6.3e: frame %+.3f kg (tubes %+.3f, gussets %+.2f), K %+.1f / %+.1f Nm/deg [ESTIMATE: hoop arc lengths unchanged; the hoop row mass in tube_kg is the r6.3b reference value]\n', ...
    (res(2).tube + 0.08 * res(2).hot) - (res(1).tube + 0.08 * res(1).hot), res(2).tube - res(1).tube, 0.08 * (res(2).hot - res(1).hot), res(2).K - res(1).K);
% ---------- (2) + (3) mass and lap sim on the BA1 car
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dz = Lb.dzBA1; [cB, rB] = bodyBuildCar(car0, info0, dz); SB = Lb.SBA1;
F2 = dz.floor; F2.x_d = F2.x_d + dX / 1000; F2.x_e = F2.x_e + dX / 1000; [cA, rA] = bodyBuildCar(car0, info0, setfield(dz, 'floor', F2));
P = rA.P; P.WB = 1.550 + dX / 1000; P.rw.le_x = P.rw.le_x + dX / 1000;
cA.aero.maps.full = aeroMapPartsWB(info0.m0f, P, 'full', info0.hFW0, 'BA0'); cA.aero.maps.wings = aeroMapPartsWB(info0.m0w, P, 'wings', info0.hFW0, 'BA0');
mA = cA.aero.maps.full; iF = find(mA.hF_mm == 35); iR = find(mA.hR_mm == 45); stA = [mA.ClA(iF, iR) mA.CdA(iF, iR) mA.CoP(iF, iR)];
cA.geometry.wheelbase_m = cA.geometry.wheelbase_m + dX / 1000; cA.geometry.hpRear = shiftHP(cA.geometry.hpRear, [dX 0 0]); if isfield(cA.geometry, 'wheelbaseBallJoint_mm'), cA.geometry.wheelbaseBallJoint_mm = cA.geometry.wheelbaseBallJoint_mm + dX; end
mc = cA.mass.components; nm = {mc.name};
SH = {'Engine', 1; 'Driver', 1; 'Fuel', 1; 'Rear wing', 1; 'Radiator', 1; 'Electrics', 1; 'Exhaust', 1; 'Differential', 1; 'Half shafts', 1; 'Misc', 1; 'Wheel assembly RL', 1; 'Wheel assembly RR', 1; ...
      'Chassis frame', 0.55; 'Seat, pedals', 0.5; 'Undertray', 0.5; 'Suspension links', 0.5};   % share of +60 [A: frame 55 % of its length behind X 780; seat moves, pedals do not; body / floor stretched; rear half of the links]
for k = 1:size(SH, 1), j = find(strncmp(nm, SH{k, 1}, numel(SH{k, 1}))); for jj = j, mc(jj).x_mm = mc(jj).x_mm + dX * SH{k, 2}; end, if isempty(j), say('  mass row "%s" not found\n', SH{k, 1}); end, end
ADD = {'A2 frame stretch (6 cockpit tubes x 60 mm x 0.937 kg/m) [C ergo r1]', 0.34, 900, 0, 380; 'A2 steering column +158 mm [C ergo r1]', 0.14, -150, 0, 450; 'A2 lines / harness [A ergo r1]', 0.10, 800, 0, 250; 'A2 new RK / RS rack-mount tubes [A]', 0.15, -284, 0, 330};
for k = 1:size(ADD, 1), mc(end + 1) = mc(end); mc(end).name = ADD{k, 1}; mc(end).mass_kg = ADD{k, 2}; mc(end).x_mm = ADD{k, 3}; mc(end).y_mm = ADD{k, 4}; mc(end).z_mm = ADD{k, 5}; end %#ok<SAGROW>
cA.mass.components = mc;
mp = @(c) massSummary(c); PB_ = mp(cB); PA_ = mp(cA);
say('\nmass / CG: r6.3e (BA1 car) %.2f kg, CG X %.1f Z %.1f, front share %.4f, Izz %.2f kg m2 | A2 %.2f kg, CG X %.1f Z %.1f, front share %.4f, Izz %.2f kg m2 (massProperties fields: %s)\n', PB_.m, PB_.x, PB_.z, PB_.f, PB_.Izz, PA_.m, PA_.x, PA_.z, PA_.f, PA_.Izz, PA_.src);
say('static aero: r6.3e ClA %.4f CdA %.4f CoP %.4f | A2 ClA %.4f CdA %.4f CoP %.4f\n', rB.static, stA);
try, vB = carToVp(cB); vA = carToVp(cA); hn = [hairpinSteerNeed(vB.wheelbase, vB.trackFront, vB.overallWidthMm) hairpinSteerNeed(vA.wheelbase, vA.trackFront, vA.overallWidthMm)]; say('carToVp wheelbase %.1f -> %.1f\n', vB.wheelbase, vA.wheelbase);
    say('D.11.1.1.d hairpin: outer-wheel steer needed %.2f (WB 1550) -> %.2f deg (WB 1610); r6.3e outer lock 21.77 deg\n', hn); catch e, say('hairpin need: %s\n', e.message); end
t0 = tic; SA = fsScoreCar(cA, ctx, 'qss');
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
say('\nSCORE r6.3e (BA1 record): capped %.3f uncapped %.4f FSG %.4f | times %s\n', pts(SB), mat2str(round(SB.times(:)', 3)));
say('SCORE A2: capped %.3f uncapped %.4f FSG %.4f | times %s (%.0f s)\n  delta: capped %+.3f uncapped %+.3f FSG %+.3f | per event capped %s\n', pts(SA), mat2str(round(SA.times(:)', 3)), toc(t0), pts(SA) - pts(SB), mat2str(SA.pointsCapped.perEvent - SB.pointsCapped.perEvent, 4));
save(fullfile(A2D, 'a2_score.mat'), 'res', 'PA_', 'PB_', 'SA', 'stA'); fclose(fid);

function hp = shiftHP(hp, d)
f = fieldnames(hp);
for k = 1:numel(f)
    v = hp.(f{k});
    if isstruct(v), hp.(f{k}) = shiftHP(v, d);
    elseif isnumeric(v) && size(v, 2) == 3 && isempty(regexpi(f{k}, 'dir|axis|spin|normal|vec', 'once')), hp.(f{k}) = v + d;
    end
end
end
function s = massSummary(c)
mc = c.mass.components; m = [mc.mass_kg]; x = [mc.x_mm]; z = [mc.z_mm]; y = arrayfun(@(q) getfield_or(q, 'y_mm', 0), mc);
s.m = sum(m); s.x = sum(m .* x) / s.m; s.z = sum(m .* z) / s.m; s.f = 1 - s.x / (1000 * c.geometry.wheelbase_m);
s.Izz = sum(m .* (((x - s.x) / 1000).^2 + ((y - sum(m .* y) / s.m) / 1000).^2)); s.src = 'point masses (components)';
try, Pm = massProperties(c); fn = fieldnames(Pm); s.src = strjoin(fn(1:min(12, end))', ' '); if isfield(Pm, 'Izz'), s.Izz = Pm.Izz; elseif isfield(Pm, 'I'), s.Izz = Pm.I(3, 3); end, catch, end
end
