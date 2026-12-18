% mhbF05Cbracket.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e051): (1) r6.3c frame FE with the F05C front actuation (car hp = F05C) and the true-mass RB load cases (e049 LCn);
% (2) front rocker ear forces from F05C statics (pushrod + damper on the rocker, two bearings at p1 / p2) and the rocker bracket on BX-PU by the tab method (tabCheck, suite factors):
% plain ears, welded-saddle doubler (ASSUMPTION: t0,eff = t0 + td, OD + 2 td, lever from the doubler surface - the r6.3b pack's credit), and BX-PU at 31.75 x 2.108 (member change).
B5 = struct(); B5.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(B5.R0); addpath(fullfile(B5.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(B5.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(B5.R0, 'runs', '_dev', 'mhb'), '-begin');
addpath(fullfile(B5.R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2'), '-begin'); addpath(fullfile(B5.R0, 'runs', '_dev', 'cadpack', 'tabs_r6p3b'), '-begin'); rehash path;
C = getfield(load(fullfile(B5.R0, 'runs', '_dev', 'frame2', 'r6p3c_final.mat')), 'r63c'); r62 = getfield(load(fullfile(B5.R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62');
LCn = getfield(load(fullfile(B5.R0, 'runs', '_dev', 'mhb', 'final', 'e049_loads.mat'), 'LCn'), 'LCn'); hpC = getfield(load(fullfile(B5.R0, 'runs', '_dev', 'pullrod', 'F05C_seed.mat'), 'pr_hpS'), 'pr_hpS');
carX = r62.car; carX.geometry.hpFront = hpC; fprintf('F05C pivot %s axis %s\n', mat2str(hpC.bellcrank.pivot, 6), mat2str(hpC.bellcrank.axisDir, 4));
% ---- (1) FE
so = struct('chain', true, 'Sy', 305, 'aero', C.aero, 'cases', LCn, 'rackNode', 'RS', 'rel', C.rel); Q = bfeGussetCredit(mhbStrength(C.Ms, r62.I.S, carX, so)); Q0 = C.o.Q; F = bfeBuild(C.Ms);
gt = Q.gtable; isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'}); hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
fprintf('\nr6.3c + F05C + true-mass RB cases: FAIL %d | worst %.3f (%s) | hot ends %d (r6.3c issued: %d, worst %.3f)\n', nf, max(gt.utilG(isT)), gt.member{find(gt.utilG .* isT == max(gt.utilG(isT)), 1)}, hot, C.hot, C.o.worst);
for m = {'BX-PU', 'BX-PU_', 'BT-BX', 'BT_-BX', 'PL-PU', 'PL_-PU_', 'PU-RK', 'PU_-RK_', 'BT-PL', 'PL-PX'}, a = find(strcmp(gt.member, m{1}), 1); b = find(strcmp(Q0.gtable.member, m{1}), 1); if isempty(a), continue, end
    fprintf('  %-8s U %.3f (r6.3c issued %.3f) %s hot %d\n', m{1}, gt.utilG(a), Q0.gtable.utilG(b), gt.status{a}, gt.hotEnds(a)); end
ue = max(Q.utilEnd, [], 3); fprintf('  hot ends at PU / BX: '); for e = find(any(ue > 1, 2))', for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); if any(strcmp(F.names{ni}, {'PU', 'PU_', 'BX'})), fprintf('%s@%s %.2f; ', Q.lab{e}, F.names{ni}, ue(e, en)); end, end, end, end, fprintf('\n');
% ---- (2) rocker ear forces (left), design = x1.5 recurring / x1.15 rare
T = tabPickupLoads(carX, LCn); sf = 1.5 * strcmp(T.kind, 'ggv') + 1.15 * strcmp(T.kind, 'design');
TP = T(strcmp(T.pickup, 'FBCP_L'), :); TD = T(strcmp(T.pickup, 'FDCP_L'), :); fP = sf(strcmp(T.pickup, 'FBCP_L')); fD = sf(strcmp(T.pickup, 'FDCP_L'));
c = hpToCorner(hpC, rankedParams(carX, 'front'), 'front'); p1 = c.rocker.p1; p2 = c.rocker.p2; u = (p2 - p1) / norm(p2 - p1); Lb = norm(p2 - p1); RP = c.rocker.pushrod; RD = c.rocker.damper;
nC = height(TP); Ea = zeros(nC, 3); Eb = Ea;
for k = 1:nC
    Rch = [TP.Fx(k) TP.Fy(k) TP.Fz(k)] * fP(k); Feye = [TD.Fx(k) TD.Fy(k) TD.Fz(k)] * fD(k);   % forces ON THE CHASSIS (design): pivot resultant, damper eye
    Fdr = -Feye; Fp = -Rch - Fdr;                                                               % on the rocker: damper (two-force member) and pushrod
    Mx = cross(RP - p1, Fp) + cross(RD - p1, Fdr); Rb = cross(u, Mx) / Lb; Ra = -(Fp + Fdr) - Rb; ax = (Ra + Rb) * u'; Ra = Ra - (Ra * u') * u + ax / 2 * u; Rb = Rb - (Rb * u') * u + ax / 2 * u;
    Ea(k, :) = -Ra; Eb(k, :) = -Rb;                                                             % ear forces ON THE CHASSIS
end
fprintf('\nF05C rocker (design): pivot resultant max %.0f N | ear 1 (p1) max %.0f N | ear 2 (p2) max %.0f N | damper eye max %.0f N\n', max(vecnorm([TP.Fx TP.Fy TP.Fz] .* fP, 2, 2)), max(vecnorm(Ea, 2, 2)), max(vecnorm(Eb, 2, 2)), max(vecnorm([TD.Fx TD.Fy TD.Fz] .* fD, 2, 2)));
% ---- ear plates on BX-PU: tabCheck (single plate per ear, bolt in single shear, as the r6.2 pack's indicative ears)
e = find(strcmp(F.lab, 'BX-PU')); A0 = F.X(F.E(e, 1), :); B0 = F.X(F.E(e, 2), :); dt = (B0 - A0) / norm(B0 - A0); D0 = F.D(e); t00 = F.t(e);
mat = struct('fy', 305, 'fyw', 180, 'fub', 800, 'fy0', 180); E = {p1, Ea; p2, Eb}; best = [];
fprintf('\noption                       | ear 1: h  host  plate-max | ear 2: h  host  plate-max | added mass (2 ears, one side) kg\n');
for opt = 1:3
    switch opt, case 1, tl = 'plain ears'; TDL = 0; t0s = t00; case 2, tl = 'welded-saddle doubler'; TDL = [1.0 1.5 2.0 2.5 3.0]; t0s = t00; case 3, tl = 'BX-PU 31.75 x 2.108 (member)'; TDL = 0; t0s = 2.108; end
    for td = TDL, for tp = [3 4 5], for Lf = [40 50 60]
        Ut = zeros(2, 8); hh = zeros(2, 1); fa = zeros(2, 1);
        for j = 1:2
            X = E{j, 1}; s = max(0, min(norm(B0 - A0), (X - A0) * dt')); Fo = A0 + s * dt; nn = X - Fo; nn = nn - (nn * u') * u; nn = nn / norm(nn); hh(j) = norm(X - Fo) - D0 / 2; fa(j) = s;
            g = mat; g.u = u; g.n = nn; g.dt = dt; g.t = tp; g.d = 8; g.d0 = 8.2; g.e = 16; g.w = 32; g.Lf = Lf; g.h = hh(j) - td; g.z = tp; g.rc = 6.5; g.D0 = D0 + 2 * td; g.t0 = t0s + td;
            U = tabCheck(E{j, 2}, g); Ut(j, :) = [U.host U.bolt U.bearing U.tearout U.net U.weld U.root 0];
        end
        span = abs(fa(2) - fa(1)) + Lf + 30; mD = pi * (D0 + td) * td * span * 7.85e-6; mP = 2 * (Lf * (mean(hh) + 16) + 0.5 * pi * 16 ^ 2) * tp * 7.85e-6; mM = (opt == 3) * norm(B0 - A0) * 7.85e-6 * pi / 4 * ((31.75 ^ 2 - 27.534 ^ 2) - (31.75 ^ 2 - 29.2608 ^ 2));
        ok = all(Ut(:, 1:7) <= 1, 'all'); mt = mD + mP + mM;
        if ok && (isempty(best) || mt < best.m), best = struct('opt', tl, 'td', td, 't', tp, 'Lf', Lf, 'm', mt, 'U', Ut, 'h', hh, 'mD', mD, 'mP', mP, 'mM', mM); end
        if (td == TDL(1) && Lf == 60) || ok && td == TDL(1), fprintf('%-28s td %.1f t %d Lf %d | %5.1f %5.2f %5.2f | %5.1f %5.2f %5.2f | %.3f %s\n', tl, td, tp, Lf, hh(1), Ut(1, 1), max(Ut(1, 2:7)), hh(2), Ut(2, 1), max(Ut(2, 2:7)), mt, char(string(ok))); end
    end, end, end
end
if isempty(best), fprintf('NO option passes\n'); else, fprintf('\nLIGHTEST PASSING: %s, td %.1f, plate t %d, foot %d | ear h %.1f / %.1f | host %.2f / %.2f | plate checks max %.2f | mass %.3f kg per side (doubler %.3f, plates %.3f, member %.3f)\n', best.opt, best.td, best.t, best.Lf, best.h, best.U(1, 1), best.U(2, 1), max(best.U(:, 2:7), [], 'all'), best.m, best.mD, best.mP, best.mM); end
B5.best = best; B5.Ea = Ea; B5.Eb = Eb; B5.Q = Q; B5.p = [p1; p2]; B5.u = u; save(fullfile(B5.R0, 'runs', '_dev', 'mhb', 'final', 'e051_F05C_bracket.mat'), 'B5');
mrqStop = true;
