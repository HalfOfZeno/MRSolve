% p011: FINAL engine mounts + diff carrier definition and checks (ED saved to cadpack/engine_diff/ed_design.mat). Needs G, NF, NM, cases, kind (ed_loads.mat), r61, ko5.
ED = struct(); isD = strcmp(kind, 'design'); nC = numel(cases); SFk = 1.5 + (1.15 - 1.5) * isD(:); out = 'runs\_dev\cadpack\engine_diff\';
disc = @(c, r, n) polyshape(c(1) + r * cosd((0:n - 1) * 360 / n), c(2) + r * sind((0:n - 1) * 360 / n));
caps = @(a, b, r) polybuffer([a; b], 'lines', r);
dseg = @(P, a, b) vecnorm(P - (a + min(max(((P - a) * (b - a)') / ((b - a) * (b - a)'), 0), 1) .* (b - a)), 2, 2);
% ---------------- chain / eccentric
SPR = r61.I.S.engine.spr([1 3]); yCh = r61.I.S.engine.spr(2); DIF = [r61.I.S.diff.x r61.I.S.diff.z];
pch = 15.875; z1 = 13; z2 = 52; r1 = pch / (2 * sind(180 / z1)); r2 = pch / (2 * sind(180 / z2));
Lc = @(C) 2 * sqrt(C.^2 - (r2 - r1).^2) + r1 * (pi - 2 * asin((r2 - r1) ./ C)) + r2 * (pi + 2 * asin((r2 - r1) ./ C));
C0 = norm(DIF - SPR); ec = (DIF - SPR) / C0; en = -[-ec(2) ec(1)];
C60 = fzero(@(C) Lc(C) / pch - 60, C0); C60w = fzero(@(C) Lc(C) / pch - 60.6, C0); C62 = fzero(@(C) Lc(C) / pch - 62, C0); eE = 4; Cmid = 194.4; Bc = SPR + Cmid * ec;
th = 30:1:150; Pd = Bc + eE * (cosd(th') * ec + sind(th') * en); Cth = vecnorm(Pd - SPR, 2, 2); thNew = interp1(Cth, th, C60); thW = interp1(Cth, th, C60w);
sb = (r2 - r1) / C0; cb = sqrt(1 - sb^2); n0 = [-ec(2) ec(1)]; if n0(2) < 0, n0 = -n0; end; npU = n0 * cb - ec * sb; npL = -n0 * cb - ec * sb;
ED.chain = struct('SPR', SPR, 'DIF', DIF, 'yCh', yCh, 'r1', r1, 'r2', r2, 'C0', C0, 'links0', Lc(C0) / pch, 'C60', C60, 'C60w', C60w, 'C62', C62, 'e', eE, 'Cmid', Cmid, 'B', Bc, 'Crange', [min(Cth) max(Cth)], 'thNew', thNew, 'thWorn', thW, ...
    'PdNew', Bc + eE * (cosd(thNew) * ec + sind(thNew) * en), 'PdWorn', Bc + eE * (cosd(thW) * ec + sind(thW) * en), 'Pd30', Pd(1, :), 'Pd150', Pd(end, :), 'ec', ec, 'en', en, 'npU', npU, 'npL', npL, 'strandDeg', atan2d(-(npU(1)), npU(2)));
% ---------------- rear carrier profile (X,Z)
EC = [1526.1 511.2]; EL = [1505.1 253.5]; DHn = [1721.8 421.0]; DLn = [1729.3 68.7]; FH = [1684.0 418.0]; uL = (DLn - EL) / norm(DLn - EL); FL = round(DLn - 46 * uL, 1);
tP = 8; wS = 16; Rr = 66; Rb = 50; yL = [75.9 83.9]; yR = [-126 -118]; rhoAl = 2.81e-6; EAl = 71.7e3; SyAl = 503; SuAl = 572;
pg0 = union([caps(EC, FH, wS), caps(FH, EL, wS), caps(EL, FL, wS), caps(EL, Bc, wS), disc(Bc, Rr, 90), disc(EL, 18, 36)]); pg0 = rmholes(pg0);
pg = subtract(pg0, disc(Bc, Rb, 90)); mPl = [area(subtract(pg, union([disc(EC, 5.25, 24), disc(EL, 5, 24), disc(FH, 4.25, 24), disc(FL, 4.25, 24)]))), area(subtract(pg, union([disc(EC, 7, 24), disc(EL, 7, 24), disc(FH, 4.25, 24), disc(FL, 4.25, 24)])))] * tP * rhoAl;
Ls = [norm(FH - EC), norm(EL - FH), norm(FL - EL)];
ED.cp = struct('EC', EC, 'EL', EL, 'FH', FH, 'FL', FL, 'B', Bc, 'DHn', DHn, 'DLn', DLn, 't', tP, 'w', 2 * wS, 'Rr', Rr, 'Rb', Rb, 'yL', yL, 'yR', yR, 'pg', pg, 'pg0', pg0, 'mass', mPl, 'Ls', Ls, 'area', area(pg));
legs = {'DHa__EC', 'DHb__ED'; 'DHa__ELa', 'DHb__ELb'; 'DLa__ELa', 'DLb__ELb'}; nmS = {'top EC-FH', 'diagonal FH-EL', 'bottom EL-FL'}; As = 2 * wS * tP; Is = 2 * wS * tP^3 / 12; eLap = 6;
for k = 1:3
    N = [G.(legs{k, 1}).N; G.(legs{k, 2}).N]; [Nc, ic] = max(max(-N, [], 1)); [~, sc] = max(-N(:, ic)); [Nt, it] = max(max(N, [], 1));
    uS = max(abs(N), [], 1)' / As ./ (SyAl ./ SFk); [us, iu] = max(uS); Pcr = pi^2 * EAl * Is / Ls(k)^2; sec = Nc / As + Nc * eLap / (2 * wS * tP^2 / 6) / (1 - Nc / Pcr);
    ED.strip(k) = struct('name', nmS{k}, 'L', Ls(k), 'LFE', G.(legs{k, 1}).L, 'Nc', Nc, 'case', cases{ic}, 'kind', kind{ic}, 'side', sc, 'Nt', Nt, 'caseT', cases{it}, 'Pcr', Pcr, 'ub', 2 * Nc / Pcr, 'ua', us, 'sec', sec, 'secAllow', SyAl / SFk(ic));
    fprintf('STRIP %-15s L %.0f: Nc %.0f N [%s, %s] Nt %.0f; Pcr %.0f -> buckling util %.2f; axial util %.3f; secant %.0f / %.0f MPa\n', nmS{k}, Ls(k), Nc, cases{ic}(1:20), kind{ic}, Nt, Pcr, 2 * Nc / Pcr, us, sec, SyAl / SFk(ic));
end
Tc = r61.o.Q.chain_N; ymL = mean(yL); ymR = mean(yR); RL = Tc * (yCh - ymR) / (ymL - ymR); RR = Tc - RL; ED.brg = struct('Tc', Tc, 'RL', RL, 'RR', RR, 'ymL', ymL, 'ymR', ymR);
At10 = 58.0; Sp109 = 830; Fi = 0.75 * At10 * Sp109; Tq = 0.2 * 10e-3 * Fi; Dsp = 28; dh = 10.5; rk = (Dsp^2 + dh^2) / (8 * Dsp); Asp = pi / 4 * (Dsp^2 - dh^2); Zsp = pi * (Dsp^4 - dh^4) / (32 * Dsp); Isp = pi * (Dsp^4 - dh^4) / 64;
ED.rbolt = struct('Fi', Fi, 'Tq', Tq, 'rk', rk, 'Mgap', Fi * rk / 1e3, 'Mheel', Fi * 0.85 * Dsp / 2e3, 'Asp', Asp, 'Zsp', Zsp, 'Isp', Isp, 'slip', 0.15 * Fi);
jn = {'EC', 'left upper', 4.0, 0; 'ELa', 'left lower', 9.6 + 4, 9.6; 'ED', 'right upper', 44.9 + 4, 44.9; 'ELb', 'right lower', 53.3 + 4, 53.3};
for k = 1:4
    F = NF.(jn{k, 1}); V = hypot(F(:, 1), F(:, 3)); VFE = V; if k == 2, V(4) = max(V(4), RL); end
    [Vr, ir] = max(V .* ~isD(:)); [Vd, id] = max(V .* isD(:)); arm = jn{k, 3}; Mr = Vr * arm / 1e3; Md = Vd * arm / 1e3;
    ED.joint(k) = struct('name', jn{k, 2}, 'node', jn{k, 1}, 'arm', arm, 'Lsp', jn{k, 4}, 'Vr', Vr, 'VrFE', max(VFE .* ~isD(:)), 'caseR', cases{ir}, 'Mr', Mr, 'Vd', Vd, 'caseD', cases{id}, 'Md', Md, 'Fy', max(abs(F(:, 2))), 'sSp', Fi / Asp + max(Mr, Md) * 1e3 / Zsp);
    fprintf('JOINT %-11s arm %.1f: rec V %.0f (FE %.0f) M %.1f Nm (no-gap %.2f); rare V %.0f M %.1f Nm (no-gap %.2f, heel-toe %.2f); Fy %.0f; spacer stress %.0f MPa\n', jn{k, 2}, arm, Vr, max(VFE .* ~isD(:)), Mr, Fi * rk / 1e3 / Mr, Vd, Md, Fi * rk / 1e3 / Md, Fi * 0.85 * Dsp / 2e3 / Md, max(abs(F(:, 2))), ED.joint(k).sSp);
end
fn = {'FH', {'DHa__EC', 'DHa__ELa'; 'DHb__ED', 'DHb__ELb'}; 'FL', {'DLa__ELa'; 'DLb__ELb'}};
for k = 1:2, Vm = zeros(nC, 1); Ym = Vm; c = fn{k, 2};
    for s = 1:size(c, 1), F = zeros(nC, 3); for q = 1:size(c, 2), F = F + G.(c{s, q}).F1; end; Vm = max(Vm, hypot(F(:, 1), F(:, 3))); Ym = max(Ym, abs(F(:, 2))); end
    [Vr, ir] = max(Vm .* ~isD(:)); [Vd, id] = max(Vm .* isD(:)); ED.fbolt(k) = struct('name', fn{k, 1}, 'Vr', Vr, 'caseR', cases{ir}, 'Vd', Vd, 'caseD', cases{id}, 'Fy', max(Ym));
    fprintf('FRAME BOLT %s: rec %.0f N [%s], rare %.0f N; Fy %.0f\n', fn{k, 1}, Vr, cases{ir}(1:18), Vd, max(Ym));
end
% ---------------- front tabs
tT = 10; SyS = 355; rhoS = 7.85e-6; AtF = 61.2; FiF = 0.75 * AtF * 600; C3 = ko5.cloud;
fs = struct('name', {'FT-R', 'FT-L'}, 'P', {[1200.3 -185.7 371.3], [1207.6 177.3 377.8]}, 'sg', {-1, 1}, 'M8', {[1218.1 -304.2 386], [1218.1 304.2 386]}, 'ME', {[1218.1 -304.2 300], [1218.1 304.2 300]}, ...
    'rs', {44, 40}, 'ang', {120, NaN}, 'sp', {0, 6}, 'Rb', {11.6, 14}, 'stub', {'M8___EA', 'M8__EB'}, 'strut', {'ME___EA', 'ME__EB'}, 'node', {'EA', 'EB'});
for k = 1:2, f = fs(k); P2 = f.P([1 3]); us = (f.M8([1 3]) - P2) / norm(f.M8([1 3]) - P2); if ~isnan(f.ang), us = [cosd(f.ang) sind(f.ang)]; end; ut = (f.ME([1 3]) - P2) / norm(f.ME([1 3]) - P2);
    Ls2 = P2 + f.rs * us; Lt2 = P2 + 27 * ut; yi = f.P(2) + f.sg * f.sp; yo = yi + f.sg * tT;
    a = (0:10:350)'; pts = [P2 + 20 * [cosd(a) sind(a)]; Ls2 + 20 * [cosd(a) sind(a)]; Lt2 + 17 * [cosd(a) sind(a)]]; h = convhull(pts(:, 1), pts(:, 2)); pgT = polyshape(pts(h(1:end - 1), 1), pts(h(1:end - 1), 2));
    mT = (area(pgT) - pi * 5.25^2) * tT * rhoS; LsP = [Ls2(1) yo Ls2(2)]; LtP = [Lt2(1) yo Lt2(2)];
    q = linspace(0, 1, 200)'; ax = [f.P(1) yo f.P(3)] + q * [0 f.sg * 45 0]; corr = [min(min(pdist2(ax, LsP + q * (f.M8 - LsP)))) - 15.875, min(min(pdist2(ax, LtP + q * (f.ME - LtP)))) - 12.7];
    o = f.sg * (C3(:, 2) - f.P(2)); rr = hypot(C3(:, 1) - P2(1), C3(:, 3) - P2(2)); in = isinterior(pgT, C3(:, 1), C3(:, 3)) & rr > f.Rb + 3.5 & o > -15; tabGap = f.sp - max(o(in)); mo = o > f.sp + tT + 0.5 & rr < 150;
    cS = min(dseg(C3(mo, :), LsP, f.M8)) - 15.875; cT = min(dseg(C3(mo, :), LtP, f.ME)) - 12.7;
    gS = G.(f.stub); gT = G.(f.strut); F = NF.(f.node); M = NM.(f.node);
    Mp = hypot(M(:, 1), M(:, 3)) / 1e3; rkF = ((2 * f.Rb)^2 + dh^2) / (8 * 2 * f.Rb); Mgap = FiF * rkF / 1e3; Mheel = FiF * 0.85 * f.Rb / 1e3; reff = 2 / 3 * (f.Rb^3 - 5.25^3) / (f.Rb^2 - 5.25^2);
    [Mpr, i1] = max(Mp .* ~isD(:)); [Mpd, i2] = max(Mp .* isD(:)); Vp = hypot(F(:, 1), F(:, 3));
    us3 = [us(1) 0 us(2)]; ut3 = [ut(1) 0 ut(2)]; Sx = f.P + f.Rb * us3; Sy_ = f.P + f.Rb * ut3;
    MS = gS.M2 + cross(repmat(f.P - Sx, nC, 1), gS.F2, 2); MT = gT.M2 + cross(repmat(f.P - Sy_, nC, 1), gT.F2, 2);
    sS = 6 * hypot(MS(:, 1), MS(:, 3)) / (40 * tT^2); sT = 6 * hypot(MT(:, 1), MT(:, 3)) / (34 * tT^2); [uS1, j1] = max(sS ./ (SyS ./ SFk)); [uT1, j2] = max(sT ./ (SyS ./ SFk));
    aw = 2.1; wd = [31.75 25.4]; gg = {gS, gT}; uw = [0 0]; jw = [0 0]; sw = [0 0];
    for q2 = 1:2, fl = gg{q2}.fl; Aw = pi * wd(q2) * aw; Zw = pi * wd(q2)^2 * aw / 4; sn = abs(fl(7, :)) / Aw + hypot(fl(11, :), fl(12, :)) / Zw; ta = 2 * hypot(fl(8, :), fl(9, :)) / Aw + abs(fl(10, :)) / (pi * wd(q2)^2 * aw / 2);
        se = sqrt(2 * sn.^2 + 3 * ta.^2)'; [uw(q2), jw(q2)] = max(se ./ (305 ./ SFk)); sw(q2) = se(jw(q2)); end
    ED.ft(k) = struct('name', f.name, 'P', f.P, 'sg', f.sg, 'M8', f.M8, 'ME', f.ME, 'Rb', f.Rb, 'rs', f.rs, 'sp', f.sp, 'us', us, 'ut', ut, 'Ls', LsP, 'Lt', LtP, 'pg', pgT, 'mass', mT, 'area', area(pgT), 'corr', corr, 'tabGap', tabGap, 'cStub', cS, 'cStrut', cT, ...
        'Mpr', Mpr, 'caseMr', cases{i1}, 'Mpd', Mpd, 'caseMd', cases{i2}, 'Mgap', Mgap, 'Mheel', Mheel, 'MyR', max(abs(M(:, 2)) .* ~isD(:)) / 1e3, 'MyD', max(abs(M(:, 2)) .* isD(:)) / 1e3, 'Mfric', 0.15 * FiF * reff / 1e3, ...
        'VR', max(Vp .* ~isD(:)), 'VD', max(Vp .* isD(:)), 'Fy', max(abs(F(:, 2))), 'uStub', uS1, 'sStub', sS(j1), 'caseStub', cases{j1}, 'kindStub', kind{j1}, 'uStrut', uT1, 'sStrut', sT(j2), 'caseStrut', cases{j2}, 'uw', uw, 'sw', sw, 'caseW', {cases(jw)}, ...
        'yi', yi, 'yo', yo, 'Lstub', norm(f.M8 - LsP), 'Lstrut', norm(f.ME - LtP), 'stubN', max(abs(gS.N)), 'strutN', max(abs(gT.N)));
    fprintf('%s: landing stub %s strut %s | area %.0f mass %.3f | corridor radius margin (r 11) stub %.1f strut %.1f | engine: tab gap %.1f stub %.1f strut %.1f | lengths %.0f %.0f\n', f.name, mat2str(round(LsP, 1)), mat2str(round(LtP, 1)), area(pgT), mT, corr - 11, tabGap, cS, cT, norm(f.M8 - LsP), norm(f.ME - LtP));
    fprintf('   joint: M_perp rec %.0f [%s] rare %.0f [%s]; no-gap %.0f heel-toe %.0f; My rec %.0f rare %.0f vs friction %.0f; V rec %.0f rare %.0f vs slip %.0f; Fy %.0f\n', Mpr, cases{i1}(1:18), Mpd, cases{i2}(1:18), Mgap, Mheel, ED.ft(k).MyR, ED.ft(k).MyD, ED.ft(k).Mfric, ED.ft(k).VR, ED.ft(k).VD, 0.15 * FiF, ED.ft(k).Fy);
    fprintf('   tab t %d: to stub util %.2f (%.0f MPa) [%s, %s]; to strut %.2f (%.0f); weld stub %.2f (%.0f MPa) [%s], strut %.2f (%.0f) [%s]\n', tT, uS1, sS(j1), cases{j1}(1:18), kind{j1}, uT1, sT(j2), uw(1), sw(1), cases{jw(1)}(1:18), uw(2), sw(2), cases{jw(2)}(1:18));
end
ED.FiF = FiF; ED.tT = tT;
% ---------------- clearances
cp = ED.cp; ch = ED.chain; K = ko5.rearKO; flg = subtract(disc(ch.B, 62, 90), disc(ch.B, 34, 60));
sol = struct('name', {'CP-L plate', 'CP-R plate', 'ECC-L flange', 'ECC-R flange'}, 'pg', {cp.pg, cp.pg, flg, flg}, 'y', {cp.yL, cp.yR, cp.yL(2) + [0 5], cp.yR(1) - [5 0]}, 'ex', {[cp.EC; cp.EL], [cp.EC; cp.EL], zeros(0, 2), zeros(0, 2)}, 'exr', {17, 17, 0, 0});
cl = struct('name', {'engine cloud', 'diff (r > 41 mm)', 'driven sprocket', 'chain belt', 'CV boots', 'half shafts'}, 'P', {ko5.cloud, K(1).P, K(2).P, K(3).P, vertcat(K(contains({K.name}, 'CV boot')).P), vertcat(K(contains({K.name}, 'half shaft')).P)}, 'r', {0, 0, 5, 8, 45, 15});
CLR = nan(numel(sol), numel(cl));
for s = 1:numel(sol), S = sol(s); [bx, bz] = boundary(S.pg);
    for c = 1:numel(cl), P = cl(c).P; if c == 2, P = P(hypot(P(:, 1) - ch.DIF(1), P(:, 3) - ch.DIF(2)) > 41, :); end
        if c == 1, for q = 1:size(S.ex, 1), P = P(hypot(P(:, 1) - S.ex(q, 1), P(:, 3) - S.ex(q, 2)) > S.exr, :); end, end
        [xl, zl] = boundingbox(S.pg); m = P(:, 2) > S.y(1) - 250 & P(:, 2) < S.y(2) + 250 & P(:, 1) > xl(1) - 150 & P(:, 1) < xl(2) + 150 & P(:, 3) > zl(1) - 150 & P(:, 3) < zl(2) + 150; P = P(m, :); if isempty(P), CLR(s, c) = Inf; continue, end
        dxz = inf(size(P, 1), 1); for i = 1:numel(bx) - 1, if any(isnan([bx(i) bx(i + 1)])), continue, end; dxz = min(dxz, dseg(P(:, [1 3]), [bx(i) bz(i)], [bx(i + 1) bz(i + 1)])); end
        dxz(isinterior(S.pg, P(:, 1), P(:, 3))) = 0; dy = max(0, max(S.y(1) - P(:, 2), P(:, 2) - S.y(2))); CLR(s, c) = min(hypot(dxz, dy) - cl(c).r);
    end
    fprintf('CLR %-13s Y %7.1f..%7.1f:', S.name, S.y); fprintf(' %6.1f', CLR(s, :)); fprintf('\n');
end
tb = {'spacer R upper', [1526.1 -74.1 511.2], [1526.1 -118 511.2], 14; 'spacer R lower', [1505.1 -65.7 253.5], [1505.1 -118 253.5], 14; 'spacer L lower', [1505.1 67.3 253.5], [1505.1 75.9 253.5], 14};
TC = zeros(size(tb, 1), 1); for k = 1:size(tb, 1), P = C3; if k < 3, P = P(P(:, 2) < tb{k, 2}(2) - 0.5, :); else, P = P(P(:, 2) > tb{k, 2}(2) + 0.5, :); end; TC(k) = min(dseg(P, tb{k, 2}, tb{k, 3})) - tb{k, 4}; fprintf('CLR %-14s engine %.1f mm\n', tb{k, 1}, TC(k)); end
lat = {'low L', [1689.3 255 159.8], [1729.3 64 68.7], 15.875, mean(cp.yL); 'high L', [1721.8 255 348.8], [1721.8 64 421], 12.7, mean(cp.yL); 'low R', [1689.3 -255 159.8], [1729.3 -116 68.7], 12.7, mean(cp.yR); 'high R', [1721.8 -255 348.8], [1721.8 -116 421], 12.7, mean(cp.yR)};
hole = {cp.FL, cp.FH, cp.FL, cp.FH}; LX = zeros(4, 4);
for k = 1:4, a = lat{k, 2}; b = lat{k, 3}; t = (lat{k, 5} - a(2)) / (b(2) - a(2)); p = a + t * (b - a); cs = abs(b(2) - a(2)) / norm(b - a); LX(k, :) = [p(1) p(3) lat{k, 4} / cs, norm(p([1 3]) - hole{k}) - 16 - lat{k, 4} / cs]; end
disp(round(LX, 1));
P = C3(isinterior(cp.pg0, C3(:, 1), C3(:, 3)), :); ED.engY = [max(P(:, 2)) min(P(:, 2))]; disp(ED.engY);
ED.CLR = CLR; ED.clNames = {cl.name}; ED.solNames = {sol.name}; ED.solY = vertcat(sol.y); ED.TC = TC; ED.tbNames = tb(:, 1); ED.LX = LX; ED.latNames = lat(:, 1);
save([out 'ed_design.mat'], 'ED'); copyfile('runs\_dev\mass\mrq\in\p011.m', [out 'engine_diff_design.m']);
