% p007: engine mounts + diff carrier definition and checks (results in struct ED, saved to cadpack/engine_diff/ed_design.mat)
ED = struct(); isD = strcmp(kind, 'design'); nC = numel(cases); SFk = 1.5 + (1.15 - 1.5) * isD(:);   % per case
disc = @(c, r, n) polyshape(c(1) + r * cosd((0:n - 1) * 360 / n), c(2) + r * sind((0:n - 1) * 360 / n));
caps = @(a, b, r) polybuffer([a; b], 'lines', r);
dseg = @(P, a, b) vecnorm(P - (a + min(max(((P - a) * (b - a)') / ((b - a) * (b - a)'), 0), 1) .* (b - a)), 2, 2);
% ---------------- chain / eccentric
SPR = r61.I.S.engine.spr([1 3]); yCh = r61.I.S.engine.spr(2); DIF = [r61.I.S.diff.x r61.I.S.diff.z];
pch = 15.875; z1 = 13; z2 = 52; r1 = pch / (2 * sind(180 / z1)); r2 = pch / (2 * sind(180 / z2));
Lc = @(C) 2 * sqrt(C.^2 - (r2 - r1).^2) + r1 * (pi - 2 * asin((r2 - r1) ./ C)) + r2 * (pi + 2 * asin((r2 - r1) ./ C));
C0 = norm(DIF - SPR); ec = (DIF - SPR) / C0; en = -[-ec(2) ec(1)];   % en: perpendicular, down-forward
C60 = fzero(@(C) Lc(C) / pch - 60, C0); C60w = fzero(@(C) Lc(C) / pch - 60.6, C0); eE = 4; Cmid = 194.4; Bc = SPR + Cmid * ec;
th = 30:1:150; Pd = Bc + eE * (cosd(th') * ec + sind(th') * en); Cth = vecnorm(Pd - SPR, 2, 2);
thNew = interp1(Cth, th, C60); thW = interp1(Cth, th, C60w);
ED.chain = struct('SPR', SPR, 'DIF', DIF, 'yCh', yCh, 'r1', r1, 'r2', r2, 'C0', C0, 'links0', Lc(C0) / pch, 'C60', C60, 'C60w', C60w, 'e', eE, 'Cmid', Cmid, 'B', Bc, ...
    'Crange', [min(Cth) max(Cth)], 'thNew', thNew, 'thWorn', thW, 'PdNew', Bc + eE * (cosd(thNew) * ec + sind(thNew) * en), 'PdWorn', Bc + eE * (cosd(thW) * ec + sind(thW) * en), 'ec', ec, 'en', en);
fprintf('CHAIN  C0 %.2f (%.2f links)  60 links new C %.2f, 1%% worn C %.2f | bore centre B = [%.2f %.2f], e %.1f, C range %.2f..%.2f, theta new %.1f worn %.1f\n', C0, Lc(C0) / pch, C60, C60w, Bc, eE, min(Cth), max(Cth), thNew, thW);
fprintf('   diff centre new chain [%.2f %.2f], worn [%.2f %.2f], model [%.2f %.2f]\n', ED.chain.PdNew, ED.chain.PdWorn, DIF);
sb = (r2 - r1) / C0; cb = sqrt(1 - sb^2); n0 = [-ec(2) ec(1)]; if n0(2) < 0, n0 = -n0; end; npU = n0 * cb - ec * sb; tS = (DIF + r2 * npU) - (SPR + r1 * npU); tS = tS / norm(tS);
fprintf('   upper strand direction (x,z) [%.4f %.4f] = %.2f deg from horizontal\n', tS, atan2d(tS(2), tS(1)));
% ---------------- rear carrier profile (X,Z)
EC = [1526.1 511.2]; EL = [1505.1 253.5]; DHn = [1721.8 421.0]; DLn = [1729.3 68.7]; FH = [1684.0 418.0]; uL = (DLn - EL) / norm(DLn - EL); FL = DLn - 46 * uL;
tP = 8; wS = 16; Rr = 66; Rb = 50; yL = [71.9 79.9]; yR = [-126 -118]; rhoAl = 2.81e-6; EAl = 71.7e3; SyAl = 503; SuAl = 572;
pg0 = union([caps(EC, FH, wS), caps(FH, EL, wS), caps(EL, FL, wS), caps(EL, Bc, wS), disc(Bc, Rr, 90), disc(EL, 18, 36)]); pg0 = rmholes(pg0);
pg = subtract(pg0, disc(Bc, Rb, 90)); pgm = subtract(pg, union([disc(EC, 5.25, 24), disc(EL, 5, 24), disc(FH, 4.25, 24), disc(FL, 4.25, 24)]));
mPlate = area(pgm) * tP * rhoAl; mPlateL = mPlate - pi * 16^2 * 4 * rhoAl;
Ls = [norm(FH - EC), norm(EL - FH), norm(FL - EL)]; fprintf('PROFILE EC %s EL %s FH %s FL %s B %s | strip lengths top %.1f diag %.1f bottom %.1f (sum %.0f) | area %.0f mm2, mass R %.3f L %.3f kg\n', ...
    mat2str(EC), mat2str(EL), mat2str(FH), mat2str(round(FL, 1)), mat2str(round(Bc, 2)), Ls, sum(Ls), area(pgm), mPlate, mPlateL);
ED.cp = struct('EC', EC, 'EL', EL, 'FH', FH, 'FL', FL, 'B', Bc, 'DHn', DHn, 'DLn', DLn, 't', tP, 'w', 2 * wS, 'Rr', Rr, 'Rb', Rb, 'yL', yL, 'yR', yR, 'pg', pg, 'pg0', pg0, 'mass', [mPlateL mPlate], 'Ls', Ls);
% strips: FE leg forces (both sides)
legs = {'DHa__EC', 'DHb__ED'; 'DHa__ELa', 'DHb__ELb'; 'DLa__ELa', 'DLb__ELb'}; nmS = {'top EC-FH', 'diag FH-EL', 'bottom EL-FL'}; As = 2 * wS * tP; Is = 2 * wS * tP^3 / 12; eLap = 6;
for k = 1:3
    N = [G.(legs{k, 1}).N; G.(legs{k, 2}).N]; [Nc, ic] = max(max(-N, [], 1)); [~, sc] = max(-N(:, ic));
    uS = max(abs(N), [], 1)' / As ./ (SyAl ./ SFk); [us, iu] = max(uS);
    Pcr = pi^2 * EAl * Is / Ls(k)^2; LFE = G.(legs{k, 1}).L; PcrFE = pi^2 * EAl * Is / LFE^2;
    sec = Nc / As + Nc * eLap / (2 * wS * tP^2 / 6) / (1 - Nc / Pcr);
    fprintf('STRIP %-12s L %.0f (FE %.0f): Nc %.0f N [%s, side %d, %s] Pcr %.0f (FE length %.0f) -> buckling util (SF 2.0) %.2f (%.2f); axial util %.3f [%s]; secant e=6: %.0f MPa (allow %.0f)\n', ...
        nmS{k}, Ls(k), LFE, Nc, cases{ic}(1:20), sc, kind{ic}, Pcr, PcrFE, 2 * Nc / Pcr, 2 * Nc / PcrFE, us, cases{iu}(1:20), sec, SyAl / SFk(ic));
    ED.strip(k) = struct('name', nmS{k}, 'L', Ls(k), 'Nc', Nc, 'case', cases{ic}, 'kind', kind{ic}, 'Pcr', Pcr, 'ub', 2 * Nc / Pcr, 'ubFE', 2 * Nc / PcrFE, 'ua', us, 'sec', sec, 'secAllow', SyAl / SFk(ic));
end
% bearing reactions (statics, chain in plane yCh, plates at mid-planes)
Tc = r61.o.Q.chain_N; ymL = mean(yL); ymR = mean(yR); RL = Tc * (yCh - ymR) / (ymL - ymR); RR = Tc - RL; fprintf('BEARING  Tc %.0f N: left %.0f N, right %.0f N (plate mid-planes %.1f / %.1f, chain %.1f)\n', Tc, RL, RR, ymL, ymR, yCh);
ED.brg = struct('Tc', Tc, 'RL', RL, 'RR', RR);
% engine-bolt joints: in-plane force at each boss per case, lever arms, clamp
At10 = 58.0; Sp109 = 830; Fi = 0.75 * At10 * Sp109; Tq = 0.2 * 10e-3 * Fi; Dsp = 28; dh = 10.5; rk = (Dsp^2 + dh^2) / (8 * Dsp); Asp = pi / 4 * (Dsp^2 - dh^2); Zsp = pi * (Dsp^4 - dh^4) / (32 * Dsp);
fprintf('REAR BOLT M10 10.9: Fi %.0f N at %.0f Nm (K 0.2); spacer D28/d10.5: kern %.2f mm, A %.0f, Z %.0f; no-gap moment %.0f Nm, heel-toe %.0f Nm; slip (mu 0.15) %.0f N\n', Fi, Tq, rk, Asp, Zsp, Fi * rk / 1e3, Fi * 0.85 * Dsp / 2 / 1e3, 0.15 * Fi);
jn = {'EC', 'left upper', 2.0, 0; 'ELa', 'left lower', 5.6 + 4, 5.6; 'ED', 'right upper', 44.9 + 4, 44.9; 'ELb', 'right lower', 53.3 + 4, 53.3};
for k = 1:4
    F = NF.(jn{k, 1}); V = hypot(F(:, 1), F(:, 3)); if k == 2, V(4) = max(V(4), RL); end
    [Vr, ir] = max(V .* ~isD(:)); [Vd, id] = max(V .* isD(:)); arm = jn{k, 3}; Mr = Vr * arm / 1e3; Md = Vd * arm / 1e3;
    fprintf('JOINT %-11s (%s) arm %.1f: recurring V %.0f N [%s] M %.1f Nm (no-gap margin %.2f); rare V %.0f N [%s] M %.1f Nm (no-gap %.2f, heel-toe %.2f); |Fy| max %.0f N; bolt shear %.0f / %.0f MPa; spacer stress rare %.0f MPa\n', ...
        jn{k, 2}, jn{k, 1}, arm, Vr, cases{ir}(1:18), Mr, Fi * rk / 1e3 / Mr, Vd, cases{id}(1:18), Md, Fi * rk / 1e3 / Md, Fi * 0.85 * Dsp / 2e3 / Md, max(abs(F(:, 2))), Vr / 78.5, Vd / 78.5, Fi / Asp + Md * 1e3 / Zsp);
    ED.joint(k) = struct('name', jn{k, 2}, 'node', jn{k, 1}, 'arm', arm, 'Lsp', jn{k, 4}, 'Vr', Vr, 'caseR', cases{ir}, 'Mr', Mr, 'Vd', Vd, 'caseD', cases{id}, 'Md', Md, 'Fy', max(abs(F(:, 2))));
end
ED.rbolt = struct('Fi', Fi, 'Tq', Tq, 'rk', rk, 'Mgap', Fi * rk / 1e3, 'Mheel', Fi * 0.85 * Dsp / 2e3, 'Asp', Asp, 'Zsp', Zsp);
% frame-side bolts (M8): resultants of the legs at the frame nodes
fn = {'FH', {'DHa__EC', 'DHa__ELa'; 'DHb__ED', 'DHb__ELb'}; 'FL', {'DLa__ELa'; 'DLb__ELb'}};
for k = 1:2, Vm = zeros(nC, 1); Ym = Vm; c = fn{k, 2};
    for s = 1:size(c, 1), F = zeros(nC, 3); for q = 1:size(c, 2), F = F + G.(c{s, q}).F1; end; Vm = max(Vm, hypot(F(:, 1), F(:, 3))); Ym = max(Ym, abs(F(:, 2))); end
    [Vr, ir] = max(Vm .* ~isD(:)); [Vd, id] = max(Vm .* isD(:));
    fprintf('FRAME BOLT %s: recurring %.0f N [%s], rare %.0f N [%s]; |Fy| max %.0f N\n', fn{k, 1}, Vr, cases{ir}(1:18), Vd, cases{id}(1:18), max(Ym));
    ED.fbolt(k) = struct('name', fn{k, 1}, 'Vr', Vr, 'caseR', cases{ir}, 'Vd', Vd, 'caseD', cases{id}, 'Fy', max(Ym));
end
% ---------------- front tabs
tT = 12; SyS = 355; rhoS = 7.85e-6; AtF = 61.2; FiF = 0.75 * AtF * 600;
fs = struct('name', {'FT-R', 'FT-L'}, 'P', {[1200.3 -185.7 371.3], [1207.6 177.3 377.8]}, 'sg', {-1, 1}, 'M8', {[1218.1 -304.2 386], [1218.1 304.2 386]}, 'ME', {[1218.1 -304.2 300], [1218.1 304.2 300]}, ...
    'rs', {32, 38}, 'Rb', {11.6, 14}, 'stub', {'M8___EA', 'M8__EB'}, 'strut', {'ME___EA', 'ME__EB'}, 'node', {'EA', 'EB'});
for k = 1:2, f = fs(k); P2 = f.P([1 3]); us = (f.M8([1 3]) - P2) / norm(f.M8([1 3]) - P2); ut = (f.ME([1 3]) - P2) / norm(f.ME([1 3]) - P2);
    Ls2 = P2 + f.rs * us; Lt2 = P2 + 27 * ut; yo = f.P(2) + f.sg * tT;    % outer face
    a = (0:10:350)'; pts = [P2 + 20 * [cosd(a) sind(a)]; Ls2 + 20 * [cosd(a) sind(a)]; Lt2 + 17 * [cosd(a) sind(a)]]; h = convhull(pts(:, 1), pts(:, 2)); pgT = polyshape(pts(h(1:end - 1), 1), pts(h(1:end - 1), 2));
    mT = (area(pgT) - pi * 5.25^2) * tT * rhoS; LsP = [Ls2(1) yo Ls2(2)]; LtP = [Lt2(1) yo Lt2(2)];
    % bolt-insertion corridor: r 11 about the bolt axis, 45 mm outboard of the outer face
    q = linspace(0, 1, 200)'; ax = [f.P(1) yo f.P(3)] + q * [0 f.sg * 45 0]; A1 = LsP + q * (f.M8 - LsP); A2 = LtP + q * (f.ME - LtP);
    d1 = min(min(pdist2(ax, A1))) - 15.875 - 11; d2 = min(min(pdist2(ax, A2))) - 12.7 - 11;
    gS = G.(f.stub); gT = G.(f.strut); F = NF.(f.node); M = NM.(f.node);
    Mp = hypot(M(:, 1), M(:, 3)) / 1e3; rkF = ((2 * f.Rb)^2 + dh^2) / (8 * 2 * f.Rb); Mgap = FiF * rkF / 1e3; Mheel = FiF * 0.85 * f.Rb / 1e3; reff = 2 / 3 * (f.Rb^3 - 5.25^3) / (f.Rb^2 - 5.25^2);
    [Mpr, i1] = max(Mp .* ~isD(:)); [Mpd, i2] = max(Mp .* isD(:)); Vp = hypot(F(:, 1), F(:, 3));
    % tab sections: at the boss edge toward the stub / strut
    us3 = [us(1) 0 us(2)]; ut3 = [ut(1) 0 ut(2)]; Sx = f.P + f.Rb * us3; Sy_ = f.P + f.Rb * ut3;
    MS = gS.M2 + cross(repmat(f.P - Sx, nC, 1), gS.F2, 2); MT = gT.M2 + cross(repmat(f.P - Sy_, nC, 1), gT.F2, 2);
    sS = 6 * hypot(MS(:, 1), MS(:, 3)) / (40 * tT^2); sT = 6 * hypot(MT(:, 1), MT(:, 3)) / (34 * tT^2); [uS1, j1] = max(sS ./ (SyS ./ SFk)); [uT1, j2] = max(sT ./ (SyS ./ SFk));
    % welds (fillet leg 3 mm, throat 2.1)
    aw = 2.1; wd = [31.75 25.4]; gg = {gS, gT}; uw = [0 0]; jw = [0 0]; sw = [0 0];
    for q2 = 1:2, fl = gg{q2}.fl; Aw = pi * wd(q2) * aw; Zw = pi * wd(q2)^2 * aw / 4; sn = abs(fl(7, :)) / Aw + hypot(fl(11, :), fl(12, :)) / Zw; ta = 2 * hypot(fl(8, :), fl(9, :)) / Aw + abs(fl(10, :)) / (pi * wd(q2)^2 * aw / 2);
        se = sqrt(2 * sn.^2 + 3 * ta.^2)'; [uw(q2), jw(q2)] = max(se ./ (305 ./ SFk)); sw(q2) = se(jw(q2)); end
    fprintf('%s boss %s Rb %.1f: stub landing %s strut landing %s (car) | tab area %.0f mm2 mass %.3f kg | corridor clearance stub %.1f strut %.1f mm | stub CL length %.1f strut %.1f\n', f.name, mat2str(f.P), f.Rb, mat2str(round(LsP, 1)), mat2str(round(LtP, 1)), area(pgT), mT, d1, d2, norm(f.M8 - LsP), norm(f.ME - LtP));
    fprintf('   joint (Fi %.0f N assumed): M_perp recurring %.0f Nm [%s], rare %.0f Nm [%s]; no-gap %.0f Nm, heel-toe %.0f Nm; My max rec %.0f rare %.0f vs friction %.0f Nm; shear max rec %.0f rare %.0f vs slip %.0f N; |Fy| max %.0f N\n', ...
        FiF, Mpr, cases{i1}(1:18), Mpd, cases{i2}(1:18), Mgap, Mheel, max(abs(M(:, 2)) .* ~isD(:)) / 1e3, max(abs(M(:, 2)) .* isD(:)) / 1e3, 0.15 * FiF * reff / 1e3, max(Vp .* ~isD(:)), max(Vp .* isD(:)), 0.15 * FiF, max(abs(F(:, 2))));
    fprintf('   tab t %d: section to stub util %.2f (%.0f MPa) [%s, %s]; to strut util %.2f (%.0f MPa) [%s]; weld stub util %.2f (%.0f MPa) [%s, %s], strut util %.2f (%.0f MPa) [%s]\n', tT, uS1, sS(j1), cases{j1}(1:18), kind{j1}, uT1, sT(j2), cases{j2}(1:18), ...
        uw(1), sw(1), cases{jw(1)}(1:18), kind{jw(1)}, uw(2), sw(2), cases{jw(2)}(1:18));
    ED.ft(k) = struct('name', f.name, 'P', f.P, 'sg', f.sg, 'M8', f.M8, 'ME', f.ME, 'Rb', f.Rb, 'us', us, 'ut', ut, 'Ls', LsP, 'Lt', LtP, 'pg', pgT, 'mass', mT, 'corr', [d1 d2], 'Mpr', Mpr, 'caseMr', cases{i1}, 'Mpd', Mpd, 'caseMd', cases{i2}, ...
        'Mgap', Mgap, 'Mheel', Mheel, 'MyR', max(abs(M(:, 2)) .* ~isD(:)) / 1e3, 'MyD', max(abs(M(:, 2)) .* isD(:)) / 1e3, 'Mfric', 0.15 * FiF * reff / 1e3, 'VR', max(Vp .* ~isD(:)), 'VD', max(Vp .* isD(:)), 'Fy', max(abs(F(:, 2))), ...
        'uStub', uS1, 'sStub', sS(j1), 'caseStub', cases{j1}, 'uStrut', uT1, 'sStrut', sT(j2), 'caseStrut', cases{j2}, 'uw', uw, 'sw', sw, 'caseW', {cases(jw)}, 'yo', yo, 'Lstub', norm(f.M8 - LsP), 'Lstrut', norm(f.ME - LtP));
end
ED.FiF = FiF; ED.tT = tT;
save('runs\_dev\cadpack\engine_diff\ed_design.mat', 'ED');
