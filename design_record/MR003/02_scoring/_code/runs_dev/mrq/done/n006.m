% n006: road-holding sweeps on the linear full-car model (nvFullCarLinear): damper retune, unsprung mass, inerters (S3 parallel,
% S4 series, S5 series + centring spring), heave inerter, unsprung tuned mass damper, third spring; class A road (suite default) + class sweep
Vs = [10 15 20]; rdA = road; rdB = road; rdB.Phi0_m3 = 4e-6; rdL = road; rdL.Phi0_m3 = 0.25e-6;
ev3 = @(nv, rd) arrayfun(@(V) nvFullCarLinear(M1, V, rd, nv), Vs);
B0 = ev3(struct(), rdA); g0 = [B0.gripMean]; r0 = B0(2).ratio;
i0 = round(-M1.trvGrid0 / M1.trvGridD) + 1; ksw = M1.kwTab(i0, :); msc = M1.Ws / M1.g;
fprintf('corner data: ms %s kg, mu %s kg, ks %s N/m, kt %g, ride f %s Hz, hop f %s Hz\n', mat2str(round(msc, 1)), mat2str(round(M1.mu, 2)), mat2str(round(ksw)), M1.kt(1), mat2str(round(sqrt(ksw ./ msc) / 2 / pi, 2)), mat2str(round(sqrt((ksw + M1.kt) ./ M1.mu) / 2 / pi, 2)));
csb = B0(2).cs_Nspm; fprintf('baseline damping at the wheel (stat-lin, 15 m/s) %s N s/m: ride zeta %s, hop zeta %s\n', mat2str(round(csb)), mat2str(round(csb ./ (2 * sqrt(ksw .* msc)), 2)), mat2str(round(csb ./ (2 * sqrt((ksw + M1.kt) .* M1.mu)), 2)));
Kphi = (ksw(1) * M1.tF^2 / 2 + M1.KarbF) + (ksw(3) * M1.tR^2 / 2 + M1.KarbR); Cphi = csb(1) * M1.tF^2 / 2 + csb(3) * M1.tR^2 / 2; Kh = sum(ksw); Ch = sum(csb);
Kth = 2 * ksw(1) * M1.as^2 + 2 * ksw(3) * M1.bs^2; Cth = 2 * csb(1) * M1.as^2 + 2 * csb(3) * M1.bs^2;
fprintf('modal (suspension only, rigid tyre): heave f %.2f Hz zeta %.2f | pitch f %.2f zeta %.2f | roll f %.2f zeta %.2f ; K_phi %.0f N m/rad of which bars %.0f; four-corner floor K_h t^2/4 = %.0f (front) %.0f (rear) vs axle K_phi %.0f / %.0f\n', ...
    sqrt(Kh / M1.ms) / 2 / pi, Ch / (2 * sqrt(Kh * M1.ms)), sqrt(Kth / M1.Iyy) / 2 / pi, Cth / (2 * sqrt(Kth * M1.Iyy)), sqrt(Kphi / M1.Ixx) / 2 / pi, Cphi / (2 * sqrt(Kphi * M1.Ixx)), Kphi, M1.KarbF + M1.KarbR, ...
    2 * ksw(1) * M1.tF^2 / 4, 2 * ksw(3) * M1.tR^2 / 4, ksw(1) * M1.tF^2 / 2 + M1.KarbF, ksw(3) * M1.tR^2 / 2 + M1.KarbR);
pr = @(lb, R) fprintf('%-46s | d sigmaF @15 %+6.1f %+6.1f %% | grip %s | d grip %+.4f %% (F %+.4f R %+.4f) | cs %s | ride %s mm\n', lb, 100 * (R(2).ratio(1) / r0(1) - 1), 100 * (R(2).ratio(3) / r0(3) - 1), mat2str(round([R.gripMean], 5)), ...
    100 * mean([R.gripMean] - g0), 100 * mean([R.gripFront] - [B0.gripFront]), 100 * mean([R.gripRear] - [B0.gripRear]), mat2str(round(R(2).cs_Nspm([1 3]))), mat2str(round(R(2).rmsRide_mm, 2)));
pr('baseline (C12/R12, 10 clicks; class A road)', B0);
T = {}; add = @(T, lb, R, nv) [T; {lb, 100 * mean([R.gripMean] - g0), 100 * (R(2).ratio(1) / r0(1) - 1), 100 * (R(2).ratio(3) / r0(3) - 1), nv}];
sc = [0.1 0.15 0.2 0.3 0.4 0.5 0.75 1.5]; gs = zeros(size(sc));
for k = 1:numel(sc), nv = struct('csScale', sc(k)); R = ev3(nv, rdA); pr(sprintf('damper force x %.2f (conventional retune)', sc(k)), R); gs(k) = mean([R.gripMean]); T = add(T, sprintf('damper x %.2f', sc(k)), R, nv); end
[~, kb] = max(gs); scB = sc(kb); nvB = struct('csScale', scB); RB = ev3(nvB, rdA); fprintf('best conventional damping on this grid: x %.2f\n', scB);
for dm = [-1 -2], for s = [1 scB], nv = struct('csScale', s, 'dmu_kg', dm); R = ev3(nv, rdA); pr(sprintf('unsprung %+d kg per corner, damper x %.2f', dm, s), R); T = add(T, sprintf('unsprung %+d kg, damper x %.2f', dm, s), R, nv); end, end
for bb = [1 2 5 10 20], for s = [1 scB], nv = struct('layout', 'S3', 'b_kg', bb, 'csScale', s); R = ev3(nv, rdA); pr(sprintf('S3 parallel inerter %g kg, damper x %.2f', bb, s), R); T = add(T, sprintf('S3 b %g, damper x %.2f', bb, s), R, nv); end, end
scS = [0.15 0.25 0.4 0.6 1 1.5 2.5];
for bb = [25 50 100 200 400]
    best = -Inf; for s = scS, nv = struct('layout', 'S4', 'b_kg', bb, 'csScale', s); R = ev3(nv, rdA); if mean([R.gripMean]) > best, best = mean([R.gripMean]); Rk = R; nvk = nv; end, end
    pr(sprintf('S4 series inerter %g kg, best damper x %.2f', bb, nvk.csScale), Rk); T = add(T, sprintf('S4 b %g, damper x %.2f', bb, nvk.csScale), Rk, nvk);
end
for bb = [50 100 200], for kk = [2e3 5e3 10e3 20e3]
    best = -Inf; for s = scS, nv = struct('layout', 'S5', 'b_kg', bb, 'k1_Npm', kk, 'csScale', s); R = ev3(nv, rdA); if mean([R.gripMean]) > best, best = mean([R.gripMean]); Rk = R; nvk = nv; end, end
    pr(sprintf('S5 series %g kg + centring %g kN/m, damper x %.2f', bb, kk / 1000, nvk.csScale), Rk); T = add(T, sprintf('S5 b %g k1 %g, damper x %.2f', bb, kk, nvk.csScale), Rk, nvk);
end, end
for bb = [5 20 50], for s = [1 scB], nv = struct('csScale', s, 'heave', struct('b_kg', [bb bb])); R = ev3(nv, rdA); pr(sprintf('heave (third-element) inerter %g kg per wheel, damper x %.2f', bb, s), R); T = add(T, sprintf('heave inerter %g, damper x %.2f', bb, s), R, nv); end, end
fh = sqrt((ksw([1 3]) + M1.kt([1 3])) ./ M1.mu([1 3])) / 2 / pi;
for mm = [0.5 1 2], for zz = [0.1 0.2], for s = [1 scB], nv = struct('csScale', s, 'tmd', struct('m_kg', [mm mm], 'f_Hz', fh / (1 + mm / mean(M1.mu)), 'zeta', [zz zz])); R = ev3(nv, rdA); pr(sprintf('unsprung TMD %.1f kg zeta %.1f, damper x %.2f', mm, zz, s), R); T = add(T, sprintf('TMD %.1f kg zeta %.1f, damper x %.2f', mm, zz, s), R, nv); end, end, end
for hh = [20 57], for s = [1 scB], nv = struct('csScale', s, 'heave', struct('k_Npm', 1000 * [hh hh])); R = ev3(nv, rdA); pr(sprintf('third spring +%d N/mm per wheel both axles, damper x %.2f', hh, s), R); T = add(T, sprintf('third spring %d, damper x %.2f', hh, s), R, nv); end, end
nv = struct('csScale', scB, 'heave', struct('k_Npm', 1000 * [20 20], 'c_Nspm', [1500 1500])); R = ev3(nv, rdA); pr('third spring +20 N/mm + third damper 1.5 kN s/m per wheel', R); T = add(T, 'third spring 20 + damper 1500', R, nv);
% ---- road class sweep on the leading cases ----
[~, o] = sort(cell2mat(T(:, 2)), 'descend'); top = T(o(1:8), :);
for rr = {rdL, rdB}
    rd = rr{1}; Bq = ev3(struct(), rd); fprintf('--- road Phi0 = %.2g m^3: baseline grip %s ratio@15 %s\n', rd.Phi0_m3, mat2str(round([Bq.gripMean], 5)), mat2str(Bq(2).ratio, 3));
    for k = 1:size(top, 1), R = ev3(top{k, 5}, rd); fprintf('%-46s | grip %s | d grip %+.4f %%\n', top{k, 1}, mat2str(round([R.gripMean], 5)), 100 * mean([R.gripMean] - [Bq.gripMean])); end
    for nvq = {struct('csScale', scB), struct('layout', 'S3', 'b_kg', 5), struct('csScale', scB, 'dmu_kg', -2)}, R = ev3(nvq{1}, rd); fprintf('%-46s | grip %s | d grip %+.4f %%\n', jsonencode(nvq{1}), mat2str(round([R.gripMean], 5)), 100 * mean([R.gripMean] - [Bq.gripMean])); end
end
save(fullfile(NV, 'n006_roadholding.mat'), 'T', 'B0', 'g0', 'scB');
% ---- time-domain check of the parallel inerter hook on the suite's 36-state model (same road, 15 m/s, 300 m) ----
for bb = [5 20]
    c = carB; c.novel.inerterB_kg = [bb bb]; t0 = tic; Rq = maneuverRoughRoad(c, struct('V_mps', 15, 'distance_m', 300));
    Lq = nvFullCarLinear(M1, 15, road, struct('layout', 'S3', 'b_kg', bb));
    fprintf('36-state + parallel inerter %g kg: ratio %s (baseline %s) -> %s %% | linear model %s %% | %.0f s\n', bb, mat2str(Rq.ratio, 3), mat2str(RR.ratio, 3), mat2str(round(100 * (Rq.ratio ./ RR.ratio - 1), 1)), mat2str(round(100 * (Lq.ratio ./ B0(2).ratio - 1), 1)), toc(t0));
end
