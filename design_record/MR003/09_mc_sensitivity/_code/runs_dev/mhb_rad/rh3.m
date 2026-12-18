% rh3.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - RH1 FW-height redo after the lead's T 2.1.4 ruling (nothing ahead of the front-tyre LE and inboard of the
% front-tyre outer edges below 75 mm static -> FW static >= 80 = 75 + 5). Car (d) = mass_r6p3e_r3.mat. RH1 = front springs x1.5, front static ride +10 (maps read
% at hF + 10), PACKERS ON ALL FOUR CORNERS at 25 mm wheel travel (x5 rate; clearance model only - qss has no packer, shadow run e116 showed 0.000 effect).
% h = FW lowest point at the map reference hF 35 / hR 45 (aeroMapParts convention, baseline info0.hFW0); TRUE static FW low point on the raised car = h + raise(X -839).
% Scores h = 65 (true static ~80), 80, 85; FW ClA scale for CoP 0.42 / 0.45 at h = 80 and 65. Car (d1) := (d) + RH1 + h 80 -> mass_r6p3e_r3_d1.mat
% (the e117 FW-50 version is kept as mass_r6p3e_r3_d1_FW50.mat). Dynamic clearance drop(X) table for the FW r4 agent.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); cD = Ld.cM; SD = Ld.SM; P3 = Ld.P3;
if isfile(fullfile(RD, 'mass_r6p3e_r3_d1.mat')) && ~isfile(fullfile(RD, 'mass_r6p3e_r3_d1_FW50.mat')), copyfile(fullfile(RD, 'mass_r6p3e_r3_d1.mat'), fullfile(RD, 'mass_r6p3e_r3_d1_FW50.mat')); end
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); LC = E.cases(strcmp({E.cases.kind}, 'ggv')); sFz = E.cases(1).staticFz;
fid = fopen(fullfile(RD, 'rh3.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
mk = @(c, P, h) setMaps(c, info0, P, h);
cDd = carDerive(cD); kw = [cDd.derived.wheelRateFront_Npmm cDd.derived.wheelRateRear_Npmm]; kt = 135; L = 1000 * cD.geometry.wheelbase_m;
comp = @(dF, k, s) min(max(dF, 0) / k, s) + max(0, max(dF, 0) - k * s) / (5 * k) + min(dF, 0) / k + dF / kt;
pkF = 25; pkR = 25; mf = 1.5; mr = 1; dF = 10; dR = 0; xFW = -839;
D = zeros(numel(LC), 4); for i = 1:numel(LC), c = LC(i); D(i, :) = [comp(c.corners.FL(3) - sFz(1), kw(1) * mf, pkF), comp(c.corners.FR(3) - sFz(2), kw(1) * mf, pkF), comp(c.corners.RL(3) - sFz(3), kw(2) * mr, pkR), comp(c.corners.RR(3) - sFz(4), kw(2) * mr, pkR)]; end
drop = @(x) max(max(D(:, 1) + (D(:, 3) - D(:, 1)) * x / L, D(:, 2) + (D(:, 4) - D(:, 2)) * x / L));
raise = @(x) dF + (dR - dF) * x / L;
say('car (d) %s | wheel rate F %.1f R %.1f N/mm | RH1: front x%.1f, rear x%.1f, packers F %g / R %g mm (x5), raise F %g R %g | tyre %g N/mm\n', mat2str(round(pts(SD), 3)), kw, mf, mr, pkF, pkR, dF, dR, kt);
say('\nDYNAMIC CLEARANCE MODEL (rigid chassis, linear in X between the axles; X = 0 front axle, L = %.0f): z_dyn(X) = z_static_ref(X) + raise(X) - drop(X)\n', L);
say('  raise(X) = %g + (%g - %g) X / L; drop(X) = max over the %d ggv lap-sim peak cases and both sides of [d_front + (d_rear - d_front) X / L]\n', dF, dR, dF, numel(LC));
for x = [-930 -839 -600 -300 -101.5 0 400 1400 1500]
    v = max(D(:, 1) + (D(:, 3) - D(:, 1)) * x / L, D(:, 2) + (D(:, 4) - D(:, 2)) * x / L); [dm, ic] = max(v);
    say('  X %6.0f: raise %+.1f, drop %.1f mm (case %s: FL %.1f FR %.1f RL %.1f RR %.1f)\n', x, raise(x), dm, LC(ic).name, D(ic, :));
end
PT = struct('n', {'floor front', 'skid blocks [A X]', 'floor rear fences', 'frame DLa-DLb', 'sump plate'}, 'x', {-101.5, 400, 1400, 1500, 1316}, 'z', {34.3, 32, 44.0, 52.8, 70.5});
mn = arrayfun(@(p) p.z + raise(p.x) - drop(p.x), PT); say('  RH1 4-corner packers: dynamic min %s mm\n', strjoin(arrayfun(@(q) sprintf('%s %.1f', PT(q).n, mn(q)), 1:numel(PT), 'UniformOutput', false), ' | '));
% ---- FW heights + T 2.1.4 (shadow check: FW low point ahead of the front-tyre LE, inboard of the tyre outer edges, TRUE static >= 75; margin target 80)
cR = cD; cR.setup.springRateFront_Npmm = cR.setup.springRateFront_Npmm * mf;
say('\nvariant | h (map ref) | true static FW low | T 2.1.4 (>= 75) | FW dynamic min | static ClA/CdA/CoP (35/45) | capped uncapped FSG | vs car (d) | times\n');
for h = [50 65 80 85]
    c = shift(mk(cR, P3, h), dF); S = fsScoreCar(c, ctx, 'qss'); s = stat(mk(cR, P3, h).aero.maps.full); ts = h + raise(xFW);
    say('RH1, FW h %g | %g | %.1f | %s | %.1f | %s | %s | %s | %s\n', h, h, ts, char(string(ts >= 75)), ts - drop(xFW), mat2str(round(s, 4)), mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SD), 3)), mat2str(round(S.times(:)', 3)));
    if h == 80, c80 = c; S80 = S; end
end
for h = [80 65]
    for cop = [0.42 0.45]
        fF = @(k) stat(mk(cR, scl(P3, k), h).aero.maps.full) * [0; 0; 1] - cop; try, kF = fzero(fF, [0.8 3.0]); catch, kF = NaN; end
        if ~isfinite(kF), say('FW scale to CoP %.2f at h %g: not reachable in [0.8 3]\n', cop, h); continue, end
        c = shift(mk(cR, scl(P3, kF), h), dF); S = fsScoreCar(c, ctx, 'qss'); s = stat(mk(cR, scl(P3, kF), h).aero.maps.full);
        say('RH1, FW h %g, FW ClA x%.3f (CoP %.2f): FW part ClA %.3f -> %.3f | static ClA %.4f CdA %.4f CoP %.4f | %s | vs car (d) %s | times %s\n', h, kF, cop, sum(P3.fw.ClA) / numel(P3.fw.ClA), sum(P3.fw.ClA) / numel(P3.fw.ClA) * kF, s, mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SD), 3)), mat2str(round(S.times(:)', 3)));
    end
end
say('FW part ClA rows (P3.fw.ClA, per th): %s | static FW-only contribution not separated here\n', mat2str(P3.fw.ClA, 4));
cM = c80; SM = S80; save(fullfile(RD, 'mass_r6p3e_r3_d1.mat'), 'cM', 'SM', 'P3'); say('\ncar (d1) = (d) + RH1 + FW h 80 saved: %s\n', mat2str(round(pts(SM), 3)));
fclose(fid);

function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
function P = scl(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
