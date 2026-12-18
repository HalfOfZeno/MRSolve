% d2score.m (22 Nov 2026, SHADOW runs/_dev/mhb/rad) - car (d2) = car (d1) with the FRONT WING r4 at HOLE L (28 deg flap; lead decision 22 Nov 2026).
% Same route as r4score.m (BA1 body-aero car (d) parts P3, P.fw <- r4 parts.fw.L from aero_r4/r4/r4_summary.json; RW r3 M; front springs x1.5; FW h 65
% (map-reference low point, true static 80.4); maps read at hF + 10). FW r4 mass +0.6 kg on the 'Front wing' row [A] (r4 agent estimate; CAD mass pending).
% Then T 2.1.4 / T 2.2.1 static and the rh3 dynamic-clearance model with the r4 L front downforce added at the corner loads (conservative: r4L - r3 axle
% ClA at a top-speed estimate, applied to every ggv peak case).
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); cD = Ld.cM; P3 = Ld.P3; L1 = load(fullfile(RD, 'mass_r6p3e_r3_d1.mat')); S1 = L1.SM;
AZ = fullfile(R0_, 'runs', '_dev', 'aero_r4'); J = jsondecode(fileread(fullfile(AZ, 'r4', 'r4_summary.json')));
fid = fopen(fullfile(RD, 'd2score.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
dFW = 0.6; h = 65; dF = 10; dR = 0;
cR = cD; cR.setup.springRateFront_Npmm = cR.setup.springRateFront_Npmm * 1.5;
jw = find(strncmp({cR.mass.components.name}, 'Front wing', 10), 1); cR.mass.components(jw).mass_kg = cR.mass.components(jw).mass_kg + dFW;
P4 = cpy(P3, 'fw', J.parts.fw.L);
c0 = setMaps(cR, info0, P4, h); s2 = stat(c0.aero.maps.full); s1 = stat(setMaps(cD, info0, P3, h).aero.maps.full);
cM = shift(c0, dF); SM = fsScoreCar(cM, ctx, 'qss');
note = sprintf('car (d2) = (d1) + FW r4 hole L (28 deg) via BA1 parts swap, FW +%.2f kg [A], %s', dFW, char(datetime('now')));
save(fullfile(RD, 'mass_r6p3e_r3_d2.mat'), 'cM', 'SM', 'P4', 'note');
say('%s\n', note);
say('car (d1) %s | car (d2) %s | delta %s (capped / uncapped / FSG)\n', mat2str(round(pts(S1), 3)), mat2str(round(pts(SM), 3)), mat2str(round(pts(SM) - pts(S1), 3)));
say('static ClA CdA CoP (map 35/45): d1 %s | d2 %s\n', mat2str(round(s1, 4)), mat2str(round(s2, 4)));
say('times accel skid AX endu-lap: d1 %s | d2 %s\nper event capped d2 %s\n', mat2str(round(S1.times(:)', 3)), mat2str(round(SM.times(:)', 3)), mat2str(round(SM.pointsCapped.perEvent(:)', 3)));
say('mass total d2 %.2f kg (component sum)\n', sum([cM.mass.components.mass_kg]));
% ---- clearance (rh3 model)
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); LC = E.cases(strcmp({E.cases.kind}, 'ggv')); sFz = E.cases(1).staticFz;
say('\nggv case fields: %s\n', strjoin(fieldnames(LC), ' '));
cDd = carDerive(cD); kw = [cDd.derived.wheelRateFront_Npmm cDd.derived.wheelRateRear_Npmm]; kt = 135; L = 1000 * cD.geometry.wheelbase_m;
comp = @(dFz, k, s) min(max(dFz, 0) / k, s) + max(0, max(dFz, 0) - k * s) / (5 * k) + min(dFz, 0) / k + dFz / kt;
dClAF = s2(1) * s2(3) - s1(1) * s1(3); dClAR = s2(1) * (1 - s2(3)) - s1(1) * (1 - s1(3)); rho = 1.18;
Pk = 67.9e3; vTop = (0.9 * Pk / (0.5 * rho * s2(2)))^(1/3);
say('dClA front %+.3f rear %+.3f m2 | top-speed estimate %.1f m/s [C: 0.9 x 67.9 kW against d2 CdA, no rolling resistance = upper bound]\n', dClAF, dClAR, vTop);
dFzF = 0.5 * rho * vTop^2 * dClAF / 2; dFzR = 0.5 * rho * vTop^2 * dClAR / 2; say('added per-wheel load at vTop: front %+.0f N, rear %+.0f N (applied to every ggv case)\n', dFzF, dFzR);
D = zeros(numel(LC), 4); D1 = D;
for i = 1:numel(LC), c = LC(i);
    D1(i, :) = [comp(c.corners.FL(3) - sFz(1), kw(1) * 1.5, 25), comp(c.corners.FR(3) - sFz(2), kw(1) * 1.5, 25), comp(c.corners.RL(3) - sFz(3), kw(2), 25), comp(c.corners.RR(3) - sFz(4), kw(2), 25)];
    D(i, :) = [comp(c.corners.FL(3) - sFz(1) + dFzF, kw(1) * 1.5, 25), comp(c.corners.FR(3) - sFz(2) + dFzF, kw(1) * 1.5, 25), comp(c.corners.RL(3) - sFz(3) + dFzR, kw(2), 25), comp(c.corners.RR(3) - sFz(4) + dFzR, kw(2), 25)];
end
dropF = @(DD, x) max(max(DD(:, 1) + (DD(:, 3) - DD(:, 1)) * x / L, DD(:, 2) + (DD(:, 4) - DD(:, 2)) * x / L)); raise = @(x) dF + (dR - dF) * x / L;
PT = struct('n', {'FW r4 main low point (|Y|<223.5)', 'FW skirt LE (X -941, |Y| 730-743.5)', 'FW skirt mid (X -642.5)', 'FW skirt TE (X -344)', 'floor front', 'skid blocks', 'floor rear fences', 'frame DLa-DLb', 'sump plate'}, ...
    'x', {-831.7, -941, -642.5, -344, -101.5, 400, 1400, 1500, 1316}, 'z', {65, 49.0, 43.8, 38.6, 34.3, 32, 44.0, 52.8, 70.5});
say('\npoint | X | CAD/map-ref Z | true static Z | T 2.2.1 static >= 30 | dynamic min (d1 loads) | dynamic min (d2 loads)\n');
for q = 1:numel(PT), p = PT(q); ts = p.z + raise(p.x); say('%s | %.1f | %.1f | %.1f | %s | %.1f | %.1f\n', p.n, p.x, p.z, ts, char(string(ts >= 30)), ts - dropF(D1, p.x), ts - dropF(D, p.x)); end
say('T 2.1.4 (ahead of the front tyres, not outboard of them, true static >= 75; lead target 80): FW r4 main low point true static %.1f -> %s; endplates / skirts sit at |Y| >= 730, outboard of the tyre outer face 720.25\n', 65 + raise(-831.7), char(string(65 + raise(-831.7) >= 75)));
fclose(fid);

function P = cpy(P, w, blk)
for f = fieldnames(blk)', v = blk.(f{1}); if isnumeric(v), v = v(:)'; end; P.(w).(f{1}) = v; end
end
function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
