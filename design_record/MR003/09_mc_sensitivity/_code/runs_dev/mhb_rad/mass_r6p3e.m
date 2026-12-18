% mass_r6p3e.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue item 6) - MR003A mass roll-up with the parts designed since the BA1 car, and a full re-score.
% Base: the body-aero BA1 car with radiator Config A (series, e059: 11.2 kg row, bodywork +0.6, pods 0.150 m2) = 608.044 uncapped. Mass rows replaced [basis]:
%   frame 31.93 [S r6.3e e062]; fuel + tank 2.00 dry + 4.21 fuel at the tank r1 CG [S packaging r0 tank r1 csv; fuel 5.5 L 98 RON];
%   seat / pedals / controls / steering = pedal box 4.105 [S systems r0] + steering r1 2.289 + r0 lower column 0.832 [S] + seat shell 2.482 [S bodywork json, CG of the old row: A];
%   brake hydraulics = brake lines 0.739 [S systems r0]; electrics + battery = LV electrical 4.025 [S systems r0];
%   misc 18.0 -> 18.0 - fluids 2.278 - harness mounts 0.549 - shifter 1.936 - fuel system 1.564 (re-allocated, no new assumption) + those four rows at their CGs [S systems r0];
%   front wing 2.34 + F1 mounts 0.36 = 2.70 [S wings r2 sect. 6 + details r0; PROVISIONAL until the r3 report];
%   rear wing 3.24 + swan necks S1 r1 2.34 = 5.58 [S wings r2; S1 = aero mounts r0 numbers.json 1.777 (itemised sandwich) + r1 hard blocks 2 x 90.7 cm3 as 6061 0.49 [A material] + heat shield 9.2 cm3 SS 0.07;
%     the 10.51 kg detail-views figure is reconciled: every S1 r1 body at 2700 kg/m3 (blades 2 x 1771 cm3 meshed solid) + steel tabs/pins = 10.51; REJECTED];
%   suspension links / rockers / dampers (sprung share) 8.0 + rockers r1 +0.39 [S rockers r1] + wishbone outboard nodes +1.6 [S details r0];
%   radiator + cooling 11.2 [S Config A]; bodywork row = 7.48 kg PROVISIONAL AREAL ESTIMATE [A]: r0 json areas (vol / 2 mm) x CFRP 2-ply 0.8 kg/m2 (undertray floor sandwich 1.2), Al / PC / SS as listed,
%     +10 % flange/insert/fastener allowance on CFRP [A]; same parts as the 19.66 kg r0 figure (19.66 modelled CFRP as 2 mm solid x 1550 = 3.1 kg/m2, ~3.4x heavy). Seat shell 2.549 [S mass_seat.json] in the seat row. Bodywork r1 numbers supersede when they land.
% Dampers (TTX25 4 x 0.394) and pushrods (2 x 0.618 + 2 x 0.549) are inside the 8.0 kg links row of the base car (not added twice); springs not itemised.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_); addpath(fullfile(W_, 'helpers'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dz = Lb.dzBA1; FBA1 = Lb.FBA1; tr = dz.trace; LA = load(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'e059_rad_AB.mat')); jA = find(strcmp({LA.res.name}, 'A'));
fA = LA.res(jA).f; [cA, rA] = radBuildM(car0, info0, tr, FBA1, fA, LA.res(jA).cd, LA.res(jA).CdAcool);
fid = fopen(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'mass_r6p3e.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
mc = cA.mass.components; nm = {mc.name}; row = @(s) find(strncmp(nm, s, numel(s)), 1);
say('Config A base: %.2f kg\n', sum([mc.mass_kg]));
for k = 1:numel(mc), say('  before %-40s %7.2f kg (%.0f, %.0f, %.0f)\n', mc(k).name, mc(k).mass_kg, mc(k).x_mm, getfield_or(mc(k), 'y_mm', 0), mc(k).z_mm); end
setr = @(mc, j, m, x, y, z) setRow(mc, j, m, x, y, z);
mc = setr(mc, row('Chassis frame'), 31.93, NaN, NaN, NaN);
mc = setr(mc, row('Fuel'), 6.202, 937.7, 66.9, 145.2);
seat = [4.1046 -311.7 -24.0 227.6; 2.2893 249.9 2.1 627.7; 0.8318 -106.6 3.7 484.1; 2.549 mc(row('Seat')).x_mm 0 mc(row('Seat')).z_mm]; ms = sum(seat(:, 1)); mc = setr(mc, row('Seat'), ms, seat(:, 1)' * seat(:, 2) / ms, seat(:, 1)' * seat(:, 3) / ms, seat(:, 1)' * seat(:, 4) / ms);
mc = setr(mc, row('Brake hydraulics'), 0.7393, 403.8, -71.8, 188.8); mc = setr(mc, row('Electrics'), 4.0249, 828.6, -194.5, 450.0);
jm = row('Misc'); mc(jm).mass_kg = mc(jm).mass_kg - (2.2778 + 0.5492 + 1.9359 + 1.5642);
NEW = {'Fluids, catch cans, coolant [S systems r0]', 2.2778, 987.5, 202.8, 220.4; 'Harness mounts [S systems r0]', 0.5492, 931.4, 0, 298.8; 'Pneumatic shifter [S systems r0]', 1.9359, 1315.5, 89.0, 561.1; 'Fuel system (pump, lines) [S systems r0]', 1.5642, 1052.4, 25.7, 322.3};
for k = 1:size(NEW, 1), mc(end + 1) = mc(jm); mc(end).name = NEW{k, 1}; mc(end).mass_kg = NEW{k, 2}; mc(end).x_mm = NEW{k, 3}; mc(end).y_mm = NEW{k, 4}; mc(end).z_mm = NEW{k, 5}; end %#ok<SAGROW>
mc = setr(mc, row('Front wing'), 2.70, NaN, NaN, NaN); mc = setr(mc, row('Rear wing'), 5.58, NaN, NaN, NaN);
jb = row('Undertray'); mB0 = mc(jb).mass_kg; say('bodywork row: base (BA1 + Config A) %.2f kg -> 7.48 kg provisional areal estimate [A]\n', mB0); mc = setr(mc, jb, 7.48, NaN, NaN, NaN);
js = row('Suspension links'); mc(js).mass_kg = mc(js).mass_kg + 0.39 + 1.6;
cM = cA; cM.mass.components = mc;
for k = 1:numel(mc), say('  after  %-40s %7.2f kg (%.0f, %.0f, %.0f)\n', mc(k).name, mc(k).mass_kg, mc(k).x_mm, getfield_or(mc(k), 'y_mm', 0), mc(k).z_mm); end
m = [mc.mass_kg]; x = [mc.x_mm]; z = [mc.z_mm]; y = arrayfun(@(q) getfield_or(q, 'y_mm', 0), mc); M_ = sum(m);
say('TOTAL %.2f kg (Config A base %.2f): CG X %.1f Y %.1f Z %.1f mm, front share %.4f\n', M_, sum([cA.mass.components.mass_kg]), m * x' / M_, m * y' / M_, m * z' / M_, 1 - (m * x' / M_) / (1000 * cM.geometry.wheelbase_m));
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
t0 = tic; SM = fsScoreCar(cM, ctx, 'qss'); SA = LA.SC(strcmp({LA.SC.name}, 'A')).S;
say('SCORE item-6 car: capped %.3f uncapped %.4f FSG %.4f | times %s (%.0f s) | vs Config A %s\n', pts(SM), mat2str(round(SM.times(:)', 3)), toc(t0), mat2str(pts(SM) - pts(SA), 4));
for bw = [6.95 17.18], say('bodywork sensitivity %.2f kg (vs 7.48): %+.2f kg x d(points)/dkg %s = %s points (e059 slope)\n', bw, bw - 7.48, mat2str(LA.dkg, 4), mat2str((bw - 7.48) * LA.dkg, 4)); end
say('S1 sensitivity: 1.78 kg (r0, no hard blocks) = -0.56 kg x dkg = %s points\n', mat2str(-0.56 * LA.dkg, 4));
save(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'mass_r6p3e.mat'), 'cM', 'SM'); fclose(fid);

function mc = setRow(mc, j, m, x, y, z)
mc(j).mass_kg = m; if isfinite(x), mc(j).x_mm = x; end; if isfinite(y), mc(j).y_mm = y; end; if isfinite(z), mc(j).z_mm = z; end
end
function [c, rec] = radBuildM(car0, info0, tr, FBA1, f, cd, CdAcool)
[c, rec] = bodyBuildCar(car0, info0, struct('trace', tr, 'floor', FBA1));
P = rec.P; bp = aeroBodyDefaults(c);
for s = 1:2, if ~isnan(f.podA(s)), bp.pods(s).A_front_m2 = f.podA(s); end, bp.pods(s).A_inlet_m2 = cd.Ain_m2 * f.inlet(s); end
B = aeroBodyDrag(c, bp); P.body = struct('CdA', B.CdA + CdAcool, 'z_m', (B.CdA * B.z_m + CdAcool * 0.22) / (B.CdA + CdAcool));
mc = c.mass.components; nm = {mc.name}; kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9));
if ~isnan(f.mRow), mc(kR).mass_kg = f.mRow; end
if ~isnan(f.yRad), mc(kR).y_mm = f.yRad; end
mc(kB).mass_kg = mc(kB).mass_kg + f.dBody; c.mass.components = mc;
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', info0.hFW0, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', info0.hFW0, 'BA0'); rec.P = P;
end
