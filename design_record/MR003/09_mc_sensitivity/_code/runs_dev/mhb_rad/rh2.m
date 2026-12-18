% rh2.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - RH1 recommendation re-run on car (d) = mass_r6p3e_r3.mat (car (b) + systems r3 rows + r3 wing parts in BA1).
% RH1 = front springs x1.5, front packer at 25 mm wheel travel (then 5 x rate), front static ride +10 mm (maps read at hF + 10), FW at 50 mm; + FW ClA scale to CoP 0.45.
% Lap sim: the suite's qss has NO packer (tires/heave_travel.m is linear; only the transient model has a bump stop beyond the usable travel) -> the packer
% is scored twice: (i) clearance model only (rh1.m method), (ii) a SHADOW heave_travel (runs/_dev/mhb/rad/packer) with the packer, labelled sensitivity.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); cD = Ld.cM; SD = Ld.SM; P3 = Ld.P3;
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); LC = E.cases(strcmp({E.cases.kind}, 'ggv')); sFz = E.cases(1).staticFz;
fid = fopen(fullfile(RD, 'rh2.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
mk = @(c, P, h) setMaps(c, info0, P, h); setappdata(0, 'MR_PACKER', []);
% ---- clearance model (rh1.m method) on car (d) rates
cDd = carDerive(cD); kw = [cDd.derived.wheelRateFront_Npmm cDd.derived.wheelRateRear_Npmm]; kt = 135; L = 1000 * cD.geometry.wheelbase_m;
comp = @(dF, k, s) min(max(dF, 0) / k, s) + max(0, max(dF, 0) - k * s) / (5 * k) + min(dF, 0) / k + dF / kt;
PT = struct('n', {'FW lowest', 'floor front', 'skid blocks [A X]', 'floor rear fences', 'frame DLa-DLb', 'sump plate'}, 'x', {-839, -101.5, 400, 1400, 1500, 1316}, 'z', {50, 34.3, 32, 44.0, 52.8, 70.5});
say('car (d) %s | wheel rate F %.1f R %.1f N/mm | corner loads: r6.3e ggv lap-sim peak cases (car (b) mass basis, -0.9 kg not re-run)\n', mat2str(round(pts(SD), 3)), kw);
CF = {[1 1 inf 0 0 90], 'base (FW 90)'; [1.5 1 25 10 0 50], 'RH1 (FW 50)'; [1.5 1 inf 10 0 50], 'RH1 no packer'};   % packer FRONT corners only (rear none)
for ic = 1:size(CF, 1)
    p = CF{ic, 1}; wd = -inf(1, numel(PT)); wn = cell(1, numel(PT));
    for i = 1:numel(LC)
        c = LC(i); d = [comp(c.corners.FL(3) - sFz(1), kw(1) * p(1), p(3)), comp(c.corners.FR(3) - sFz(2), kw(1) * p(1), p(3)), comp(c.corners.RL(3) - sFz(3), kw(2) * p(2), inf), comp(c.corners.RR(3) - sFz(4), kw(2) * p(2), inf)];
        for sd = 1:2, f = d(sd); r = d(sd + 2); for q = 1:numel(PT), dd = f + (r - f) * PT(q).x / L; if dd > wd(q), wd(q) = dd; wn{q} = c.name; end, end, end
    end
    rz = p(4) + (p(5) - p(4)) * [PT.x] / L; zz = [PT.z]; zz(1) = p(6); mn = zz + rz - wd;
    say('  clearance %-14s (front x%.1f, rear x%.1f, front packer %g, raise F %g R %g; FW static %g): dynamic min %s mm (T 2.2.1 needs > 0; 5 mm margin used)\n', CF{ic, 2}, p(1:6), strjoin(arrayfun(@(q) sprintf('%s %.1f', PT(q).n, mn(q)), 1:numel(PT), 'UniformOutput', false), ' | '));
end
% ---- lap sim
cR = cD; cR.setup.springRateFront_Npmm = cR.setup.springRateFront_Npmm * 1.5;
fF = @(k) stat(mk(cR, scl(P3, k), 50).aero.maps.full) * [0; 0; 1] - 0.45; try, kF = fzero(fF, [0.8 2.5]); catch, kF = NaN; end
V = {'(1) RH1, FW 90', shift(mk(cR, P3, info0.hFW0), 10), P3, info0.hFW0; '(2) RH1, FW 50', shift(mk(cR, P3, 50), 10), P3, 50; ...
     sprintf('(3) RH1, FW 50, FW ClA x%.3f (CoP 0.45)', kF), shift(mk(cR, scl(P3, kF), 50), 10), scl(P3, kF), 50; '(3b) RH1, FW 50, FW ClA x1.315', shift(mk(cR, scl(P3, 1.315), 50), 10), scl(P3, 1.315), 50};
say('\nvariant | static ClA/CdA/CoP (map at 35/45, before the +10 shift) | capped uncapped FSG | vs car (d) | times accel skid AX endu-lap\n');
say('car (d) base | %s | %s | - | %s\n', mat2str(round(stat(cD.aero.maps.full), 4)), mat2str(round(pts(SD), 3)), mat2str(round(SD.times(:)', 3)));
R = struct([]);
for k = 1:size(V, 1)
    S = fsScoreCar(V{k, 2}, ctx, 'qss'); s = stat(mk(cR, V{k, 3}, V{k, 4}).aero.maps.full);
    say('%s, packer clearance-model only | %s | %s | %s | %s\n', V{k, 1}, mat2str(round(s, 4)), mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SD), 3)), mat2str(round(S.times(:)', 3))); R(k).S = S; %#ok<SAGROW>
end
% ---- packer in the lap sim: SHADOW heave_travel (sensitivity)
PK = fullfile(RD, 'packer'); addpath(PK, '-begin'); clear heave_travel aero_converged camber_to_ground; rehash path; say('\nshadow heave_travel -> %s\n', which('heave_travel'));
try
    S0 = fsScoreCar(V{2, 2}, ctx, 'qss'); say('  shadow, packer OFF (identity check) %s: %s (tracked %s)\n', V{2, 1}, mat2str(round(pts(S0), 3)), mat2str(round(pts(R(2).S), 3)));
    setappdata(0, 'MR_PACKER', struct('front', 25, 'rear', inf, 'mult', 5));
    for k = [2 3 1]
        S = fsScoreCar(V{k, 2}, ctx, 'qss'); say('  %s + front packer 25 mm (x5) IN the qss: %s | vs car (d) %s | vs no packer %s | times %s\n', V{k, 1}, mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SD), 3)), mat2str(round(pts(S) - pts(R(k).S), 3)), mat2str(round(S.times(:)', 3)));
    end
catch e_, say('  shadow packer run failed: %s\n', e_.message); end
setappdata(0, 'MR_PACKER', []); rmpath(PK); clear heave_travel aero_converged camber_to_ground; rehash path; say('restored heave_travel -> %s\n', which('heave_travel'));
save(fullfile(RD, 'rh2.mat'), 'R', 'kF', 'kw'); fclose(fid);

function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
function P = scl(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
