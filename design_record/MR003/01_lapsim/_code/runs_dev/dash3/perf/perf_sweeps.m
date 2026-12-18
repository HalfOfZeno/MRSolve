% perf_sweeps.m (22 Nov 2026, SHADOW runs/_dev/dash3/perf) - car (d2) performance sweeps for the lead's items 1 and 4:
%  A. final-drive sweep: front 13 T, rear 46-56 T (base 52 T = 4.000), PC37 internal ratios as in the car
%     (primary 2.111; 2.6667 1.9375 1.6111 1.4091 1.2609 1.1667 [S: car spec; PC37 2003-06 quotes on fsae.com t-7067, 3rd / 5th to confirm by tooth count]);
%  B. wing-hole matrix: FW r4 L / M / H x RW r3 M / H (parts from aero_r4/r4/r4_summary.json, BA1 parts swap as d2score.m).
% Every row is a full fsScoreCar 'qss' (bars re-optimised per car). Writes perf/sweeps.mat + gear_sweep.csv + wing_sweep.csv.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); W_ = fullfile(R0, 'runs', '_dev', 'body', 'work'); PD = fullfile(R0, 'runs', '_dev', 'dash3', 'perf'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin'); rehash;
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); c0 = L2.cM; S0 = L2.SM; P4 = L2.P4; Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0;
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
J = jsondecode(fileread(fullfile(R0, 'runs', '_dev', 'aero_r4', 'r4', 'r4_summary.json')));
row = @(tag, S, x) {string(tag), x, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, S.times(1), S.times(2), S.times(3), S.times(4), ...
    S.pointsUncapped.perEvent(1), S.pointsUncapped.perEvent(2), S.pointsUncapped.perEvent(3), S.pointsUncapped.perEvent(4), S.pointsCapped.perEvent(1), S.bars(1), S.bars(2)};
vn = {'case', 'x', 'capped', 'uncapped', 'FSG', 't_accel', 't_skid', 't_AX', 't_EN', 'pu_accel', 'pu_skid', 'pu_AX', 'pu_EN', 'pc_accel', 'arbF', 'arbR'};
% ---- A. final drive
dl = c0.powertrain.driveline; Rw = c0.geometry.wheelRadius_m; rl = c0.powertrain.engine.redline_rpm;
G = cell(0, numel(vn)); rear = [46 48 50 52 54 56];
for zr = rear
    t0 = tic;
    if zr == dl.rearSprocketTeeth, S = S0; else, c = c0; c.powertrain.driveline.rearSprocketTeeth = zr; c.powertrain.driveline.final_drive = zr / dl.frontSprocketTeeth; S = fsScoreCar(c, ctx, 'qss'); end
    G(end + 1, :) = row(sprintf('13/%d', zr), S, zr / dl.frontSprocketTeeth); %#ok<SAGROW>
    vtop = rl * 2 * pi / 60 * Rw / (dl.primary_reduction * dl.gear_ratios(end) * zr / dl.frontSprocketTeeth);
    fprintf('final 13/%d (%.3f): capped %.3f uncapped %.3f FSG %.3f | times %s | top speed at redline %.1f km/h (%.0f s)\n', zr, zr / 13, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), vtop * 3.6, toc(t0));
end
GT = cell2table(G, 'VariableNames', vn); GT.vTop_kph = rl * 2 * pi / 60 * Rw ./ (dl.primary_reduction * dl.gear_ratios(end) * GT.x) * 3.6; writetable(GT, fullfile(PD, 'gear_sweep.csv'));
% ---- B. wing holes
Wt = cell(0, numel(vn)); fwH = {'L', 'M', 'H'}; rwH = {'M', 'H'};
for a = 1:3
    for b = 1:2
        t0 = tic; tag = sprintf('FW %s / RW %s', fwH{a}, rwH{b});
        if a == 1 && b == 1, S = S0;
        else
            P = cpy(P4, 'fw', J.parts.fw.(fwH{a})); P = cpy(P, 'rw', J.parts.rw.(rwH{b})); c = c0;
            c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', 65, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', 65, 'BA0'); c = shift(c, 10);
            S = fsScoreCar(c, ctx, 'qss');
        end
        Wt(end + 1, :) = row(tag, S, a * 10 + b); %#ok<SAGROW>
        fprintf('%s: capped %.3f uncapped %.3f FSG %.3f | times %s (%.0f s)\n', tag, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), toc(t0));
    end
end
WT = cell2table(Wt, 'VariableNames', vn); writetable(WT, fullfile(PD, 'wing_sweep.csv'));
save(fullfile(PD, 'sweeps.mat'), 'GT', 'WT'); disp('perf_sweeps DONE');
function P = cpy(P, w, blk)
for f = fieldnames(blk)', v = blk.(f{1}); if isnumeric(v), v = v(:)'; end; P.(w).(f{1}) = v; end
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
