function FS = frameFatigueSpectrum(car, FM, opts)
%FRAMEFATIGUESPECTRUM The frame's load history over the lap simulation's own laps (4 Nov 2026, MR004 review), as
% coefficients on a linear basis of unit load cases - the input of the welded-joint fatigue check in
% opt/optimizeFrameMembers.m (opts.fatigue).
%
% WHY. The recurring lap-sim peak cases used to carry one fixed allowable, 180 / 1.5 = 120 MPa = IIW FAT 71 at ~5e4 fully
% reversed PEAK cycles: every corner of every lap treated as a GGV-envelope peak. A car spends most of a lap inside its
% envelope, so the damage is set by the actual spectrum. This builds the spectrum from the QSS lap (the same vehicle model
% and GGV the static cases come from); optimizeFrameMembers rainflow-counts every fibre's stress history and sums Miner
% damage against the IIW S-N curve.
% METHOD. Every sample of every lap (ds_m apart): V, ax, ay and lap_sim's own per-wheel Fz -> Fy by axle (yaw balance at
% the static weight split) and by load, Fx = -(m ax + drag) split by the brake bias / to the driven rear, minus each
% unsprung corner's own inertia and weight (they react at the tyre), and the chain tension under traction. The frame's
% response is linear in these 15 inputs (frameLoadCasesFE unit cases at the ride pose; frameFE adds inertia relief per
% case, also linear), so a fibre's stress history is C * u: C = samples x 15 (here), u = that fibre's stresses under the
% unit cases (from the FE of the current tube sizes, so the history follows every resize).
% Teaching note: welded steel has no useful endurance limit under variable amplitude (IIW), the weld toe carries a tensile
% residual stress near yield, so the RANGE of stress - not its mean - drives the crack; m = 3 means halving the stress
% range buys 8x the life, which is why a spectrum mostly inside the envelope permits far more than the peak-cycle rule.
%
%   FS = frameFatigueSpectrum(car, FM)          FS = frameFatigueSpectrum(car, FM, opts)
%   opts.tracks         cell of track structs (default: the 6-course endurance ensemble of reports/MR003/stage1i_surface.mat)
%   opts.ds_m           sample spacing along the lap (default 5 m)
%   opts.designLife_km  design life (default 1100 km: one season - ~1000 km of testing + two competitions; team decision
%                       4 Nov 2026: a first-year car, one season is enough)
%   opts.FAT            detail category ds_C at 2e6 cycles (default 45 MPa: EN 1993-1-9 Table 8.7, welded circular
%                       hollow-section joints, chord / brace wall ratio 1.0 - FSAE nodes are thin tube-to-tube fillet welds;
%                       the review flagged IIW FAT 71 on nominal stress as optimistic for them), opts.m (default 5, the
%                       same table's slope), opts.gammaMf (1.15: EN 1993-1-9 Table 3.1, damage tolerant - the frame is
%                       crack-checked at scrutineering and after incidents - high consequence)
%   opts.Dallow         Miner damage sum allowed (default 1.0 with gammaMf, the Eurocode format)
%   Sensitivity: opts.FAT 71, m 3, gammaMf 1, Dallow 0.5 = the IIW nominal-stress format used before
%   FS.C (samples x 15), FS.LCunit (frameLoadCasesFE unit cases), FS.unitNames, FS.lapsInHistory, FS.lapLength_m,
%   FS.nLapsLife, FS.FAT, FS.m, FS.Dallow, FS.designLife_km, FS.meta (peaks of the history, the ay sign check)
if nargin < 3 || isempty(opts), opts = struct(); end
car = carDerive(car); st = getfield_or(car, 'structure', structureDefaults());
veh = build_vehicle(car); ggv = build_ggv(veh, st.speeds_mps);
tr = getfield_or(opts, 'tracks', {});
if isempty(tr)
    root = fileparts(fileparts(mfilename('fullpath')));
    L = load(fullfile(root, 'reports', 'MR003', 'stage1i_surface.mat'), 'ctx'); tr = L.ctx.tracks.endurance;
end
if isstruct(tr), tr = {tr}; end
ds = getfield_or(opts, 'ds_m', 5);
m = veh.mass_total; g = 9.81; w = veh.weight_dist_front; bias = veh.brake_bias_front;
Pm = massProperties(car); mu = Pm.unsprung_kg; mu(~isfinite(mu)) = 0;
dl = car.powertrain.driveline; pdR = dl.chainPitch_mm / sind(180 / dl.rearSprocketTeeth); Rw = FM.V.RWC_Z / 1000;
inb = false; try, inb = logical(car.powertrain.rearDriveInboard); catch, end
[LCu, ~, ui] = frameLoadCasesFE(car, FM, struct('unit', true));
C = zeros(0, numel(LCu)); lapLen = zeros(1, numel(tr)); sgnChk = zeros(1, numel(tr));
for k = 1:numel(tr)
    res = lap_sim(tr{k}, veh, ggv, 2);
    s = res.s(:); lapLen(k) = res.length;
    sq = (s(1):ds:s(end)).';
    it = @(v) interp1(s, v(:), sq, 'linear');
    V = it(res.V); ax = it(res.ax); ay = it(res.lat_g) * g;
    Fz = [it(res.Fz_FL), it(res.Fz_FR), it(res.Fz_RL), it(res.Fz_RR)];
    % sign check: a positive ay must load the RIGHT wheels (left turn, +Y = left) for Fy = +m ay to point at the centre
    sgnChk(k) = sign(sum((Fz(:, 2) - Fz(:, 1)) .* ay));
    if sgnChk(k) < 0, ay = -ay; end
    [~, Fdrag] = aero_forces(V, veh.aero, ax); Fdrag = Fdrag(:);
    n = numel(sq); Fx = zeros(n, 4); Fy = zeros(n, 4);
    FyF = m * ay * w; FyR = m * ay * (1 - w);
    Fy(:, 1:2) = FyF .* Fz(:, 1:2) ./ max(sum(Fz(:, 1:2), 2), eps); Fy(:, 3:4) = FyR .* Fz(:, 3:4) ./ max(sum(Fz(:, 3:4), 2), eps);
    FxSum = -(m * ax + Fdrag);                                       % car frame: +X rearward
    br = FxSum > 0;                                                  % braking
    Fx(br, 1:2) = FxSum(br) * bias .* Fz(br, 1:2) ./ max(sum(Fz(br, 1:2), 2), eps);
    Fx(br, 3:4) = FxSum(br) * (1 - bias) .* Fz(br, 3:4) ./ max(sum(Fz(br, 3:4), 2), eps);
    Fx(~br, 3:4) = FxSum(~br) .* Fz(~br, 3:4) ./ max(sum(Fz(~br, 3:4), 2), eps);
    chain = zeros(n, 1); chain(~br) = abs(FxSum(~br)) * Rw / (pdR / 2 / 1000);
    % unsprung corners react their own inertia (a = [-ax, ay, 0]) and weight at the tyre
    for wh = 1:4
        Fx(:, wh) = Fx(:, wh) - mu(wh) * (-ax); Fy(:, wh) = Fy(:, wh) - mu(wh) * ay; Fz(:, wh) = Fz(:, wh) - mu(wh) * g;
    end
    rxCP = Fx(:, 3:4); rxWC = zeros(n, 2);
    if inb, rxWC(~br, :) = rxCP(~br, :); rxCP(~br, :) = 0; end         % inboard drive: traction at the wheel centre
    % column order = frameLoadCasesFE unit cases: FL Fx Fy Fz | FR Fx Fy Fz | RL FxCP FxWC Fy Fz | RR FxCP FxWC Fy Fz | chain
    Ck = [Fx(:, 1) Fy(:, 1) Fz(:, 1), Fx(:, 2) Fy(:, 2) Fz(:, 2), rxCP(:, 1) rxWC(:, 1) Fy(:, 3) Fz(:, 3), ...
          rxCP(:, 2) rxWC(:, 2) Fy(:, 4) Fz(:, 4), chain];
    C = [C; Ck]; %#ok<AGROW>
end
life = getfield_or(opts, 'designLife_km', 1100);
FS = struct('C', C, 'LCunit', LCu, 'unitNames', {ui.unitNames}, 'lapsInHistory', numel(tr), 'lapLength_m', mean(lapLen), ...
    'nLapsLife', life * 1000 / mean(lapLen), 'FAT', getfield_or(opts, 'FAT', 45), 'm', getfield_or(opts, 'm', 5), ...
    'gammaMf', getfield_or(opts, 'gammaMf', 1.15), 'Dallow', getfield_or(opts, 'Dallow', 1.0), 'designLife_km', life, ...
    'detail', getfield_or(opts, 'detail', 'EN 1993-1-9 Table 8.7 CHS joint, t0/ti = 1'));
FS.meta = struct('samples', size(C, 1), 'ds_m', ds, 'aySignFlipped', any(sgnChk < 0), 'peakAbs_N', max(abs(C), [], 1), ...
    'basis', 'QSS lap_sim on the endurance ensemble, single-slope S-N, Miner');
end
