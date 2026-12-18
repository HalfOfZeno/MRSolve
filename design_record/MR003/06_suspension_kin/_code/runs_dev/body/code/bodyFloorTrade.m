function T = bodyFloorTrade(base, sens, opts)
%BODYFLOORTRADE Shadow study (21 Nov 2026): undertray / diffuser grid inside the rules, ranked by the scorer's
% sensitivities; the best rows are re-scored with fsScoreCar by the caller.
%   T = bodyFloorTrade(base, sens, opts)
%   base  struct .ClA .CdA .CoP (static values of the car WITHOUT a floor: wings + body), .WB_m, .floorRef (aeroFloor of the
%         reference r2-like floor at 35 / 45: ClA, CdA, xcp, area_m2)
%   sens  .dPdClA .dPdCdA .dPdCoP .dPdkg (points per m^2 / m^2 / unit / kg, fsScoreCar on the base car)
%   opts  .grid (x_le, x_d, th1, th2, b, nT, outer), .roofMaxK_m (0.130: tunnel roof Z at the kink, under the rear
%         lower-wishbone pickup PB Z 160 with 30 mm travel / tube clearance), .kgPerM2 (2.0), .cfd (0.8)
% Static floor-line heights 35 / 45 mm (the corners' design ride heights). Ride-height robustness: ClA at the
% (hF, hR) corners 35+-10 / 45+-10 (min over the four) is reported, and the rows whose minimum falls below 75 % of the
% static value are flagged (a floor near its force-reduction knee).
if nargin < 3, opts = struct(); end
G = getfield_or(opts, 'grid', struct('x_le', [-0.2615 0.10], 'x_d', [1.10 1.20 1.29 1.40], 'th1', [4 6 8 10], 'th2', [10 13 16 18 20], ...
    'b', [0.4755 0.40], 'nT', [1 2 3], 'outer', [0 0.15]));
roofMax = getfield_or(opts, 'roofMaxK_m', 0.130); kgm2 = getfield_or(opts, 'kgPerM2', 2.0); cfd = getfield_or(opts, 'cfd', 0.8);
WB = base.WB_m; rows = {};
for xle = G.x_le
for xd = G.x_d
for t1 = G.th1
    zk = (35 + 10 * 1.69 / 1.55) / 1000 + (1.69 - xd) * tand(t1);       % tunnel roof Z at the kink, static
    if zk > roofMax, continue, end
for t2 = G.th2
for b = G.b
    g = struct('x_le', xle, 'x_d', xd, 'th1_deg', t1, 'th2_deg', t2, 'b_m', b);
    fl = aeroFloorDefaults(g); [fl, sh] = aeroFloorShape(fl);
    for nT = G.nT
    for ou = G.outer
        g2 = g; g2.nTunnels = nT; g2.outerExtra_m = ou; f2 = aeroFloorDefaults(g2);
        for iz = 1:numel(f2.zones), f2.zones(iz).kSpan = sh.kSpan; f2.zones(iz).dxcp = sh.dxcp; end
        [L, D, xc] = aeroFloor(f2, 35, 45);
        [HR_, HF_] = meshgrid([35 55], [25 45]); Lc = aeroFloor(f2, HF_, HR_);
        area = (f2.design.x_e - xle) * 2 * b + 2 * ou * (1.2135 - 0.3365);
        ClA = base.ClA + cfd * L; CdA = base.CdA + D;
        CoP = (base.CoP * base.ClA + cfd * L * (WB - xc) / WB - D * 0.06 / WB) / ClA;
        dP = sens.dPdClA * (cfd * L - cfd * base.floorRef.ClA) + sens.dPdCdA * (D - base.floorRef.CdA) + sens.dPdCoP * (CoP - base.CoPref) ...
            + sens.dPdkg * kgm2 * (area - base.floorRef.area_m2);
        rows(end + 1, :) = {xle, xd, t1, t2, b, nT, ou, zk, L, D, xc, min(Lc(:)) / L, sh.kSpan, area, ClA, CdA, CoP, dP}; %#ok<AGROW>
    end, end
end, end, end, end, end
T = cell2table(rows, 'VariableNames', {'x_le', 'x_d', 'th1', 'th2', 'b', 'nT', 'outer', 'roofZk_m', 'ClAfloor_raw', 'CdAfloor', 'xcp_m', ...
    'rhRobust', 'kSpan', 'area_m2', 'ClA_car', 'CdA_car', 'CoP_car', 'dPts'});
T = sortrows(T, 'dPts', 'descend');
end
