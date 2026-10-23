function mmd = yawMomentDiagram(car, V, opts)
%YAWMOMENTDIAGRAM Milliken Moment Method diagram at speed V: quasi-static
% lateral acceleration and yaw moment over a grid of chassis sideslip
% (beta) and road-wheel steer (delta), using the transient model's force
% evaluation (same tyres, same load transfer, same kinematic camber/toe).
% This is the classic stability / control map: the right-hand boundary is
% the trimmed maximum lateral acceleration, the slope of the constant-delta
% lines at the origin is the understeer gradient, and the yaw-moment
% margin at the limit says whether the car pushes or spins.
%
%   mmd = yawMomentDiagram(car, V)
%   mmd = yawMomentDiagram(car, V, opts)   opts.beta_deg (default -10:1:10),
%                                          opts.delta_deg (default 25 points
%                                          over +-max(12, 1.25 x Ackermann
%                                          steer for 2 g at V) deg),
%                                          opts.veh, opts.M (reuse)
%   mmd.beta_deg, mmd.delta_deg (grids), mmd.ay_g (nB x nD), mmd.N (yaw
%   moment, N m), mmd.CN = N/(m*g*L), mmd.trim (points with N = 0 along each
%   constant-delta line: ay_g and beta), mmd.ayMaxTrim_g,
%   mmd.stabilityIndexAtLimit (dN/dbeta at the trimmed limit, N m/deg;
%   POSITIVE = stable / front-limited "push", negative = the rear lets go
%   first), mmd.stabilityMoment_NmPerDeg (dN/dbeta at the origin, positive =
%   statically stable), mmd.controlMoment_NmPerDeg (dN/ddelta at the origin;
%   with the r = ay/V constraint this includes the yaw damping and can be
%   negative at low speed), mmd.understeerGradient_degPerG (from the delta
%   needed for trim vs ay: (delta - L/R)/ay, fitted over 0.1-0.5 g using
%   dedicated small-steer trims so it does not depend on the grid spacing)
%
% Sign conventions: x forward, y left, yaw left positive; beta = atan(v/u)
% positive when the velocity points left of the nose; delta positive = left
% steer. With beta > 0 all tyres push the car to the right; a positive
% (nose-left) yaw moment then REDUCES beta, so dN/dbeta > 0 is restoring.
if nargin < 3, opts = struct(); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
% (constrained MMM: steadyStateTurn.m holds the speed with an unmodelled
% force - no engine torque, drag or rolling resistance in the balance)
% default grids: the steer range follows the speed so the trimmed limit is
% inside the map at low speed too (Ackermann steer for 2 g at V, +25 %)
dmax = min(40, max(12, ceil(1.25 * rad2deg(M.L * 2 * M.g / V^2))));
betaG = getfield_or(opts, 'beta_deg', -10:1:10);
deltaG = getfield_or(opts, 'delta_deg', (-12:12) * (dmax / 12));
nB = numel(betaG); nD = numel(deltaG);
ay = zeros(nB, nD); N = zeros(nB, nD);
qCol = [];                                                % warm start: sweep beta within each delta column
for iD = 1:nD
    q = qCol;
    for iB = 1:nB
        [ay(iB, iD), N(iB, iD), ~, ~, q, ok] = steadyStateTurn(M, V, deg2rad(betaG(iB)), deg2rad(deltaG(iD)), q);
        if ~ok, ay(iB, iD) = NaN; N(iB, iD) = NaN; q = []; end
        if iB == 1, qCol = q; end
    end
end
mmd = struct('V', V, 'beta_deg', betaG, 'delta_deg', deltaG, 'ay_g', ay / M.g, 'N', N, ...
    'CN', N / (M.m * M.g * M.L));
% trimmed (N = 0) points along each constant-delta line, tracked by
% continuation from the origin: a constant-delta line can cross N = 0 more
% than once (the second crossing at large |beta| is the four-wheel-drift
% equilibrium), so each step outward from delta = 0 takes the crossing
% nearest the previous trim's beta and stops where the line no longer trims
trimAy = nan(1, nD); trimBeta = nan(1, nD); dNdb = nan(1, nD);
j0 = find(deltaG == 0, 1); if isempty(j0), [~, j0] = min(abs(deltaG)); end
for dir = [1 -1]
    bPrev = 0;
    if dir == 1, order = j0:nD; else, order = j0:-1:1; end
    for iD = order
        n = N(:, iD); a = ay(:, iD);
        ks = find(n(1:end-1) .* n(2:end) <= 0 & isfinite(n(1:end-1)) & isfinite(n(2:end)));
        if isempty(ks), break, end
        bc = zeros(size(ks)); ac = bc; sl = bc;
        for m = 1:numel(ks)
            k = ks(m); f = n(k) / (n(k) - n(k+1));
            bc(m) = betaG(k) + f * (betaG(k+1) - betaG(k)); ac(m) = a(k) + f * (a(k+1) - a(k));
            sl(m) = (n(k+1) - n(k)) / (betaG(k+1) - betaG(k));
        end
        [~, m] = min(abs(bc - bPrev));                   % stay on the branch that passes through the origin
        trimAy(iD) = ac(m); trimBeta(iD) = bc(m); dNdb(iD) = sl(m); bPrev = bc(m);
    end
end
mmd.trim = struct('delta_deg', deltaG, 'ay_g', trimAy / M.g, 'beta_deg', trimBeta, 'dNdbeta', dNdb);
[mmd.ayMaxTrim_g, iMax] = max(abs(trimAy) / M.g);
% stability at the trimmed limit: dN/dbeta evaluated AT the trim point
% (central difference, independent of the grid spacing)
if isfinite(trimBeta(iMax))
    bL = deg2rad(trimBeta(iMax)); dL = deg2rad(deltaG(iMax)); hb = deg2rad(0.1);
    [~, Np] = steadyStateTurn(M, V, bL + hb, dL); [~, Nm] = steadyStateTurn(M, V, bL - hb, dL);
    mmd.stabilityIndexAtLimit = (Np - Nm) / 0.2;
else
    mmd.stabilityIndexAtLimit = NaN;
end
mmd.limitPoint = struct('delta_deg', deltaG(iMax), 'beta_deg', trimBeta(iMax));
% origin derivatives by central differences on dedicated points (independent of the grids)
hb = deg2rad(0.25); hd = deg2rad(0.25);
[~, Np, ~, ~, ~, okP] = steadyStateTurn(M, V, hb, 0); [~, Nm, ~, ~, ~, okM] = steadyStateTurn(M, V, -hb, 0);
mmd.stabilityMoment_NmPerDeg = (Np - Nm) / 0.5;
if ~(okP && okM), mmd.stabilityMoment_NmPerDeg = NaN; end           % an unconverged origin point is not a derivative (2026-10-05)
[~, Np, ~, ~, ~, okP] = steadyStateTurn(M, V, 0, hd); [~, Nm, ~, ~, ~, okM] = steadyStateTurn(M, V, 0, -hd);
mmd.controlMoment_NmPerDeg = (Np - Nm) / 0.5;
if ~(okP && okM), mmd.controlMoment_NmPerDeg = NaN; end
% understeer gradient: delta = L/R + K*ay -> K = d(delta - L*ay/V^2)/d(ay).
% Fitted on dedicated trims at small steer (independent of the grid): the
% steer that trims the car at 0.1 ... 0.5 g of the trimmed limit
ayT = (0.1:0.1:0.5) * min(max(mmd.ayMaxTrim_g, 1.0), 1.5) * M.g;
dT = nan(size(ayT));
for k = 1:numel(ayT)
    dT(k) = trimSteer(M, V, ayT(k));
end
ok = isfinite(dT);
if nnz(ok) >= 3
    p = polyfit(ayT(ok) / M.g, rad2deg(dT(ok) - M.L * ayT(ok) / V^2), 1);
    mmd.understeerGradient_degPerG = p(1);
else
    mmd.understeerGradient_degPerG = NaN;
end
mmd.usFit = struct('ay_g', ayT / M.g, 'delta_deg', rad2deg(dT), 'ackermann_deg', rad2deg(M.L * ayT / V^2));
end
