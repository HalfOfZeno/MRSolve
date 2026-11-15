function E = aeroBalanceEnvelope(car, opts)
%AEROBALANCEENVELOPE The aero balance (CoP front share) the car actually runs at across its operating envelope - speed
% x longitudinal acceleration - with the ride heights the downforce and the pitch give it (15 Nov 2026, migrating CoP,
% plan step 5).
%
%   E = aeroBalanceEnvelope(car)
%   E = aeroBalanceEnvelope(car, opts)
%     opts.V_mps   speeds (default 8:2:32)
%     opts.ax_g    longitudinal accelerations, g (default [-1.5 -1 -0.5 0 0.5 1]: braking dive to traction squat)
%     opts.stallDrop  ClA loss vs the static-height ClA at the same speed that counts as a stall flag (default 0.15)
%   E .V_mps (1 x nV) .ax_g (nA x 1)
%     .cop .ClA_m2 .hF_mm .hR_mm   nA x nV: CoP front share, lift area and the converged ride heights
%     .copStatic        CoP at the static ride heights (what a constant-CoP model uses)
%     .weightFront      static front weight fraction
%     .frontLoadShare   1 x nV, steady speed (ax = 0): (front static load + front downforce) / (weight + downforce)
%     .copRange         [min max] over the envelope;  .migration = max - min
%     .stallFlags       nA x nV logical: ClA below (1 - stallDrop) x the ax = 0 ClA at that speed
%     .mapSource .placeholder (true for a flat or example map: no migration evidence)  .lines (report text)
%
% WHY. With a ride-height map the CoP is a function of hF and hR, and those move with downforce (prop. to V^2,
% through the wheel rates) and with ax (load transfer through the springs, less the anti-dive / anti-squat share):
% aero/aero_converged iterates the two to a fixed point, exactly as the QSS does at every point of the lap. The
% balance the driver gets on the brakes at turn-in is the bottom-left of this grid, not the static number. A front wing
% that runs into its ground-effect cliff in dive shows as a CoP swing rearward plus a stall flag (Zhang & Zerihan:
% force reduction below h/c ~ 0.08; Chalmers CFS21: -43 % front-wing CL at ~1 deg pitch). Milliken RCVD ch. 15 /
% Katz ch. 9: the balance should move as little as possible across the envelope - a design target is a BAND.
% A flat map (the default) gives a single value everywhere: the grid is then honest about knowing nothing.
if nargin < 2 || isempty(opts), opts = struct(); end
V = getfield_or(opts, 'V_mps', 8:2:32); V = V(:)';
axg = getfield_or(opts, 'ax_g', [-1.5 -1 -0.5 0 0.5 1]); axg = axg(:);
drop = getfield_or(opts, 'stallDrop', 0.15);
g = 9.81;
car = carRederiveTotals(car); car.model = 'qss';                 % the scorer's QSS chain (scoring/private/fsQssVehicle)
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
veh = build_vehicle(carDerive(car, 'standard'));
ap = veh.aero;
nA = numel(axg); nV = numel(V);
cop = zeros(nA, nV); ClA = cop; hF = cop; hR = cop;
q = 0.5 * ap.rho_air * V .^ 2;
for i = 1:nA
    [Fd, ~, h, c] = aero_converged(veh, V, axg(i) * g);
    cop(i, :) = c; ClA(i, :) = Fd ./ q; hF(i, :) = h(:, 1)'; hR(i, :) = h(:, 2)';
end
[~, ~, cop0] = aeroMap(ap, getfield_or(ap, 'rideHeightFront_mm', 35), getfield_or(ap, 'rideHeightRear_mm', 45));
W = veh.mass_total * g; wf = veh.Fz_front_static / (veh.Fz_front_static + veh.Fz_rear_static);
i0 = find(axg == 0, 1);
if isempty(i0), [Fd0, ~, ~, c0] = aero_converged(veh, V, 0); else, Fd0 = ClA(i0, :) .* q; c0 = cop(i0, :); end
src = 'constants (no map)';
if isfield(ap, 'map') && isstruct(ap.map), src = getfield_or(ap.map, 'source', 'map (no source)'); end
placeholder = ~(isfield(ap, 'map') && isstruct(ap.map) && getfield_or(ap.map, 'enabled', true)) || ...
    startsWith(lower(char(src)), 'flat') || contains(lower(char(src)), 'placeholder');
E = struct();
E.V_mps = V; E.ax_g = axg;
E.cop = cop; E.ClA_m2 = ClA; E.hF_mm = hF; E.hR_mm = hR;
E.copStatic = cop0; E.weightFront = wf;
E.frontLoadShare = (veh.Fz_front_static + Fd0 .* c0) ./ (W + Fd0);
E.copRange = [min(cop(:)), max(cop(:))]; E.migration = diff(E.copRange);
E.stallFlags = ClA < (1 - drop) * ClA(max(i0, 1), :) .* ones(nA, 1);
if isempty(i0), E.stallFlags = false(nA, nV); end
E.mapSource = char(src); E.placeholder = placeholder;
[iMin, jMin] = find(cop == E.copRange(1), 1); [iMax, jMax] = find(cop == E.copRange(2), 1);
E.lines = {sprintf('Aero balance envelope (%s%s): CoP %.3f .. %.3f front (migration %.3f); static %.3f; weight %.3f front', ...
        E.mapSource, ternaryTxt(placeholder, ', NO migration evidence', ''), E.copRange, E.migration, cop0, wf), ...
    sprintf('most rearward at %.0f m/s, %+.1f g; most forward at %.0f m/s, %+.1f g; %d stall-flagged points', ...
        V(jMin), axg(iMin), V(jMax), axg(iMax), nnz(E.stallFlags)), ...
    sprintf('front share of the vertical load at steady speed: %.3f (%.0f m/s) .. %.3f (%.0f m/s)', ...
        E.frontLoadShare(1), V(1), E.frontLoadShare(end), V(end))};
end

function t = ternaryTxt(c, a, b)
if c, t = a; else, t = b; end
end
