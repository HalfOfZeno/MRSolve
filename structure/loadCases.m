function LC = loadCases(car, opts)
%LOADCASES The design load cases of the suspension, from the car's OWN
% physics (14 Oct 2026): the lap sim's peak lateral, braking and traction
% accelerations over car.structure.speeds_mps (build_ggv), a combined
% braking-and-turning case on the friction ellipse, and the classical
% design cases - a vertical bump and a curb strike (car.structure.
% loadFactors). Each case gives the contact-patch force on every tyre
% (Fx Fy Fz in the car frame: X rearward, Y left, Z up) with the load
% transfer the car actually has (vd/four_corner_loads.m), the aero
% downforce at that speed, and the lateral / longitudinal force split by
% the weight distribution, the brake bias and the tyre loads.
%
%   LC = loadCases(car)          struct array, one per case:
%     .name, .kind ('ggv' | 'design'), .V_mps, .ax, .ay (m/s^2),
%     .corners: struct FL/FR/RL/RR each [Fx Fy Fz] (N, force ON the tyre
%       from the road), .FxAtWheelCentre (true for the driven rear under
%       traction: the drive torque comes through the half shaft, the
%       upright sees Fx at the wheel centre, as in computeAntiGeometry)
%     .staticFz: the static corner loads [FL FR RL RR] (for the travel)
%   LC = loadCases(car, opts)    opts.veh / opts.ggv to reuse, opts.V
% The lateral cases are a LEFT turn (ay > 0: right wheels outside) and
% the braking / traction cases are straight-line; suspensionStructure
% evaluates each corner as BOTH the inner and the outer wheel by mirroring.
if nargin < 2 || isempty(opts), opts = struct(); end
st = getfield_or(car, 'structure', structureDefaults());
lf = st.loadFactors;
car = carDerive(car);
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
Vs = getfield_or(opts, 'V', st.speeds_mps);
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, Vs); end
m = veh.mass_total; g = 9.81; w = veh.weight_dist_front; bias = veh.brake_bias_front;
[~, iAy] = max(ggv.ay_max); [~, iBr] = min(ggv.ax_brake_max); [~, iAc] = max(ggv.ax_accel_max);
ayMax = lf.ggvMargin * ggv.ay_max(iAy); axBrk = lf.ggvMargin * ggv.ax_brake_max(iBr); axAcc = lf.ggvMargin * ggv.ax_accel_max(iAc);
staticFz = [veh.Fz_front_static / 2, veh.Fz_front_static / 2, veh.Fz_rear_static / 2, veh.Fz_rear_static / 2];
C = {};
C{end+1} = caseAt('Max lateral (lap sim peak, left turn)', 'ggv', Vs(iAy), 0, ayMax);
C{end+1} = caseAt('Max braking (lap sim peak)', 'ggv', Vs(iBr), axBrk, 0);
C{end+1} = caseAt('Max traction (lap sim peak)', 'ggv', Vs(iAc), axAcc, 0);
C{end+1} = caseAt('Combined braking + lateral (friction ellipse, 45 deg)', 'ggv', Vs(iAy), axBrk / sqrt(2), ayMax / sqrt(2));
% design cases on one wheel: the suspension sees the full multiplier on the corner's static load
% 4 Nov 2026 (MR004): a factor may be [front rear] (structure/kerbStrikeLoads.m derives them per axle from the transient)
ax2 = @(v) v([1 1 end end]);
C{end+1} = designCase(sprintf('Bump %s g vertical (one wheel)', fmtG(lf.bumpG)), {0, 0, ax2(lf.bumpG)}, staticFz);
C{end+1} = designCase(sprintf('Curb strike %s g vertical + %s g lateral inboard (one wheel)', fmtG(lf.curbVerticalG), fmtG(lf.curbLateralG)), ...
    {0, -ax2(lf.curbLateralG), ax2(lf.curbVerticalG)}, staticFz);
LC = [C{:}];

    function c = caseAt(name, kind, V, ax, ay)
        Fdown = aero_forces(V, veh.aero, ax);
        [FL, FR, RL, RR] = four_corner_loads(veh, ax, ay, Fdown);
        Fz = [FL FR RL RR];
        % lateral: axle totals by the static weight split (yaw balance), per wheel by load
        FyF = m * ay * w; FyR = m * ay * (1 - w);
        Fy = [FyF * FL / max(FL + FR, eps), FyF * FR / max(FL + FR, eps), FyR * RL / max(RL + RR, eps), FyR * RR / max(RL + RR, eps)];
        % longitudinal: the ground force on the tyre; braking (ax < 0) points rearward (+X), by the brake bias and the load;
        % traction (ax > 0) at the driven rear, points forward (-X)
        Fx = zeros(1, 4); atWC = false;
        if ax < 0
            FxF = -m * ax * bias; FxR = -m * ax * (1 - bias);
            Fx = [FxF * FL / max(FL + FR, eps), FxF * FR / max(FL + FR, eps), FxR * RL / max(RL + RR, eps), FxR * RR / max(RL + RR, eps)];
        elseif ax > 0
            FxR = -m * ax;                                        % forward = -X
            Fx = [0, 0, FxR * RL / max(RL + RR, eps), FxR * RR / max(RL + RR, eps)];
            atWC = veh.car.powertrain.rearDriveInboard;
        end
        c = pack(name, kind, V, ax, ay, Fx, Fy, Fz, atWC);
    end

    function c = designCase(name, gVec, Fz0)
        % every wheel sees the same multiplier on its own static load (evaluated one wheel at a time by the structure driver)
        if ~iscell(gVec), gVec = num2cell(gVec); end
        Fx = gVec{1} .* Fz0; Fy = gVec{2} .* Fz0; Fz = gVec{3} .* Fz0;
        c = pack(name, 'design', 0, 0, 0, Fx, Fy, Fz, false);
    end

    function c = pack(name, kind, V, ax, ay, Fx, Fy, Fz, atWC)
        names = {'FL', 'FR', 'RL', 'RR'};
        corners = struct();
        for k = 1:4, corners.(names{k}) = [Fx(k), Fy(k), Fz(k)]; end
        c = struct('name', name, 'kind', kind, 'V_mps', V, 'ax', ax, 'ay', ay, 'corners', corners, 'FxAtWheelCentre', atWC, 'staticFz', staticFz);
    end
end

function s = fmtG(g)
if numel(g) > 1 && abs(g(1) - g(end)) > 0.005, s = sprintf('%.1f/%.1f', g(1), g(end)); else, s = sprintf('%.1f', g(1)); end
end
