function B = aeroBodyDrag(car, bp)
%AEROBODYDRAG Drag area of the bare car (no wings, no floor suction): component build-up (21 Nov 2026).
%
%   B = aeroBodyDrag(car)        MR003 defaults (aeroBodyDefaults)
%   B = aeroBodyDrag(car, bp)    bp from aeroBodyDefaults(car, overrides)
% OUTPUT B: .CdA (m^2), .ClA (m^2, + = down; the body's own lift, 0 unless bp says otherwise), .z_m (height of the drag
%   line, for the pitching moment), .x_m (x of the body lift), .rows (table: component, CdA_m2, z_m, Cd, A_m2, basis)
%
% METHOD: drag build-up by components with interference (Hoerner, "Fluid-Dynamic Drag", 1965, ch. 8 / 13; Katz, "Race
% Car Aerodynamics", 2nd ed., ch. 5 on open-wheel cars). Each row is Cd x reference area x shielding:
%   wheels        rotating wheel in ground contact, Cd on its frontal area D x W (bp.Cd_wheel); front / rear shielding
%   body          nose cone + front hatch + cockpit surround + rocker covers (bodywork r0 CAD, projected frontal area)
%   sidepods      external pods on their frontal area less the cooling inlet (the internal flow is aeroCoolingDuct's)
%   driver head   helmet above the cockpit rim (sphere-like, subcritical)
%   main hoop     tubes above the body line, cylinders in cross flow
%   suspension    every exposed link from the car's hardpoints, cross-flow principle Cd90 sin^3(phi) on d x L, only
%                 the length between the body side and the tyre inboard plane (inside the rim it is wheel drag)
%   rear          engine bay protrusions (plenum, exhaust, rear frame) outside the body silhouette: lumped
%   interference  bp.kInterference x the sum (Hoerner: junctions, gaps)
% The no-wing car this gives is checked in the tests against published FS / open-wheel values (wheels 35-50 % of an
% open-wheel car's drag, Dominy via Durham; MRSolve designAero's bare car 0.55 m^2).
if nargin < 2 || isempty(bp), bp = aeroBodyDefaults(car); end
rows = struct('component', {}, 'CdA_m2', {}, 'z_m', {}, 'Cd', {}, 'A_m2', {}, 'basis', {});
add = @(rows, n, Cd, A, k, z, b) [rows struct('component', n, 'CdA_m2', Cd * A * k, 'z_m', z, 'Cd', Cd, 'A_m2', A, 'basis', b)];
g = car.geometry; Rw = bp.wheelRadius_m; Ww = g.tireSectionWidth_m; Aw = 2 * Rw * Ww;
rows = add(rows, 'wheels front (2)', bp.Cd_wheel, 2 * Aw, bp.kShieldFront, Rw, sprintf('rotating wheel Cd %.2f x D x W (%.0f x %.0f mm) x shielding %.2f', bp.Cd_wheel, 2e3 * Rw, 1e3 * Ww, bp.kShieldFront));
rows = add(rows, 'wheels rear (2)', bp.Cd_wheel, 2 * Aw, bp.kShieldRear, Rw, sprintf('rotating wheel Cd %.2f x D x W x shielding %.2f (behind the sidepods)', bp.Cd_wheel, bp.kShieldRear));
rows = add(rows, 'body (nose, hatch, cockpit surround)', bp.Cd_body, bp.A_body_m2, 1, bp.z_body_m, sprintf('Cd %.2f on the CAD frontal area %.3f m^2 (open cockpit, blunt engine-bay base)', bp.Cd_body, bp.A_body_m2));
for k = 1:numel(bp.pods)
    p = bp.pods(k); A = max(p.A_front_m2 - p.A_inlet_m2, 0);
    rows = add(rows, ['sidepod ' p.name], bp.Cd_pod, A, 1, p.z_m, sprintf('Cd %.2f on frontal %.3f less inlet %.3f m^2', bp.Cd_pod, p.A_front_m2, p.A_inlet_m2)); %#ok<AGROW>
end
rows = add(rows, 'driver helmet', bp.Cd_helmet, bp.A_helmet_m2, 1, bp.z_helmet_m, sprintf('sphere-like Cd %.2f on %.3f m^2 above the cockpit rim', bp.Cd_helmet, bp.A_helmet_m2));
rows = add(rows, 'main hoop + braces above the body', bp.Cd_tube, bp.A_hoop_m2, 1, bp.z_hoop_m, sprintf('cylinders Cd %.2f on %.3f m^2 projected', bp.Cd_tube, bp.A_hoop_m2));
[As, zs, txt] = suspensionArea(car, bp);
rows = add(rows, 'suspension links (exposed)', bp.Cd_tube, As, 1, zs, txt);
rows = add(rows, 'engine bay / rear protrusions', 1, bp.CdA_rear_m2, 1, bp.z_rear_m, 'lumped CdA (ASSUMPTION)');
S = sum([rows.CdA_m2]); zS = sum([rows.CdA_m2] .* [rows.z_m]) / S;
rows = add(rows, 'interference / excrescence', bp.kInterference, S, 1, zS, sprintf('%.0f %% of the components (Hoerner)', 100 * bp.kInterference));
B = struct();
B.rows = struct2table(rows);
B.CdA = sum(B.rows.CdA_m2); B.z_m = sum(B.rows.CdA_m2 .* B.rows.z_m) / B.CdA;
B.ClA = bp.ClA_body_m2; B.x_m = bp.x_bodyLift_m;
B.wheelShare = sum(B.rows.CdA_m2(1:2)) / B.CdA;
B.source = 'aeroBodyDrag (component build-up, 21 Nov 2026)';
end

function [A, z, txt] = suspensionArea(car, bp)
% exposed projected area x sin^3(phi) of the links of both axles, both sides (mirror of the left corner)
A = 0; Az = 0; n = 0;
for ax = {'hpFront', 'hpRear'}
    h = car.geometry.(ax{1}); isF = strcmp(ax{1}, 'hpFront');
    yIn = bp.yBody_m(1 + ~isF); yOut = bp.yTyreIn_m(1 + ~isF);
    L = {}; D = [];
    L{end + 1} = [h.upper.legPoints(1, :); h.upper.ballJoint0]; D(end + 1) = bp.d_arm_m;
    L{end + 1} = [h.upper.legPoints(2, :); h.upper.ballJoint0]; D(end + 1) = bp.d_arm_m;
    L{end + 1} = [h.lower.legPoints(1, :); h.lower.ballJoint0]; D(end + 1) = bp.d_arm_m;
    L{end + 1} = [h.lower.legPoints(2, :); h.lower.ballJoint0]; D(end + 1) = bp.d_arm_m;
    L{end + 1} = [h.tie.inner0; h.tie.outer0]; D(end + 1) = bp.d_tie_m;
    L{end + 1} = [h.pushrod.inboardOnArm; h.bellcrank.pushrodArmPoint0]; D(end + 1) = bp.d_push_m;
    if ~isF && isfield(h, 'driveshaft') && isfield(h.driveshaft, 'inner0') && isfield(h.driveshaft, 'outer0')
        L{end + 1} = [h.driveshaft.inner0; h.driveshaft.outer0]; D(end + 1) = bp.d_shaft_m;
    elseif ~isF
        L{end + 1} = [[h.wheel.center0(1), 0.25e3, h.wheel.center0(3)]; h.wheel.center0]; D(end + 1) = bp.d_shaft_m;
    end
    for k = 1:numel(L)
        p = L{k} / 1000; e = p(2, :) - p(1, :); len = norm(e); u = e / len;
        % clip to the exposed band yIn < |y| < yOut
        y0 = abs(p(1, 2)); y1 = abs(p(2, 2));
        if abs(y1 - y0) < 1e-9, f = double(y0 > yIn && y0 < yOut);
        else, t0 = (yIn - y0) / (y1 - y0); t1 = (yOut - y0) / (y1 - y0); ts = sort([t0 t1]); f = max(0, min(1, ts(2)) - max(0, ts(1))); end
        s = sqrt(1 - u(1)^2);                       % sin(phi), phi = angle to the free stream (x)
        a = 2 * D(k) * len * f * s^3;               % both sides
        A = A + a; Az = Az + a * mean(p(:, 3)); n = n + 1;
    end
end
z = Az / max(A, 1e-12);
txt = sprintf('%d links per side from car.geometry hardpoints, d %.1f / %.1f / %.1f / %.1f mm (arms / tie / pushrod / shaft), exposed |y| %.0f-%.0f (F) %.0f-%.0f (R) mm, Cd90 x sin^3', ...
    n, 1e3 * bp.d_arm_m, 1e3 * bp.d_tie_m, 1e3 * bp.d_push_m, 1e3 * bp.d_shaft_m, 1e3 * bp.yBody_m(1), 1e3 * bp.yTyreIn_m(1), 1e3 * bp.yBody_m(2), 1e3 * bp.yTyreIn_m(2));
end
