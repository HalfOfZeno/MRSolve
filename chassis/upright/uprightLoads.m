function U = uprightLoads(car, axle, opts)
%UPRIGHTLOADS First-pass upright / hub / bearing design loads from the car's own load cases (16 Nov 2026; the
% rim-offset-agnostic upright, chassis/upright/brakeStack). Every load comes from structure/suspensionStructure: the
% lap-sim peak lateral / braking / traction / combined cases and the 3 g bump / curb design cases, each corner as the
% inner AND outer wheel, solved at its loaded pose (cornerMemberForces: the force each link puts on the upright).
%
%   U = uprightLoads(car, 'front' | 'rear')
%   U = uprightLoads(car, axle, opts)
%   opts.brake     brakeStack() output (default brakeStack(): Keizer 13" inner >= outer half set, GP200, 160-1602)
%   opts.bearingA  [a_outer a_inner] axial positions of the two hub bearing centres (mm, rel. to the tyre centreline,
%                  outboard +); default: the pair straddling the point midway between the rotor plane and the upright
%                  points, 40 mm apart (back-to-back angular contact pair)
%   opts.S         a suspensionStructure output to reuse
% U.points   table: point (UBJ, LBJ, TRO), axial a, radial r, clock angle (deg, 0 = up, + toward the rear), max |F| (N)
%            and the case, the axial room to the brake (uprightAxialMax - a, + = inside)
% U.bearing  per case: radial load on the outer / inner bearing and the axial load (N), max, and the static equivalent
%            P0 = max(Fr, 0.5 Fr + 0.26 Fa) of the worst bearing (ISO 76 angular contact 40 deg: X0 0.5, Y0 0.26) - the
%            C0 a bearing needs at S0 = 2 (shock: bump / curb) is U.bearing.C0req_N
% U.caliper  the brake-torque reaction at the two GP200 lugs (N, per lug, shear), from the peak braking Fx x loaded radius
% Hub forces: the tyre force at the contact patch (wheel centre for the driven rear under traction) is carried hub ->
% bearings; the brake torque goes rotor -> caliper -> upright (outboard brakes), so the bearings see the brake Fx as a
% force at the contact patch minus its torque.
if nargin < 3, opts = struct(); end
axle = validatestring(axle, {'front', 'rear'});
Bk = getfield_or(opts, 'brake', []); if isempty(Bk), Bk = brakeStack(); end
SS = getfield_or(opts, 'S', []); if isempty(SS), SS = suspensionStructure(car); end
R = SS.(axle); E = R.evaluations;
[hpF, hpR] = carHardpoints(car); hp = hpF; if strcmp(axle, 'rear'), hp = hpR; end
WC = hp.wheel.center0(:)'; cam = getfield_or(hp.wheel, 'staticCamber0', 0);
ax = [0, cosd(cam), -sind(cam)]; ax = ax / norm(ax);              % spin axis, outboard (left wheel), SAE camber sign
up = [0 0 1] - dot([0 0 1], ax) * ax; up = up / norm(up); rear = cross(ax, up); if rear(1) < 0, rear = -rear; end
loc = @(p) [dot(p - WC, ax), norm((p - WC) - dot(p - WC, ax) * ax), atan2d(dot(p - WC, rear), dot(p - WC, up))];
P = struct('UBJ', hp.upper.ballJoint0(:)', 'LBJ', hp.lower.ballJoint0(:)', 'TRO', hp.tie.outer0(:)');
nm = fieldnames(P); rows = cell(numel(nm), 8);
fmax = @(f) max(arrayfun(@(e) norm(e.forces.ballJoints.(f)), E));
key = struct('UBJ', 'upper', 'LBJ', 'lower', 'TRO', 'tieRodOuter');
for k = 1:numel(nm)
    g = loc(P.(nm{k})); mags = arrayfun(@(e) norm(e.forces.ballJoints.(key.(nm{k}))), E); [mx, im] = max(mags);
    rows(k, :) = {nm{k}, g(1), g(2), g(3), mx, [E(im).case ' / ' E(im).side], Bk.uprightAxialMax_mm - g(1), fmax(key.(nm{k}))};
end
U.points = cell2table(rows(:, 1:7), 'VariableNames', {'point', 'a_mm', 'r_mm', 'clock_deg', 'Fmax_N', 'case', 'roomToBrake_mm'});
% bearings: two points on the axis; the tyre force at the contact patch (or the wheel centre for traction at the driven
% rear), resolved into radial reactions at the two bearings + the axial load; the brake torque is NOT in the bearings
ba = getfield_or(opts, 'bearingA', []);
if isempty(ba)
    am = (Bk.rotorPlane_mm + min(U.points.a_mm)) / 2; ba = am + [20 -20];
end
Rl = getfield_or(hp.wheel, 'staticRadius', 255);
br = zeros(numel(E), 4);
for i = 1:numel(E)
    f = E(i).tyreForce(:)'; atWC = strcmp(axle, 'rear') && E(i).tyreForce(1) < 0 && ~contains(E(i).case, 'rak');
    p = [0, 0, -Rl]; if atWC, p = [0 0 0]; end                       % load point in (rear, axial, up) wheel coordinates
    fl = [dot(f, rear), dot(f, ax), dot(f, up)];                      % force in the same coordinates
    % two radial reactions at the bearings carry the transverse force and the moments about the two transverse axes
    % (moment balance about bearing 2: R1u = -(d_p Fu + Rl Fa) / d, R1r = -d_p Fr / d, d_p = a_load - a_2, d = a_1 - a_2);
    % the moment about the spin axis (Rl Fr) is the brake / drive torque, reacted by the caliper or the half shaft
    d = ba(1) - ba(2);
    % radial magnitudes at each bearing (both transverse components), recomputed cleanly
    M1 = [fl(1) * (p(2) - ba(2)), fl(3) * (p(2) - ba(2)) - fl(2) * p(3)];       % moments that load bearing 1 radially
    F1 = M1 / d; F2 = [fl(1) fl(3)] - F1;
    br(i, :) = [norm(F1), norm(F2), abs(fl(2)), 0];
end
[mx, im] = max(max(br(:, 1:2), [], 2));
P0 = max(max(br(:, 1:2), [], 2), 0.5 * max(br(:, 1:2), [], 2) + 0.26 * br(:, 3));
U.bearing = struct('a_mm', ba, 'spacing_mm', abs(diff(ba)), 'table', table({E.case}', {E.side}', round(br(:, 1)), round(br(:, 2)), round(br(:, 3)), round(P0), ...
    'VariableNames', {'case', 'side', 'Fr_outer_N', 'Fr_inner_N', 'Fa_N', 'P0_N'}), 'FrMax_N', mx, 'worstCase', [E(im).case ' / ' E(im).side], ...
    'P0max_N', max(P0), 'C0req_N', 2 * max(P0));
% caliper lugs: the peak braking Fx through the loaded radius, reacted at the two lugs on the bolt-circle radius A
Fxb = max(arrayfun(@(e) max(e.tyreForce(1), 0), E));                % braking: + X (rearward) on the tyre
T = Fxb * Rl;                                                        % N mm
U.caliper = struct('brakeFx_N', Fxb, 'torque_Nm', T / 1000, 'lugForce_N', T / Bk.caliper.A / 2, ...
    'lugBoltShear_N', T / Bk.caliper.A / 2, 'note', 'two lugs on the GP200 bolt-circle radius A; add the clamp-induced pad drag offset in CAD');
U.brake = Bk; U.axle = axle; U.Rl_mm = Rl;
end
