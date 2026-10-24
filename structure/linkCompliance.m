function [C, info] = linkCompliance(hp, d, car, axle)
%LINKCOMPLIANCE Elastokinematic compliance of one corner DERIVED from its
% structure (24 Oct 2026): how much the wheel steers (toe) and leans
% (camber) per newton of tyre force because the links stretch, the rod
% ends and ball joints deflect, the chassis pickup tabs bend, the upright
% flexes and - at the front - the steering column / rack winds up.
%
%   [C, info] = linkCompliance(hp, d, car, axle)      axle 'front' | 'rear'
%     C.toePerFy      deg per N of OUTBOARD lateral tyre force (toe-OUT +)
%     C.camberPerFy   deg per N of outboard lateral force (SAE per-wheel camber)
%     C.toePerFx      deg per N of forward (driving) longitudinal force
%     C.camberPerFx   deg per N of forward longitudinal force
%     C.toePerMz      deg per N m of aligning moment (steering compliance only
%                     at the front; the links' own share is in toePerFy)
%     C.steerStiffness_NmPerDeg  the front steering system about the kingpin
%     info.members    the five links' axial stiffness (N/mm) and lengths
%     info.flexibility  per link: tube, rod ends, pickup, upright (mm/N)
%     info.unitLoads  the member forces under the unit loads
%
% MODEL. The upright is a rigid body; the double wishbone + tie rod are five
% axial members between chassis pickups and the three outboard joints (UBJ,
% LBJ, TRO). Under a unit tyre force the member forces come from
% structure/cornerMemberForces.m (statics on the posed corner at ride).
% Each member's elongation is
%     delta_i = f_i * (L_i / (E A_i) + 1/k_rodEnd_in + 1/k_rodEnd_out + 1/k_pickup + 1/k_upright)
% (all in series - the softest one dominates: on an FSAE car that is the
% pickup tab or the upright, not the tube). The upright's small motion
% (translation u, rotation w) must be compatible with the five elongations,
%     e_i . (u + w x (p_i - LBJ)) = delta_i            i = 1..5
% plus one rigid constraint - the lower arm does not rotate about its
% chassis axis (that is the WHEEL-TRAVEL degree of freedom: the spring, not
% the links, and the ride model already carries it). Six equations, six
% unknowns; w_x is the camber compliance and w_z the toe compliance.
% Front steering compliance (Guiggiani, Science of Vehicle Dynamics 6.18):
% the aligning moment of the lateral force at its lever arm (mechanical +
% pneumatic trail) winds the column, rack and tie rod up by Mz / k_steer,
% so the loaded wheel steers LESS than the handwheel asked - the outer wheel
% toes out of the turn: understeer that no rigid kinematic model shows.
% The chassis-torsion share of the balance is a separate, whole-car effect
% (vd/chassisComplianceLLTD.m).
%
% Numbers (car.structure.compliance): tube E A from the link catalogue
% (default 15.875 x 1.245 mm 4130: E A = 11.7 MN); rod end radial
% stiffness 25 kN/mm (a 5/16 in rod end, PLACEHOLDER); chassis pickup tab
% 15 kN/mm (a 25 mm double-shear tab on a 25 mm tube, PLACEHOLDER - measure
% it, it is usually the softest item); upright 40 kN/mm at the ball joints
% (PLACEHOLDER); steering 40 N m/deg about the kingpin (PLACEHOLDER; Narrco
% rack + column + tie rod). Every one is a registry row.
isFront = strcmp(axle, 'front');
s = getfield_or(car.structure, 'compliance', struct());
E = car.structure.material.E_MPa;                               % N/mm^2
tube = getfield_or(s, 'linkTube_mm', [15.875 1.245]);           % [OD wall]
A = pi / 4 * (tube(1)^2 - (tube(1) - 2 * tube(2))^2);           % mm^2
kRod = getfield_or(s, 'rodEndStiffness_Npmm', 25000);
kTab = getfield_or(s, 'pickupStiffness_Npmm', 15000);
kUpr = getfield_or(s, 'uprightStiffness_Npmm', 40000);
kSteer = getfield_or(car.steering, 'stiffness_NmPerDeg', 40);
u = @(v) v(:)' / max(norm(v), 1e-12);
% ---- the posed corner at ride ----
[pose, flags] = solveCornerPose(hp, d, 0, 0);
C = struct('toePerFy', 0, 'camberPerFy', 0, 'toePerFx', 0, 'camberPerFx', 0, 'toePerMz', 0, 'steerStiffness_NmPerDeg', kSteer);
info = struct('ok', false);
if ~flags.converged, return, end
UBJ = pose.UBJ(:)'; LBJ = pose.LBJ(:)'; TRO = pose.TRO(:)'; TRI = pose.TRI(:)'; WC = pose.wheelCenter(:)';
legsU = wishboneLegPoints(hp.upper); legsL = wishboneLegPoints(hp.lower);
P = {UBJ, UBJ, LBJ, LBJ, TRO};                                  % outboard point of each member
Q = {legsU(1, :), legsU(2, :), legsL(1, :), legsL(2, :), TRI};  % inboard point
names = {'upperFront', 'upperRear', 'lowerFront', 'lowerRear', 'tieRod'};
L = cellfun(@(p, q) norm(q - p), P, Q);
e = cellfun(@(p, q) u(q - p), P, Q, 'UniformOutput', false);    % outboard -> inboard
flex = L / (E * A) + 2 / kRod + 1 / kTab + 1 / kUpr;            % mm per N, per member (tube + two rod ends + tab + upright)
info.members = struct('names', {names}, 'length_mm', L, 'tubeStiffness_Npmm', E * A ./ L, 'flexibility_mmPerN', flex);
% rigid constraint: no lower-arm rotation about its chassis axis
nL = u(cross(legsL(1, :) - LBJ, legsL(2, :) - LBJ));            % normal of the lower-arm plane
% ---- unit loads at the contact patch: lateral (outboard = +y for the LEFT corner), longitudinal, aligning moment ----
F0 = 1000;                                                      % N
loads = {[0 F0 0], [F0 0 0]};                                   % [Fx Fy Fz] tyre force; Mz handled analytically below
r = zeros(2, 3);
for q = 1:2
    Fm = cornerMemberForces(hp, d, pose, loads{q}, struct());
    f = [Fm.members.upperFront, Fm.members.upperRear, Fm.members.lowerFront, Fm.members.lowerRear, Fm.members.tieRod];
    f(~isfinite(f)) = 0;
    delta = f .* flex;                                          % mm (tension +: the member gets longer, outboard point moves along -e? see below)
    % a member in tension lengthens by delta: its outboard point moves AWAY from
    % the inboard point, i.e. along -e_i, by delta  ->  e_i . dp_i = -delta_i
    Aeq = zeros(6, 6); b = zeros(6, 1);
    for i = 1:5
        rp = P{i} - LBJ;
        Aeq(i, :) = [e{i}, cross(rp, e{i})];                     % e.(u + w x rp) = e.u + w.(rp x e)
        b(i) = -delta(i);
    end
    Aeq(6, :) = [nL, 0 0 0]; b(6) = 0;
    if rcond(Aeq) < 1e-12, x = pinv(Aeq) * b; else, x = Aeq \ b; end
    w = x(4:6)';                                                % rad, small rotation of the upright
    r(q, :) = rad2deg(w) / F0;                                  % deg per N about x, y, z
    info.unitLoads.(ternary(q == 1, 'Fy', 'Fx')) = struct('members_N', f, 'delta_mm', delta, 'u_mm', x(1:3)', 'w_deg', rad2deg(w));
end
% left corner: +y is outboard; rotation about x tips the top of the wheel
% toward +y = outboard = POSITIVE SAE camber for the left wheel; rotation
% about z turns the heading toward +y = toe-OUT for the left wheel
C.camberPerFy = r(1, 1); C.toePerFy = r(1, 3);
C.camberPerFx = r(2, 1); C.toePerFx = r(2, 3);
% ---- front steering compliance about the kingpin ----
if isFront && isfinite(kSteer) && kSteer > 0
    trailMech = getfield_or(d, 'trail_mm', NaN);
    if ~isfinite(trailMech), trailMech = getfield_or(getfield_or(car, 'derived', struct()), 'trailFront_mm', 15); end
    tp = car.tires; tPneu = 1000 * getfield_or(tp, 'qDz1', 0.1) * getfield_or(tp, 'R0', 0.2286);   % mm, at Fz0
    lever = (trailMech + tPneu) / 1000;                         % m
    C.toePerMz = 1 / kSteer;                                    % deg per N m
    C.toePerFy = C.toePerFy - lever / kSteer;                   % outboard force -> toe-IN (the outer wheel, inboard-loaded, toes OUT: less steer, understeer)
    info.steering = struct('trailMech_mm', trailMech, 'trailPneu_mm', tPneu, 'toePerFy_steer', -lever / kSteer);
end
info.ok = true;
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
