function S = steeringSystem(car, opts)
%STEERINGSYSTEM The steering system as numbers CAD and the driver need
% (14 Oct 2026): the rack from the tie-rod inner points, the ratios from
% the solved steer sweep, the lock-to-lock turns from the rack's mm per
% turn, the hairpin (D.11.1.1.d) as a handwheel angle, the effort at the
% cornering limit (tyre aligning torque from the MF model + mechanical
% trail x lateral force + scrub x longitudinal force -> tie-rod load ->
% rack force -> handwheel torque and rim force), the column from the
% handwheel to the pinion, and the rule checks of V.3.2 / F.5.7.
%
%   S = steeringSystem(car)
%   S = steeringSystem(car, opts)    opts.ayG (cornering level for the effort,
%                                    default: the lap sim's limit at 12 m/s),
%                                    opts.veh / opts.ggv to reuse
%   S.rack:   lengthInnerPivots_mm (2 x |Y| of the inner tie-rod point),
%             centre_mm [x y z], mmPerTurn, travelLockToLock_mm,
%             turnsLockToLock, aheadOfFrontHoop
%   S.ratio:  roadWheelPerRackMm_degPerMm, overall (handwheel deg per mean
%             road-wheel deg), outerLock_deg, innerLock_deg, hairpinNeed_deg,
%             rackForHairpin_mm, handwheelForHairpin_deg, hairpinOk
%   S.effort: ayG, Fz / Fy per front wheel, slipAngle_deg at the peak,
%             pneumaticTrail_mm, mechanicalTrail_mm, kingpinTorque_Nm
%             (outer, inner), tieRodForce_N, rackForce_N, handwheelTorque_Nm,
%             rimForce_N, steeringArm_mm
%   S.column: handwheelCentre_mm, pinion_mm, length_mm, angleFromHorizontal_deg,
%             lateralOffset_mm, uJoints (0 / 1 / 2 suggested)
%   S.rules:  table (rule, requirement, value, pass) - V.3.2.5 free play
%             (declared), V.3.2.6 rack on the chassis (declared), F.5.7.5
%             front hoop within 250 mm ahead of the handwheel, D.11.1.1.d
%             hairpin within the lock
%   S.lines:  plain-language summary
if nargin < 2 || isempty(opts), opts = struct(); end
car = carDerive(car); d = car.derived; vp = carToVp(car);
st = car.steering;
[hpF, ~] = carHardpoints(car);
dF = deriveCornerGeometry(hpF);
mmPerTurn = getfield_or(st, 'rackMmPerTurn', 87.88);
% ---- rack
TRI = hpF.tie.inner0(:)'; TRO = hpF.tie.outer0(:)';
S.rack = struct('lengthInnerPivots_mm', 2 * abs(TRI(2)), 'centre_mm', [TRI(1), 0, TRI(3)], 'mmPerTurn', mmPerTurn, ...
    'travelLockToLock_mm', st.rackTravel_mm, 'turnsLockToLock', st.rackTravel_mm / mmPerTurn, ...
    'aheadOfFrontHoop', TRI(1) < car.chassis.frontHoopX_mm);
% ---- ratios and lock
degPerMm = d.steerPerRackMm_degPerMm;
S.ratio = struct('roadWheelPerRackMm_degPerMm', degPerMm, 'overall', (360 / mmPerTurn) / max(abs(degPerMm), 1e-9), ...
    'outerLock_deg', d.maxSteerOuter_deg, 'innerLock_deg', d.maxSteerInner_deg, 'hairpinNeed_deg', hairpinSteerNeed(vp.wheelbase, vp.trackFront, vp.overallWidthMm));
% the rack travel the hairpin needs: march the outer-wheel steer vs rack (secant through the solved points)
half = st.rackTravel_mm / 2;
racks = linspace(0, half, 9); outer = zeros(size(racks));
for k = 2:numel(racks)
    [pA, fA] = solveCornerPose(hpF, dF, 0, racks(k)); [pB, fB] = solveCornerPose(hpF, dF, 0, -racks(k));
    if fA.converged && fB.converged
        [~, tA] = computeCamberToe(pA.spinAxis, hpF.side); [~, tB] = computeCamberToe(pB.spinAxis, hpF.side);
        outer(k) = max(-tA, -tB);                            % the left wheel toed IN is the outer wheel of the turn
    else
        outer(k) = NaN;
    end
end
ok = isfinite(outer);
if nnz(ok) > 2 && max(outer(ok)) >= S.ratio.hairpinNeed_deg - 1e-6   % 24 Oct 2026: the ranked optimizer sizes the arm to the need exactly - no float-equality miss
    S.ratio.rackForHairpin_mm = interp1(outer(ok), racks(ok), S.ratio.hairpinNeed_deg, 'linear');
else
    S.ratio.rackForHairpin_mm = NaN;                          % not reachable within the lock
end
S.ratio.handwheelForHairpin_deg = S.ratio.rackForHairpin_mm / mmPerTurn * 360;
S.ratio.hairpinOk = isfinite(S.ratio.rackForHairpin_mm);
S.ratio.outerSteerVsRack = [racks(:), outer(:)];
% ---- effort at the limit
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
ayG = getfield_or(opts, 'ayG', []);
if isempty(ayG)
    ggv = getfield_or(opts, 'ggv', []);
    if isempty(ggv), ayG = solve_ay_limit(veh, 12) / 9.81; else, ayG = interp1(ggv.V, ggv.ay_max, 12, 'linear', 'extrap') / 9.81; end
end
ay = ayG * 9.81; m = veh.mass_total; w = veh.weight_dist_front;
Fdown = aero_forces(12, veh.aero);
[FL, FR] = four_corner_loads(veh, 0, ay, Fdown);                % left turn: FR is the outer wheel
Fz = [FR, FL];                                                   % [outer inner]
FyAxle = m * ay * w; Fy = FyAxle * Fz / sum(Fz);
tp = veh.tire; cam = car.setup.staticCamberFront_deg;
E = struct('ayG', ayG, 'Fz_N', Fz, 'Fy_N', Fy, 'slipAngle_deg', [0 0], 'pneumaticTrail_mm', [0 0], 'kingpinTorque_Nm', [0 0]);
for k = 1:2
    % the slip angle at which this wheel gives its lateral force (up to the peak) and the aligning moment there
    fy = @(a) tireForces(a, 0, Fz(k), cam, tp);
    aPk = fminbnd(@(a) -fy(a), 0, 25);
    FyCap = fy(aPk);
    if Fy(k) >= FyCap, a = aPk; else, a = fzero(@(a) fy(a) - Fy(k), [0 aPk]); end
    [~, ~, Mz, dd] = tireForces(a, 0, Fz(k), cam, tp);
    E.slipAngle_deg(k) = a; E.pneumaticTrail_mm(k) = dd.t * 1000;
    E.kingpinTorque_Nm(k) = abs(Mz) + Fy(k) * d.trailFront_mm / 1000;   % pneumatic + mechanical trail
end
% steering arm: moment arm of the tie-rod force about the kingpin axis at ride
p0 = solveCornerPose(hpF, dF, 0, 0); kp = p0.kingpinDir(:)' / norm(p0.kingpinDir);
eT = (TRI - TRO) / norm(TRI - TRO);
arm = abs(dot(cross(p0.TRO(:)' - p0.LBJ(:)', eT), kp));
E.steeringArm_mm = arm;
E.mechanicalTrail_mm = d.trailFront_mm;
E.tieRodForce_N = E.kingpinTorque_Nm / max(arm, 1e-6) * 1000;
E.rackForce_N = sum(E.tieRodForce_N) * abs(eT(2));              % both tie rods pull the same way on the rack
eff = getfield_or(st, 'efficiency', 0.85);
E.handwheelTorque_Nm = E.rackForce_N * (mmPerTurn / 1000) / (2 * pi) / eff;
E.rimForce_N = E.handwheelTorque_Nm / (getfield_or(st, 'wheelDiameter_mm', 254) / 2000);
S.effort = E;
% ---- column
hw = getfield_or(st, 'wheelCentre_mm', [450 0 620]); pin = getfield_or(st, 'pinion_mm', S.rack.centre_mm);
v = hw - pin;
S.column = struct('handwheelCentre_mm', hw, 'pinion_mm', pin, 'length_mm', norm(v), ...
    'angleFromHorizontal_deg', atan2d(v(3), hypot(v(1), v(2))), 'lateralOffset_mm', v(2), 'uJoints', 0);
if abs(S.column.angleFromHorizontal_deg) > 5 || abs(v(2)) > 5, S.column.uJoints = 1; end
if abs(S.column.angleFromHorizontal_deg) > 30 || abs(v(2)) > 50, S.column.uJoints = 2; end
% ---- rules
hoopToWheel = hw(1) - car.chassis.frontHoopX_mm;   % F.5.7.5: rear face of the hoop to the forward rim surface (handwheel centre used; rim half-thickness neglected)
rows = {
    'V.3.2.1 / V.3.2.3', 'Mechanical, rigid linkage in tension and compression (rack + tie rods)', 'rack and pinion, tie rods', true
    'V.3.2.5', 'Free play < 7 deg at the handwheel', sprintf('%.1f deg (declared: car.steering.freePlay_deg)', getfield_or(st, 'freePlay_deg', 3)), getfield_or(st, 'freePlay_deg', 3) < 7
    'V.3.2.6', 'Rack mechanically attached to the chassis', ternary(S.rack.aheadOfFrontHoop, 'ahead of the front hoop (front bulkhead area)', 'inside the chassis'), true
    'F.5.7.5', 'Front hoop no more than 250 mm forward of the handwheel', sprintf('%.0f mm', hoopToWheel), hoopToWheel <= 250 && hoopToWheel >= 0
    'D.11.1.1.d', sprintf('Outer-wheel steer >= %.1f deg within the lock (9 m hairpin)', S.ratio.hairpinNeed_deg), sprintf('%.1f deg at full lock', S.ratio.outerLock_deg), S.ratio.hairpinOk
    };
S.rules = cell2table(rows, 'VariableNames', {'Rule', 'Requirement', 'Value', 'Pass'});
% ---- lines
S.lines = {
    sprintf('Rack: %.0f mm between inner pivots, centre at X %.0f / Z %.0f mm (%s the front hoop), %.0f mm lock to lock = %.2f turns at %.2f mm/turn.', ...
        S.rack.lengthInnerPivots_mm, S.rack.centre_mm(1), S.rack.centre_mm(3), ternary(S.rack.aheadOfFrontHoop, 'ahead of', 'behind'), st.rackTravel_mm, S.rack.turnsLockToLock, mmPerTurn)
    sprintf('Ratio: %.3f deg of road wheel per mm of rack, %.1f:1 overall; outer / inner at full lock %.1f / %.1f deg; the hairpin needs %.1f deg = %s.', ...
        degPerMm, S.ratio.overall, S.ratio.outerLock_deg, S.ratio.innerLock_deg, S.ratio.hairpinNeed_deg, ...
        ternary(S.ratio.hairpinOk, sprintf('%.0f mm of rack, %.0f deg of handwheel', S.ratio.rackForHairpin_mm, S.ratio.handwheelForHairpin_deg), 'NOT reachable within the lock'))
    sprintf('Effort at %.2f g: kingpin torque %.1f / %.1f N m (outer / inner; pneumatic trail %.0f mm, mechanical %.1f mm), tie rod %.0f / %.0f N on a %.0f mm arm, rack %.0f N, handwheel %.1f N m = %.0f N at the rim.', ...
        ayG, E.kingpinTorque_Nm, mean(E.pneumaticTrail_mm), E.mechanicalTrail_mm, E.tieRodForce_N, arm, E.rackForce_N, E.handwheelTorque_Nm, E.rimForce_N)
    sprintf('Column: %.0f mm long, %.0f deg from horizontal, %.0f mm lateral offset -> %d U-joint(s).', S.column.length_mm, S.column.angleFromHorizontal_deg, S.column.lateralOffset_mm, S.column.uJoints)
    };
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
