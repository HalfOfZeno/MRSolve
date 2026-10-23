function L = computeLinkageGeometry(hp, vp, sweep)
%COMPUTELINKAGEGEOMETRY The buildability metrics of one corner that the
% design targets of the rebuilt FSAE_Suspension_Sim (29 Sep 2026) check and
% the suite did not: kingpin length, wishbone apex angles, pivot-axis
% inclination, camber change over 25 mm of heave, suspension ground
% clearance over the travel, the upright points' position inside the rim,
% and the chassis pickups' standoff from the frame side.
%
%   L = computeLinkageGeometry(hp, vp, sweep)
%     hp    : SimSuite hardpoint struct (left corner)
%     vp    : carToVp(car) (needs rimRadiusMm, tyreWidthMm, tyreRadiusMm,
%             chassisSideHalfWidth, pickupStandoffMm, kingpinLengthMinMm,
%             apexAngleRangeDeg, maxPivotInclinationDeg, maxHeaveCamberDeg,
%             minGroundClearanceMm)
%     sweep : runCornerSweep output (for heave camber and ground clearance);
%             may be [] - those two fields are then NaN
%   L.kingpinLengthMm, L.apexDeg [upper lower], L.pivotInclinationDeg
%   [upper lower] (side-view tilt of the axis, + = rear end higher),
%   L.heaveCamberDeg (max |camber(+-25) - camber(0)|), L.groundClearanceMm
%   (min over the sweep of every linkage point above the moving ground),
%   L.rimRadialMm [UBJ LBJ TRO] (radius from the wheel axis), L.rimAxialMm
%   (along the spin axis, + outboard), L.pickupStandoffMm (each chassis
%   pickup's |Y| minus the frame side half-width: [upper front, upper rear,
%   lower front, lower rear, tie inner]), and L.margins: hard-constraint
%   margins (<= 0 satisfied) for kingpin length, apex angles, pivot
%   inclination, heave camber and ground clearance, with L.marginNames.
wc = hp.wheel.center0(:)';
L = struct();
L.kingpinLengthMm = norm(hp.upper.ballJoint0 - hp.lower.ballJoint0);
L.apexDeg = [apexAngle(hp.upper), apexAngle(hp.lower)];
% the apex angle is only meaningful when the inboard legs are real pickups
% (legPoints, or a legSpread that is not the solver's 70 mm placeholder):
% the v6 wishbones carry the placeholder, so their 9-16 deg "apex" is not a
% design and does not bind (L.apexPlaceholder); the ranked optimizer's
% mounts are real and are constrained
L.apexPlaceholder = [isPlaceholderLegs(hp.upper), isPlaceholderLegs(hp.lower)];
L.pivotInclinationDeg = [inclination(hp.upper), inclination(hp.lower)];
% upright points relative to the wheel axis at ride (static camber spin axis)
sLR = 1 - 2 * strcmpi(getfield_or(hp, 'side', 'L'), 'R');
spin = [0, cosd(hp.wheel.staticCamber0), -sLR * sind(hp.wheel.staticCamber0)];
pts = [hp.upper.ballJoint0(:)'; hp.lower.ballJoint0(:)'; hp.tie.outer0(:)'];
v = pts - wc; ax = v * spin'; rad = vecnorm(v - ax * spin, 2, 2);
L.rimRadialMm = rad'; L.rimAxialMm = ax';
% chassis pickups: standoff from the frame side (the ranked optimizer's box)
legsU = wishboneLegPoints(hp.upper); legsL = wishboneLegPoints(hp.lower);
pick = [legsU; legsL; hp.tie.inner0(:)'];
L.pickupStandoffMm = (abs(pick(:, 2)) - vp.chassisSideHalfWidth)';
% from the sweep: heave camber and ground clearance
L.heaveCamberDeg = NaN; L.groundClearanceMm = NaN;
if nargin > 2 && ~isempty(sweep) && isfield(sweep, 'wheelTravel')
    ok = sweep.converged & isfinite(sweep.wheelTravel);
    if nnz(ok) > 3
        c0 = interp1(sweep.wheelTravel(ok), sweep.camberDeg(ok), 0, 'linear', 'extrap');
        c = interp1(sweep.wheelTravel(ok), sweep.camberDeg(ok), [-25 25], 'linear', 'extrap');
        L.heaveCamberDeg = max(abs(c - c0));
        gc = inf;
        tr = getfield_or(vp, 'travelDesignMm', [-30 30]);               % only the design travel, not the whole +-25 deg sweep
        for i = find(ok & sweep.wheelTravel >= tr(1) - 1e-6 & sweep.wheelTravel <= tr(2) + 1e-6)
            p = sweep.pose{i};
            ground = p.wheelCenter(3) - hp.wheel.staticRadius;
            zs = [p.UBJ(3), p.LBJ(3), p.TRO(3), p.TRI(3), legsU(:, 3)', legsL(:, 3)'];
            gc = min(gc, min(zs) - ground);
        end
        L.groundClearanceMm = gc;
    end
end
% hard-constraint margins (<= 0 satisfied), scaled to ~1 per "clearly broken"
L.marginNames = {'kingpin length', 'apex upper lo', 'apex upper hi', 'apex lower lo', 'apex lower hi', ...
    'pivot inclination upper', 'pivot inclination lower', 'heave camber', 'ground clearance'};
L.margins = [(vp.kingpinLengthMinMm - L.kingpinLengthMm) / 20, ...
    (vp.apexAngleRangeDeg(1) - L.apexDeg(1)) / 10, (L.apexDeg(1) - vp.apexAngleRangeDeg(2)) / 10, ...
    (vp.apexAngleRangeDeg(1) - L.apexDeg(2)) / 10, (L.apexDeg(2) - vp.apexAngleRangeDeg(2)) / 10, ...
    (abs(L.pivotInclinationDeg(1)) - vp.maxPivotInclinationDeg) / 5, (abs(L.pivotInclinationDeg(2)) - vp.maxPivotInclinationDeg) / 5, ...
    (L.heaveCamberDeg - vp.maxHeaveCamberDeg) / 0.5, (vp.minGroundClearanceMm - L.groundClearanceMm) / 10];
L.margins(~isfinite(L.margins)) = 0;      % no sweep: the two sweep-based margins do not bind
L.margins([2 3]) = L.margins([2 3]) * ~L.apexPlaceholder(1);   % placeholder legs: the apex limit does not bind
L.margins([4 5]) = L.margins([4 5]) * ~L.apexPlaceholder(2);
% soft packaging scores (0 when inside): upright points inside the rim with
% 20 mm of margin and 20..(width/2 + 40) mm inboard of the wheel centre
% plane; pickups inside the standoff band
rimMax = vp.rimRadiusMm - 20;
L.scoreRim = sum(max(0, L.rimRadialMm - rimMax) / 20) + sum(max(0, L.rimAxialMm + 20) / 20) + sum(max(0, -L.rimAxialMm - (vp.tyreWidthMm / 2 + 40)) / 20);   % radius inside the rim; 20 .. width/2+40 mm inboard of the wheel plane
so = vp.pickupStandoffMm;
L.scoreStandoff = sum((max(0, so(1) - L.pickupStandoffMm) + max(0, L.pickupStandoffMm - so(2))) / 20);
end

function tf = isPlaceholderLegs(arm)
tf = ~(isfield(arm, 'legPoints') && ~isempty(arm.legPoints)) && abs(getfield_or(arm, 'legSpread', 70) - 70) < 1e-9;
end

function a = apexAngle(arm)
P = wishboneLegPoints(arm); bj = arm.ballJoint0(:)';
u = P(1, :) - bj; v = P(2, :) - bj;
a = atan2d(norm(cross(u, v)), dot(u, v));
end

function a = inclination(arm)
d = arm.axisDir(:)' / norm(arm.axisDir);
a = atan2d(d(3), d(1));
if a > 90, a = a - 180; elseif a < -90, a = a + 180; end     % an axis is a line: fold to (-90, 90]
end
