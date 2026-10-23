function pct = computeAntiGeometry(hp, pose, vp, mode)
%COMPUTEANTIGEOMETRY Anti-dive / anti-squat / anti-lift percentage from the
%   side-view instant centre (same general velocity-based swing-arm method
%   as computeRollCenterFV, applied to the X-Z view). mode is one of
%   'antiDiveFront', 'antiSquatRear', 'antiLiftRear'.
%
%   Milliken & Milliken, RCVD ch.17:  %anti = tan(theta) / tan(theta_100)
%     tan(theta_100) = (h/L) / (share of the brake or drive force at THIS axle)
%   i.e.  %anti-dive  = tan(theta_F) * (front brake fraction) * L/h
%         %anti-lift  = tan(theta_R) * (rear brake fraction)  * L/h
%         %anti-squat = tan(theta_R) * (rear drive fraction)  * L/h
%   theta is the side-view angle of the line from the reaction point to the
%   instant centre, positive when that line rises TOWARD the CG. The
%   reaction point is the CONTACT PATCH for outboard brakes/drive, and the
%   WHEEL CENTRE when the torque is reacted inboard (chassis-mounted brake
%   or diff with halfshafts) - see vp.frontBrakesInboard /
%   vp.rearBrakesInboard / vp.rearDriveInboard.
%
%   FIX (2026-09-24, solver code review finding S6): the previous version
%   used tan(theta_100) = (h/L) * share (share on the wrong side of the
%   fraction - overstating the result by 1/share^2, 2.6x at a 0.62 front
%   bias), always measured from the contact patch (wrong for the inboard
%   chain-driven diff's anti-squat) and used |dx|, so an instant centre on
%   the far side of the axle could never give pro-dive/pro-squat.
%   Parallel swing-arm lines (instant centre at infinity) now use their
%   common slope; with every wishbone axis parallel to X (the shipped
%   hardpoints) both lines are horizontal and the result is exactly 0%, as
%   before - see ASSUMPTIONS.md.
switch mode
    case 'antiDiveFront'
        share = vp.frontBrakeBias;     inboard = getOr(vp, 'frontBrakesInboard', false); dirToCG = +1;
    case 'antiSquatRear'
        share = vp.rearDriveBias;      inboard = getOr(vp, 'rearDriveInboard', true);    dirToCG = -1;
    case 'antiLiftRear'
        share = 1 - vp.frontBrakeBias; inboard = getOr(vp, 'rearBrakesInboard', false);  dirToCG = -1;
    otherwise
        error('computeAntiGeometry:badMode', 'Unknown anti-geometry mode "%s"', mode);
end
if share <= 0
    pct = NaN;   % this axle carries no brake/drive force
    return;
end
viewDims = [1 3];   % X, Z (side view); X is rearward, the CG is +X of the front axle
if inboard
    ref = [pose.wheelCenter(1), pose.wheelCenter(3)];
else
    ref = [pose.wheelCenter(1), pose.wheelCenter(3) - hp.wheel.staticRadius];
end
% 14 Oct 2026: arm planes cut in the longitudinal plane through the wheel
% (the instant-axis construction, swingArmLine2D's `station`); unchanged for
% X-parallel axes
station = [ref(1), pose.wheelCenter(2), ref(2)];
[pU, dU, degU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, pose.UBJ, viewDims, station);
[pL, dL, degL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, pose.LBJ, viewDims, station);
if degU || degL
    pct = NaN;   % a ball joint has no side-view velocity - construction undefined
    return;
end
[icXZ, parallelFlag] = lineIntersect2D(pU, dU, pL, dL);
if parallelFlag
    % instant centre at infinity: only the common slope dz/dx matters
    tanTheta = dirToCG * dU(2) / sign0(dU(1)) / max(abs(dU(1)), 1e-9);
else
    d = icXZ - ref;              % reaction point -> instant centre
    dxToCG = dirToCG * d(1);     % > 0 when the IC is on the CG side of the axle
    tanTheta = d(2) / sign0(dxToCG) / max(abs(dxToCG), 1e-9);
end
tanTheta100 = (vp.cgHeight / vp.wheelbase) / share;
pct = 100 * tanTheta / tanTheta100;
end

function v = getOr(s, f, default)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = default; end
end

function s = sign0(x)
% sign() that never returns 0 (a vertical line is treated as +90 deg)
s = sign(x); s(s == 0) = 1;
end
