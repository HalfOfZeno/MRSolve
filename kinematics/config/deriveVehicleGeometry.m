function geo = deriveVehicleGeometry(hpF, hpR)
%DERIVEVEHICLEGEOMETRY Wheelbase and track widths derived from the corner
%   hardpoints themselves (reference pose, wheels straight ahead), so that
%   vehicle-level geometry has ONE source of truth instead of separate
%   hand-typed numbers in config/vehicleParams.m that can drift away from
%   the hardpoints (added 2026-09-24, solver code review findings L6/S5).
%
%   geo = deriveVehicleGeometry()            % shipped hardpoints
%   geo = deriveVehicleGeometry(hpF, hpR)
%
%   geo.wheelbase  = rear wheel-centre X - front wheel-centre X   [mm]
%   geo.trackFront = 2 * |front wheel-centre Y|                     [mm]
%   geo.trackRear  = 2 * |rear  wheel-centre Y|                     [mm]
%   geo.wheelbaseBallJointMm = (mean rear BJ X) - (mean front BJ X) [mm]
%
%   Wheel centre rather than ball joint, because the contact patch sits
%   under the wheel centre (camber-induced lateral shift ignored, as
%   everywhere else in this project). The rules do not say how wheelbase
%   is measured (FSAE Rules 2027 V1.0, V.1.2 only gives the 1525 mm
%   minimum); centre-of-contact-patch to centre-of-contact-patch, wheels
%   straight ahead, is the standard definition.
%
%   PLACEHOLDER NOTE: hp.wheel.center0 is not in equations.txt (see
%   ASSUMPTIONS.md), so geo.wheelbase/track inherit that placeholder.
%   geo.wheelbaseBallJointMm uses only the REAL ball-joint X coordinates and
%   is reported alongside for comparison (1517.5 mm on the shipped data).
if nargin < 1 || isempty(hpF), hpF = frontHardpoints(); end
if nargin < 2 || isempty(hpR), hpR = rearHardpoints(); end
geo = struct();
geo.wheelbase  = hpR.wheel.center0(1) - hpF.wheel.center0(1);
geo.trackFront = 2 * abs(hpF.wheel.center0(2));
geo.trackRear  = 2 * abs(hpR.wheel.center0(2));
bjF = mean([hpF.upper.ballJoint0(1), hpF.lower.ballJoint0(1)]);
bjR = mean([hpR.upper.ballJoint0(1), hpR.lower.ballJoint0(1)]);
geo.wheelbaseBallJointMm = bjR - bjF;
end
