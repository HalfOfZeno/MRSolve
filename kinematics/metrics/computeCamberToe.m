function [camberDeg, toeDeg] = computeCamberToe(spinAxis, side)
%COMPUTECAMBERTOE Camber and toe from the wheel spin-axis unit vector,
%   reported in per-side (SAE-style) sign convention:
%
%     camberDeg < 0 : top of the wheel leans INBOARD (toward the vehicle
%                     centreline) - the usual static/bump camber of an FSAE
%                     car. camberDeg > 0 : top leans outboard.
%     toeDeg    > 0 : TOE-OUT - the leading edge of the tyre points
%                     outboard (this project's long-standing documented
%                     convention; note SAE J670 / ISO 8855 call toe-IN
%                     positive - flip the sign if your team uses that).
%
%   side : 'L' (default) or 'R' - the corner's hp.side. Required for a
%          right-hand corner: the SAME physical camber/toe has the opposite
%          raw spin-axis tilt on the two sides of the car.
%
%   Reference spin axis [0,1,0] (pure lateral) = zero camber, zero toe.
%   Frame: X rearward, Y outboard for the LEFT corners, Z up.
%
%   SIGN FIX (2026-09-24 solver code review, finding S2): this function
%   used to return camber = atand(a_z/a_y) and toe = atand(a_x/a_y) with no
%   side argument. Those are GLOBAL rotation angles, not camber/toe: on the
%   left corner (used by every single-corner sweep) camber came out with
%   the OPPOSITE sign to the documented "positive = top outboard"
%   convention (a front-left wheel in 26.5 mm bump, whose top moves 3.7 mm
%   inboard, reported +0.94 deg), and a left and right wheel in the same
%   physical state reported opposite signs. For a LEFT corner the toe value
%   is unchanged by this fix; the camber value flips sign. For steering
%   angles (same sign on both wheels for a common steering input) use
%   computeSteerAngle.m instead.
if nargin < 2 || isempty(side)
    side = 'L';
end
s = sideSign(side);
spinAxis = spinAxis(:)' / norm(spinAxis);
% Camber = the wheel plane's inclination to the vertical = the spin axis's
% elevation above the ground plane, asin(a_z). CHANGED 2026-09-28 (suite
% merge, review finding R4-S1): atand(a_z/a_y) is the projection onto the
% Y-Z plane and overstates camber on a STEERED wheel by 1/cos(steer)
% (about 0.2 deg at 25 deg of steer); asin(a_z) is exact for any steer.
% Toe = heading of the spin axis projected on the ground, unchanged.
sy = sign(spinAxis(2)); if sy == 0, sy = 1; end
camberGlobal = sy * asind(spinAxis(3));            % inclination to vertical (SAE J670), keeping the
                                                   % raw-axis sign convention the side argument expects
toeGlobal    = atand(spinAxis(1) / spinAxis(2));   % rotation about Z (= computeSteerAngle)
camberDeg = -s * camberGlobal;
toeDeg    =  s * toeGlobal;
end

function s = sideSign(side)
switch upper(side(1))
    case 'L', s = 1;
    case 'R', s = -1;
    otherwise
        error('computeCamberToe:badSide', 'side must be ''L'' or ''R'' (got ''%s'').', side);
end
end
