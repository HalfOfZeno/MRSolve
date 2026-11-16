function cv = cvPosesR(c, pIn, travel, opts)
%CVPOSESR Half-shaft joint angles and plunge over every pose of a ranked rear corner (16 Nov 2026, Step 7).
% Replaces Step 6's pure-heave sweep (chassis/halfShaftSweep: wheel centre moved vertically at fixed Y) with the real
% wheel path of the corner kinematics (camber gain, scrub, toe), so both joints are checked:
%   inboard  = the angle between the shaft and the diff output axis (car Y) at the diff flange pIn
%   outboard = the angle between the shaft and the wheel spin axis (the upright rotates it with camber / toe)
%   plunge   = shaft length change from static
% Body roll needs no extra poses: relative to the body (where the diff sits) a rolled corner IS a corner at some wheel
% travel, so the travel sweep covers heave and roll; the rear has no steer.
%
%   cv = cvPosesR(c, pIn, travel)          c = ranked corner (hpToCorner), pIn = inboard joint centre [x y z] (left side,
%   cv = cvPosesR(c, pIn, travel, opts)    the diff flange from the Step 6 stations), travel [rebound jounce] mm
%   opts.outboardOffset_mm  outboard joint centre inboard of the wheel centre along the spin axis (default 0, as Step 6:
%                           the hub / upright design sets it)
%   opts.step_mm            travel step (default 2.5)
%   opts.tolerance_mm       joint-mount build tolerance (default chassis/buildTolerance: diff carriers +-2 + pickups +-2)
%   cv  .travel_mm .inboard_deg .outboard_deg .plunge_mm (n x 1) .maxInboard_deg .maxOutboard_deg .plungeRange_mm
%       .length_mm .angleTolerance_deg (atan(tol / L)) .lengthTolerance_mm .valid (all poses solved)
if nargin < 4 || isempty(opts), opts = struct(); end
o = getfield_or(opts, 'outboardOffset_mm', 0);
z = (travel(1):getfield_or(opts, 'step_mm', 2.5):travel(2)).';
if ~any(z == 0), z = sort([z; 0]); end
pose = solveTravelR(c, z, 0);
sp = pose.spin ./ vecnorm(pose.spin, 2, 2);
sp = sp .* sign(sp(:, 2));                                  % outboard-pointing (left corner: +Y)
Pout = pose.WC - o * sp;
s = Pout - pIn; L = vecnorm(s, 2, 2); u = s ./ L;
inb = acosd(min(abs(u(:, 2)), 1));                          % vs the diff output axis (car Y)
outb = acosd(min(abs(sum(u .* sp, 2)), 1));                 % vs the wheel spin axis
i0 = find(z == 0, 1);
tm = getfield_or(opts, 'tolerance_mm', 2 * buildTolerance().lin(300));
cv = struct('travel_mm', z, 'inboard_deg', inb, 'outboard_deg', outb, 'plunge_mm', L - L(i0), ...
    'maxInboard_deg', max(inb), 'maxOutboard_deg', max(outb), 'plungeRange_mm', [min(L - L(i0)), max(L - L(i0))], ...
    'length_mm', L(i0), 'angleTolerance_deg', atand(tm / L(i0)), 'lengthTolerance_mm', tm, 'valid', all(pose.valid));
end
