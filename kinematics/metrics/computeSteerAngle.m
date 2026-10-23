function steerDeg = computeSteerAngle(spinAxis)
%COMPUTESTEERANGLE Steer (road-wheel yaw) angle from the wheel spin-axis
%   unit vector, in the VEHICLE frame - the SAME sign for both front wheels
%   under a common steering input, which is what Ackermann and whole-car
%   steering logic need.
%
%   steerDeg > 0 : the wheel's heading (direction of travel, -X in this
%                  project's X-rearward frame) has rotated toward +Y, i.e.
%                  toward the LEFT-side corners' outboard direction - a
%                  LEFT turn. steerDeg < 0 is a RIGHT turn.
%
%   This is NOT toe. Toe is a per-side quantity (toe-in/toe-out relative to
%   the vehicle centreline) and flips sign between the left and right
%   wheels for the same steering input - see computeCamberToe.m, which
%   reports side-aware toe.
%
%   Added 2026-09-24 (solver code review, finding S1/S2): steering logic
%   previously used computeCamberToe's raw output, which WAS this global
%   angle - kept numerically identical here so rack/steer lookups do not
%   change, but split out so computeCamberToe can report proper per-side
%   camber/toe without breaking the steering maths.
a = spinAxis(:)' / norm(spinAxis);
steerDeg = atand(a(1) / a(2));
end
