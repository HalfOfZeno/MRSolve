function [x0, lb, ub, fieldPaths, tiltBoundDeg] = hardpointFreeVariablesAntiGeo(hp, boundMm, tiltBoundDeg)
%HARDPOINTFREEVARIABLESANTIGEO Extends config/hardpointFreeVariables.m with
%   TWO extra scalar free variables appended at the end of x: an upper-
%   wishbone chassis-axis tilt angle and a lower-wishbone chassis-axis tilt
%   angle (degrees, side-view/X-Z rotation about world Y), so the search
%   can introduce real anti-dive/anti-squat (main/optimizeHardpoints.m and
%   metrics/computeCornerDesignTargets.m previously held hp.upper.axisDir/
%   hp.lower.axisDir fixed, which is why every prior optimizer result had
%   anti-dive/anti-squat pinned near 0% - see ASSUMPTIONS.md and the
%   project doc's "Known limitation" note: axes parallel to X make the
%   side-view swing-arm construction degenerate).
%
%   core/applyFreeVariablesAntiGeo.m is the matching unpack: it applies the
%   ordinary point-based fields via the existing core/applyFreeVariables.m,
%   THEN rotates hp.upper.axisDir / hp.lower.axisDir about world Y by the
%   two trailing tilt angles (Y-axis rotation changes X/Z, i.e. exactly the
%   side-view slope computeAntiGeometry.m's swing-arm construction reads -
%   it leaves the axis's Y-component, and therefore its front-view spread
%   character, alone).
%
%   Added 2026-09-27 (Round 9d) at the team's explicit request: anti-dive
%   20-30% / anti-squat 15-25% are real targets, not deferred - this
%   requires non-flat wishbone inboard pickups, contradicting the earlier
%   "defer this decision" call now that real targets exist.
if nargin < 2 || isempty(boundMm), boundMm = 30; end
if nargin < 3 || isempty(tiltBoundDeg), tiltBoundDeg = 12; end

[x0pts, lbPts, ubPts, fieldPaths] = hardpointFreeVariables(hp, boundMm);

x0 = [x0pts, 0, 0];
lb = [lbPts, -tiltBoundDeg, -tiltBoundDeg];
ub = [ubPts, tiltBoundDeg, tiltBoundDeg];
end
