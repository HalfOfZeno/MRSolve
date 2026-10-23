function [thetaBc, damperLength, converged, warnMsg] = solveBellcrank(hp, d, pushrodInboardPt, thetaBcGuess)
%SOLVEBELLCRANK Closed-form bellcrank (rocker) rotation about its fixed
%   chassis axis from the rigid pushrod length, and the resulting damper
%   length. The pushrod's bellcrank pickup moves on a circle about the
%   bellcrank axis; the pushrod length |pickup - pushrodInboardPt| picks the
%   angle on that circle (circleAngle), on the branch that is zero at the
%   reference pose (circleBranch). 8 Oct 2026: replaces the robustFzero
%   search (kept as solveBellcrankIterative for the equivalence test);
%   thetaBcGuess is accepted and ignored. A travel at which the pushrod
%   cannot close returns the nearest-to-closure angle with converged = false.
if nargin < 4, thetaBcGuess = []; end %#ok<NASGU>
u = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir);
piv = hp.bellcrank.pivot(:)';
P0 = hp.bellcrank.pushrodArmPoint0(:)';
c = piv + dot(P0 - piv, u) * u;
r = norm(P0 - c);
e1 = (P0 - c) / r; e2 = cross(u, e1);
len2 = d.pushrodLength0^2;
[A, B, C] = circleCoeffs(c - pushrodInboardPt(:)', r, e1, e2, len2);
[A0, B0, C0] = circleCoeffs(c - hp.pushrod.inboardOnArm(:)', r, e1, e2, len2);
beta = circleAngle(A, B, C, circleBranch(A0, B0, C0));
converged = isfinite(beta);
warnMsg = '';
if ~converged
    warnMsg = 'Bellcrank: pushrod length not reachable at this travel (over-articulation / geometric lock-out).';
    beta = circleFallbackAngle(A, B, C);
end
thetaBc = rad2deg(beta);
damperArmCur = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, piv, u, thetaBc);
damperLength = norm(damperArmCur - hp.damper.chassisPoint(:)');
end

function [A, B, C] = circleCoeffs(dv, r, e1, e2, len2)
A = 2 * r * dot(dv, e1);
B = 2 * r * dot(dv, e2);
C = len2 - dot(dv, dv) - r^2;
end
