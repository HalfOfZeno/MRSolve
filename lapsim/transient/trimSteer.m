function [delta, beta, info] = trimSteer(M, V, ayTarget, delta0)
%TRIMSTEER Road-wheel steer and chassis sideslip that hold the car in a
% steady (zero residual yaw moment) turn at speed V and lateral acceleration
% ayTarget - the steady-state operating point behind the understeer
% gradient, the step-steer amplitude and the corner-entry target.
%
%   [delta, beta, info] = trimSteer(M, V, ayTarget)          [rad, rad]
%   [delta, beta, info] = trimSteer(M, V, ayTarget, delta0)  initial guess
%   info.converged, info.iterations, info.o (transientDerivs output at the
%   solution), info.ackermann_rad = L*ay/V^2
%
% 2-D Newton on [N; ay - ayTarget] with the step clipped to 3 deg so the
% saturating tyre map cannot throw it. NaN outputs mean no trimmed steady
% state exists at that ay (beyond the trimmed limit) - check info.converged.
if nargin < 4 || isempty(delta0), delta0 = M.L * ayTarget / V^2; end
x = [delta0; 0];
converged = false; o = [];
for it = 1:30
    [a0, n0, o] = steadyStateTurn(M, V, x(2), x(1));
    f = [n0; a0 - ayTarget];
    if abs(f(1)) < 0.5 && abs(f(2)) < 1e-3, converged = true; break, end
    h = 1e-4;
    [a1, n1] = steadyStateTurn(M, V, x(2), x(1) + h);
    [a2, n2] = steadyStateTurn(M, V, x(2) + h, x(1));
    J = [(n1 - n0) / h, (n2 - n0) / h; (a1 - a0) / h, (a2 - a0) / h];
    if ~all(isfinite(J(:))) || rcond(J) < 1e-12, break, end
    stp = J \ f;
    stp = max(min(stp, deg2rad(3)), -deg2rad(3));
    x = x - stp;
    if abs(x(1)) > deg2rad(60) || abs(x(2)) > deg2rad(40), break, end
end
if converged, delta = x(1); beta = x(2); else, delta = NaN; beta = NaN; end
info = struct('converged', converged, 'iterations', it, 'o', o, 'ackermann_rad', M.L * ayTarget / V^2);
end
