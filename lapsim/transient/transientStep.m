function [xn, out] = transientStep(x, ctrl, M, dt)
%TRANSIENTSTEP One fixed-step RK4 integration step of the transient model
% (four transientDerivs evaluations in one call - this is what gets compiled
% to transientStep_mex so the whole step runs in C).
%   [xn, out] = transientStep(x, ctrl, M, dt)   out = diagnostics at the START of the step
[k1, out] = transientDerivs(x, ctrl, M);
k2 = transientDerivs(x + 0.5 * dt * k1, ctrl, M);
k3 = transientDerivs(x + 0.5 * dt * k2, ctrl, M);
k4 = transientDerivs(x + dt * k3, ctrl, M);
xn = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
xn(13:16) = max(xn(13:16), 0);
end
