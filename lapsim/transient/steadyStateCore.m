function [ay, rd, q, converged, o] = steadyStateCore(M, u, v, ctrl, q0)
%STEADYSTATECORE The Newton solve of steadyStateTurn, written so MATLAB Coder can compile it WHOLE (16 Nov 2026,
% speed-up B: the solve used to cross the MATLAB / C boundary ~300 times per point, re-sending the model struct each
% time, and each crossing ran a full RK4 step at dt = 0, i.e. four identical derivative evaluations). Same algorithm,
% same tolerances and limits as steadyStateTurn (which calls this, compiled as steadyStateCore_mex when it verifies);
% one transientDerivs per force evaluation.
%   [ay, rd, q, converged, o] = steadyStateCore(M, u, v, ctrl, q0)
%   M     model struct with CDA = Crr = 0 and no mmmDiff field (steadyStateTurn prepares it)
%   u, v  body-frame velocity (m/s); ctrl = [delta 0 0 gear 0 0 1]; q0 4 x 1 start [ay z phi theta] (NaN = cold start)
%   ay    lateral acceleration (m/s^2); rd yaw acceleration (rad/s^2, N = rd * Izz); q the solution; o derivs output
if any(~isfinite(q0))
    Fdown = 0.5 * M.rho * (u^2 + v^2) * M.CLA;
    kw0 = lut1m(M.trvGrid0, M.trvGridD, M.kwTab, [0 0 0 0]);
    q = [0; -Fdown / sum(kw0); 0; 0];
else
    q = q0(:);
end
scale = [1 1e3 1e2 1e2]';
tol = 1e-6;
lag = zeros(8, 1); hasLag = false;
[f, o, lag] = resid(q, u, v, ctrl, M, lag, hasLag); hasLag = true;
J = zeros(4, 4); haveJ = false; sinceJ = 99; converged = false;
for it = 1:60
    if norm(f .* scale) < tol, converged = true; break, end
    if ~haveJ || sinceJ >= 3
        J = zeros(4, 4); h = [1e-3 1e-5 1e-5 1e-5];
        for k = 1:4
            qk = q; qk(k) = qk(k) + h(k);
            fk = resid(qk, u, v, ctrl, M, lag, hasLag);
            J(:, k) = (fk - f) / h(k);
        end
        sinceJ = 0; haveJ = true;
        if ~all(isfinite(J(:))) || rcond(J) < 1e-14, break, end
    end
    dq = J \ f;
    dq = max(min(dq, [5 0.02 0.05 0.05]'), -[5 0.02 0.05 0.05]');
    accepted = false; lam = 1;
    qNew = q; fNew = f; oNew = o; lagNew = lag;
    for bt = 1:4
        qNew = q - lam * dq;
        [fNew, oNew, lagNew] = resid(qNew, u, v, ctrl, M, lag, hasLag);
        if norm(fNew .* scale) < norm(f .* scale), accepted = true; break, end
        lam = 0.5 * lam;
    end
    if ~accepted && sinceJ > 0
        haveJ = false; continue
    end
    q = qNew; f = fNew; o = oNew; lag = lagNew;
    sinceJ = sinceJ + 1;
end
if ~converged && norm(f .* scale) < 100 * tol, converged = true; end
ay = q(1); rd = o.rd;
end

function [f, o, lag] = resid(q, u, v, ctrl, M, lag0, hasLag)
ay = q(1); r = ay / u;
x = zeros(M.nStates, 1);
x(4) = u; x(5) = v; x(6) = r; x(7) = q(2); x(8) = q(3); x(9) = q(4);
x(25:28) = M.tyreTopt;
x(13:16) = (u - M.y(:) * r) / M.R;
if hasLag, x(13:16) = lag0(1:4); x(17:20) = lag0(5:8); end
uDof = M.nStates >= 36 && M.unsprungDof > 0.5;
for k = 1:25
    [~, o] = transientDerivs(x, ctrl, M);
    dF = max(abs(o.FySS(:) - x(17:20)));
    dK = max(abs(o.kappaSS(:)));
    x(17:20) = o.FySS(:);
    x(13:16) = x(13:16) ./ (1 + o.kappaSS(:));
    dZ = 0;
    if uDof
        zu = ((M.Ws(:) - o.FzLink(:)) ./ M.kt(:)); dZ = max(abs(zu - x(29:32))); x(29:32) = zu;
    end
    if dF < 1e-3 && dK < 1e-6 && dZ < 1e-7, break, end
end
[~, o] = transientDerivs(x, ctrl, M);
lag = [x(13:16); x(17:20)];
ayNew = o.vd + u * r;
f = [ayNew - ay; o.zdd; o.phidd; o.thdd];
end
