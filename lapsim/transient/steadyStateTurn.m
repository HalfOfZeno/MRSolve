function [ay, N, o, x, q, converged] = steadyStateTurn(M, V, beta, delta, q0)
%STEADYSTATETURN Quasi-static force balance of the 7-DOF model held at speed
% V, chassis sideslip beta and road-wheel steer delta (the constrained
% Milliken Moment Method point): the yaw rate follows the lateral
% acceleration (r = ay/u, i.e. vdot = 0), the sprung mass sits where its
% heave, roll and pitch accelerations vanish (springs, bars, dampers at
% rest, aero), every wheel rolls freely at its own steered velocity (zero
% slip ratio), the relaxed tyre states equal their steady values, and the
% lateral acceleration is iterated to consistency. Speed is held by an
% unmodelled force (ctrl holdSpeed flag): no engine torque, drag, rolling
% resistance, or longitudinal load transfer in the balance (downforce stays).
% 14 Nov 2026: the yaw moment N includes the DIFFERENTIAL's moment when the force that holds the speed is put
% through the driven axle's diff (mmdDiffYawMoment.m, first-order superposition; zero for an open diff).
%
%   [ay, N, o, x, q, converged] = steadyStateTurn(M, V, beta, delta)
%   [...] = steadyStateTurn(M, V, beta, delta, q0)   warm start from a
%           neighbouring solution's q = [ay z phi theta] (grid sweeps)
%     ay : lateral acceleration [m/s^2] (left positive)
%     N  : residual yaw moment [N m] (zero at a trimmed steady turn)
%     o  : transientDerivs output struct at the solution
%     x  : the state vector at the solution
%     converged : false when the Newton iteration did not reach tolerance
%                 (callers should treat the point as NaN)
CDA0 = M.CDA; Crr0 = M.Crr;                                % the real values, for the diff's drive force (below)
% M.mmmDiff (set by yawMomentDiagram from car.transient.mmmDiff, default true): false = the pre-14-Nov free-rolling MMM
% (the frozen legacy scoring path). Stripped here so the compiled step never sees the field (MEX struct type).
useDiff = true; if isfield(M, 'mmmDiff'), useDiff = M.mmmDiff; M = rmfield(M, 'mmmDiff'); end
% 16 Nov 2026 (speed-up B): M.ssCore (set by yawMomentDiagram from car.transient.ssMex, default true) runs the whole
% solve in C (steadyStateCore_mex: same algorithm, one derivative evaluation per force evaluation; 4.6x faster, equal
% to 1e-14 on 126 MR002G points, tests/results/s6_ssc.txt). false = the MATLAB loop below (the frozen legacy path keeps
% it, so legacy stays bit-for-bit). Stripped here like mmmDiff (MEX struct type).
useCore = false; if isfield(M, 'ssCore'), useCore = M.ssCore; M = rmfield(M, 'ssCore'); end
M.CDA = 0; M.Crr = 0;
u = V * cos(beta); v = V * sin(beta);
gear = max(1, round(lut1(M.vGrid0, M.vGridD, M.gearLUT, V)));
ctrl = [delta 0 0 gear 0 0 1];                            % holdSpeed = 1
if useCore && M.useMex && coreMexOk()                       % x is returned empty on this path (MMM callers do not use it)
    if nargin < 5 || isempty(q0) || any(~isfinite(q0)), qs = nan(4, 1); else, qs = q0(:); end
    try
        [ay, rd, q, converged, o] = steadyStateCore_mex(M, u, v, ctrl, qs); x = [];
        N = rd * M.Izz;
        if useDiff && abs(ay) > 1e-6, N = N + mmdDiffYawMoment(M, o, V, beta, ay, CDA0, Crr0); end
        return
    catch
        coreMexOk(false);                                 % struct type mismatch (another model build): MATLAB loop
    end
end
if nargin < 5 || isempty(q0) || any(~isfinite(q0))
    % starting guess: no lateral acceleration, heave from the downforce
    Fdown = 0.5 * M.rho * V^2 * M.CLA;
    kw0 = lut1m(M.trvGrid0, M.trvGridD, M.kwTab, [0 0 0 0]);
    q = [0; -Fdown / sum(kw0); 0; 0];                    % [ay z phi theta]
else
    q = q0(:);
end
scale = [1 1e3 1e2 1e2]';                                % residual weights (m/s^2, m/s^2, rad/s^2, rad/s^2)
tol = 1e-6;
lag = [];
[f, o, x, lag] = resid(q, u, v, ctrl, M, lag);
J = []; sinceJ = 99; converged = false;
for it = 1:60
    if norm(f .* scale) < tol, converged = true; break, end
    if isempty(J) || sinceJ >= 3
        % finite-difference Jacobian (4 columns), reused for a few chord steps
        J = zeros(4, 4); h = [1e-3 1e-5 1e-5 1e-5];
        for k = 1:4
            qk = q; qk(k) = qk(k) + h(k);
            J(:, k) = (resid(qk, u, v, ctrl, M, lag) - f) / h(k);
        end
        sinceJ = 0;
        if ~all(isfinite(J(:))) || rcond(J) < 1e-14, break, end
    end
    dq = J \ f;
    dq = max(min(dq, [5 0.02 0.05 0.05]'), -[5 0.02 0.05 0.05]');   % trust region
    % backtracking: accept a step only if the scaled residual drops
    accepted = false; lam = 1;
    for bt = 1:4
        qNew = q - lam * dq;
        [fNew, oNew, xNew, lagNew] = resid(qNew, u, v, ctrl, M, lag);
        if norm(fNew .* scale) < norm(f .* scale), accepted = true; break, end
        lam = 0.5 * lam;
    end
    if ~accepted
        if sinceJ > 0, J = []; continue, end                  % stale chord Jacobian: refresh and retry
        q = qNew; f = fNew; o = oNew; x = xNew; lag = lagNew;  % fresh Jacobian and still no drop: take the small step anyway
    else
        q = qNew; f = fNew; o = oNew; x = xNew; lag = lagNew;
    end
    sinceJ = sinceJ + 1;
end
if ~converged && norm(f .* scale) < 100 * tol, converged = true; end   % close enough for a diagram point
ay = q(1);
N = o.rd * M.Izz;
% 14 Nov 2026: the speed-holding force goes through the driven axle's diff (mmdDiffYawMoment.m); 0 for an open diff
if useDiff && abs(ay) > 1e-6, N = N + mmdDiffYawMoment(M, o, V, beta, ay, CDA0, Crr0); end
end

function [f, o, x, lag] = resid(q, u, v, ctrl, M, lag0)
% residuals: [ayNew - ay ; zdd ; phidd ; thetadd] with the yaw rate tied to
% the lateral acceleration (r = ay/u so that vdot = 0), free-rolling wheels
% and the tyre lag states at their steady values
ay = q(1); r = ay / u;
x = zeros(M.nStates, 1);
x(4) = u; x(5) = v; x(6) = r; x(7) = q(2); x(8) = q(3); x(9) = q(4);
x(25:28) = M.tyreTopt;                                  % warm tyres (grip multiplier 1)
x(13:16) = (u - M.y * r) / M.R;                         % first guess: body-frame hub speed
if ~isempty(lag0), x(13:16) = lag0(1:4); x(17:20) = lag0(5:8); end
% fixed point on the relaxed states: steady lateral force (which sets the
% geometric load transfer, which sets the force) and zero slip ratio at each
% wheel's own steered velocity (omega = Vx_i / R, i.e. omega <- omega/(1+kappa_ss))
uDof = M.nStates >= 36 && getfield_or(M, 'unsprungDof', 0) > 0.5;
for k = 1:25
    [~, o] = evalF(x, ctrl, M);
    dF = max(abs(o.FySS(:) - x(17:20)));
    dK = max(abs(o.kappaSS(:)));
    x(17:20) = o.FySS(:);
    x(13:16) = x(13:16) ./ (1 + o.kappaSS(:));
    dZ = 0;
    if uDof
        % 4 Nov 2026 (MR004 36-state model): each unsprung mass at its own balance - the tyre spring carries the
        % unsprung weight plus what the suspension pushes down with (Fz = Wu + FzLink on a flat road, zr = 0). With
        % zu held at 0 the tyre loads stayed static and the trim steer came out 8 % high (step-steer check, 4 Nov).
        zu = ((M.Ws - o.FzLink) ./ M.kt).'; dZ = max(abs(zu - x(29:32))); x(29:32) = zu;
    end
    if dF < 1e-3 && dK < 1e-6 && dZ < 1e-7, break, end
end
[~, o] = evalF(x, ctrl, M);
lag = [x(13:16); x(17:20)];
ayNew = o.vd + u * r;
f = [ayNew - ay; o.zdd; o.phidd; o.thdd];
end

function [xn, o] = evalF(x, ctrl, M)
% force evaluation through the compiled step (dt = 0) when available
if M.useMex
    [xn, o] = transientStep_mex(x, ctrl, M, 0);
else
    xn = x; [~, o] = transientDerivs(x, ctrl, M);
end
end

function ok = coreMexOk(set)
% session flag: is steadyStateCore_mex present and accepting the model struct (false after its first rejection)
persistent flag
if nargin > 0, flag = set; ok = set; return, end
if isempty(flag), flag = exist('steadyStateCore_mex', 'file') == 3; end
ok = flag;
end
