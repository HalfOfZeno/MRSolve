function [Mz, D] = mmdDiffYawMoment(M, o, V, beta, ay, CDA, Crr)
%MMDDIFFYAWMOMENT Yaw moment of the differential at a constrained-MMM point (14 Nov 2026).
% steadyStateTurn holds the speed with an unmodelled force and free-rolling wheels, so the diff never acted on the
% yaw-moment diagram or the stability gate: a preloaded clutch pack (understeer at low ay), the coast ramp and a spool
% all gave the open-diff diagram. This puts the force that holds the speed through the driven axle's diff instead.
%
% CONTRACT
%   [Mz, D] = mmdDiffYawMoment(M, o, V, beta, ay, CDA, Crr)
%   M      transient model (transientBuildModel); M.lsd* is the diff (lsdFromDriveline), M.tp the tyre
%   o      transientDerivs output at the steady point (holdSpeed, CDA = Crr = 0 inside steadyStateTurn)
%   V, beta, ay   speed [m/s], chassis sideslip [rad], lateral acceleration [m/s^2] of the point
%   CDA, Crr      the car's real drag area [m^2] and rolling-resistance coefficient (steadyStateTurn zeroes them)
%   Mz     yaw moment of the diff about z [N m], body frame (left positive); 0 for an open diff or AWD
%   D      lsdQssAxle result (.dF, .state 0 locked / +-1 slipping, .Fcap) plus .Fdrive [N]
%
% THEORY. Constant speed: m (u' - v r) = sum Fx_body - drag - RR + F_hold = 0 with u' = 0, so the driven tyres must
% deliver F_hold = drag + RR - sum Fx_body(free rolling) - m v r: aero drag, rolling resistance and the induced drag
% of the slip angles. The diff splits it with the clutch-pack law (lsdQssAxle: locked if the torque difference the
% t/R wheel-speed offset needs fits the static capacity, else slipping), each tyre limited to the longitudinal force
% left inside its friction ellipse at the lateral force it carries (tire_peak_forces, ellipse exponent tp.ellipse_exp).
% Force difference dF = Fin - Fout -> yaw moment -dF t/2 into the turn (inner wheel pushing harder = understeer).
% Sources: Milliken & Milliken RCVD ch 8 (constrained MMM), Gadola et al. 2021 (ramp / preload law), Genta 1997 eq
% 4.31 (open diff), Smith Tune to Win ch 13 (spool push).
% APPROXIMATION (first order): superposition on the free-rolling solution. The drive force's own use of the friction
% ellipse does not reduce the lateral forces of the solve, and it adds no longitudinal load transfer (both small at
% drag-level forces; near the trimmed limit the capacity, and so Mz, goes to 0 with it).
Mz = 0; D = struct('dF', 0, 'state', 0, 'Fcap', NaN, 'Fdrive', 0);
if ~M.driveRear || (isfield(M, 'driveFront') && M.driveFront), return, end   % RWD only (lsdQssAxle covers one driven axle)
if M.lsdSd == 0 && M.lsdSc == 0 && M.lsdTpre == 0 && M.lsdTpreS == 0, return, end   % open diff: equal split, no moment
u = V * cos(beta); v = V * sin(beta); r = ay / max(u, 0.1);
Fz = o.Fz(:).'; Fy = o.Fy(:).';
Fhold = 0.5 * M.rho * V^2 * CDA + Crr * sum(Fz) - o.FxTot - M.m * v * r;
D.Fdrive = Fhold;
iD = [3 4];                                                     % RL, RR
[FyPk, FxPk] = tire_peak_forces(Fz(iD), M.tp, [0 0]);
nE = M.tp.ellipse_exp;
xAvail = FxPk .* max(1 - (abs(Fy(iD)) ./ max(FyPk, eps)).^nE, 0).^(1 / nE);
L = struct('Sd', M.lsdSd, 'Sc', M.lsdSc, 'SdS', M.lsdSdS, 'ScS', M.lsdScS, 'Fpre', M.lsdTpre / M.R, ...
    'FpreS', M.lsdTpreS / M.R, 'preloadMax', M.lsdPreMax, 'spool', double(M.lsdTpre >= 1e6), 'qssGrid', 161);
Dq = lsdQssAxle(xAvail(1), xAvail(2), Fz(iD(1)), Fz(iD(2)), Fhold, V, ay, M.tR, L, slipShapeCached(M.tp));
D.dF = Dq.dF; D.state = Dq.state; D.Fcap = Dq.Fcap;
Mz = sign(ay) * Dq.Mz;                                         % lsdQssAxle's Mz is "into the turn"; body frame left +
end

function sh = slipShapeCached(tp)
% lsdSlipShape evaluates 1201 tyre points: once per tyre, not once per diagram point
persistent tpLast shLast
if isempty(tpLast) || ~isequal(tp, tpLast), shLast = lsdSlipShape(tp); tpLast = tp; end
sh = shLast;
end
