function [cop, info] = optimizeCoP(car, scoreFn, Vstab, opts)
%OPTIMIZECOP Aero-balance (centre-of-pressure front share) target that maximises the event score subject to yaw stability
% at the limit (3 Nov 2026). Milliken RCVD ch. 8: the stability index at the limit, dN/dbeta at the trimmed maximum
% lateral acceleration, must stay restoring (> 0) - a CoP too far forward turns the high-speed limit into oversteer;
% Katz ch. 9 / Milliken ch. 15: rearward aero balance buys high-speed stability at a cost in balance.
%   [cop, info] = optimizeCoP(car, scoreFn, Vstab)
%   car     full-aero car (aeroConfig(..., 'full')), its own ARB already set or re-solved inside scoreFn
%   scoreFn @(c) points of car c (e.g. the FS 2027 direct score)
%   Vstab   speed(s) where stability must hold (m/s): the fastest cornering speeds of the endurance lap
%   opts.range [lo hi] CoP front share searched (default static front fraction -/+ 0.10)
%   opts.tol   golden-section tolerance on the share (default 0.005)
if nargin < 4, opts = struct(); end
P = massProperties(car); ff = P.frontFraction;
rg = getfield_or(opts, 'range', ff + [-0.10 0.10]); tol = getfield_or(opts, 'tol', 0.005);
set = @(x) setCop(car, x);
stab = @(x) minStab(bestArbMMM(set(x)), Vstab);           % stability at the ARB pair the car would run with this CoP
f = @(x) objective(x);
hist = zeros(0, 3);
g = (sqrt(5) - 1) / 2; a = rg(1); b = rg(2); c = b - g * (b - a); d = a + g * (b - a); fc = f(c); fd = f(d);
while b - a > tol
    if fc >= fd, b = d; d = c; fd = fc; c = b - g * (b - a); fc = f(c);
    else, a = c; c = d; fc = fd; d = a + g * (b - a); fd = f(d); end
end
[~, i] = max(hist(:, 2)); cop = hist(i, 1);
info = struct('ff', ff, 'history', array2table(hist, 'VariableNames', {'cop', 'score', 'stabMin_NmPerDeg'}), 'Vstab', Vstab);
    function J = objective(x)
        s = stab(x);
        if s <= 0, J = -1e3 + s; else, J = scoreFn(set(x)); end    % unstable at the limit: rejected
        hist(end+1, :) = [x, J, s];
    end
end

function c = setCop(c, x)
c.aero.CoP_front_frac = x; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end

function s = minStab(c, V)
s = inf;
for k = 1:numel(V)
    try, m = yawMomentDiagram(carDerive(c, 'standard'), V(k), mmdOneSided(c, V(k))); si = m.stabilityIndexAtLimit; if isnan(si), si = -inf; end, s = min(s, si);   % no trimmed limit found -> unstable
    catch, s = -inf; end
end
end
