function [thetaSol, resid, converged, info] = robustFzero(f, thetaGuess, scanRange)
%ROBUSTFZERO Find the root of f(theta) = 0 NEAREST thetaGuess, robustly:
%   step outward from the guess (alternating sides) until f changes sign,
%   then polish that bracket with fzero. This is the over-articulation /
%   geometric-singularity guard for the whole solver: if no sign change is
%   found within +/-scanRange degrees, converged = false is returned with
%   the reason, instead of a wrong or NaN answer.
%
%   [thetaSol, resid, converged, info] = robustFzero(f, thetaGuess, scanRange)
%   scanRange : search half-width [deg] (default 60). The loop-closure
%               equations are 360-periodic and generally have a second root
%               (a flipped assembly, e.g. the upper arm folded over), so the
%               window is what restricts the answer to the PHYSICAL branch:
%               callers use +-60 deg around the reference angle for a fresh
%               solve and +-20 deg around the previous step's solution when
%               continuing a sweep. "No sign change in the window" therefore
%               means "no pose on this branch" (lock-out / over-articulation,
%               or a continuation step too large) -- reason
%               'no root in window'. Pass >= 180 to search a full revolution
%               (any branch); failing that means truly 'unreachable'. Two
%               roots closer than one step (the tangency right at lock-out)
%               can be missed at the step resolution.
%   info      : scanFound, bracket, nEval (function evaluations), reason
%               ('' | 'no root in window' | 'unreachable').
%
%   REWRITTEN 2026-09-24 (independent review R1-S3/S11): the previous
%   version sampled 241 points across the whole window on every call (even
%   with a continuation seed one step away), and a fresh solve at a
%   travel extreme could report "not reachable" for a pose the
%   continuation sweep solved. Sweeps now start from ride height (see
%   core/runCornerSweep.m / runSteerBumpGrid.m) so every step is a short
%   continuation, and a typical step costs a few evaluations plus fzero.
if nargin < 3 || isempty(scanRange)
    scanRange = 60;   % deg, +/- search window around the guess
end
scanRange = min(scanRange, 180);
info = struct('scanFound', false, 'bracket', [], 'nEval', 0, 'reason', '');

step = min(0.5, scanRange / 40);          % deg; resolution of the root search
f0 = f(thetaGuess);  nEval = 1;
if f0 == 0
    thetaSol = thetaGuess; resid = 0; converged = true;
    info.scanFound = true; info.bracket = [thetaGuess thetaGuess]; info.nEval = nEval;
    return
end

nSteps = ceil(scanRange / step);
bestAbs = abs(f0);  thetaBest = thetaGuess;  residBest = f0;
tPrevP = thetaGuess; fPrevP = f0;         % last point on the + side
tPrevM = thetaGuess; fPrevM = f0;         % last point on the - side
bracket = [];
for k = 1:nSteps
    tP = thetaGuess + k * step;  fP = f(tP);
    tM = thetaGuess - k * step;  fM = f(tM);
    nEval = nEval + 2;
    if abs(fP) < bestAbs, bestAbs = abs(fP); thetaBest = tP; residBest = fP; end
    if abs(fM) < bestAbs, bestAbs = abs(fM); thetaBest = tM; residBest = fM; end
    hitP = fPrevP * fP <= 0;
    hitM = fPrevM * fM <= 0;
    if hitP && hitM
        % both sides changed sign in the same step: take the root estimate
        % (linear interpolation) closer to the guess
        rP = tPrevP + step * fPrevP / (fPrevP - fP);
        rM = tPrevM - step * fPrevM / (fPrevM - fM);
        if abs(rP - thetaGuess) <= abs(rM - thetaGuess), hitM = false; else, hitP = false; end
    end
    if hitP, bracket = [tPrevP tP]; fb = [fPrevP fP]; break; end
    if hitM, bracket = [tM tPrevM]; fb = [fM fPrevM]; break; end
    tPrevP = tP; fPrevP = fP;  tPrevM = tM; fPrevM = fM;
end
info.nEval = nEval;

if isempty(bracket)
    thetaSol = thetaBest;  resid = residBest;  converged = false;
    if scanRange >= 180
        info.reason = 'unreachable';
    else
        info.reason = 'no root in window';
    end
    return
end
info.scanFound = true;
info.bracket = bracket;
if fb(1) == 0
    thetaSol = bracket(1); resid = 0; converged = true; return
elseif fb(2) == 0
    thetaSol = bracket(2); resid = 0; converged = true; return
end

opts = optimset('Display', 'off', 'TolX', 1e-10);
try
    [thetaSol, resid, exitflag, out] = fzero(f, bracket, opts);
    converged = exitflag > 0;
    info.nEval = info.nEval + out.funcCount;
catch
    thetaSol = mean(bracket);
    resid = f(thetaSol);
    converged = false;
end
end
