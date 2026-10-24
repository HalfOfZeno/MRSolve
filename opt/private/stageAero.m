function [carOut, S] = stageAero(car, ctx, opts)
%STAGEAERO The aero DESIGN stage of the whole-car optimizer (24 Oct 2026):
% patternsearch over the aero levels the lap sim sees - lift area ClA,
% centre-of-pressure front share, rear-wing angle, static front / rear ride
% heights - inside the T.7 rule box (aeroRuleBox.m), on the robust points
% objective (robustPoints.m). Drag follows the lift through the package's
% L/D: CdA = CdA_body + ClA / LD (Katz ch. 6-7; designAero's rule), so the
% optimizer pays for every m^2 of downforce in Acceleration and on the
% straights, which is what makes the knee.
%
%   [carOut, S] = stageAero(car, ctx, opts)
%     ctx           pointsContext(car, ...) (the objective's bench / courses)
%     opts.fixed    opts.fixed paths (held variables leave the search:
%                   'aero.CL', 'aero.CoP_front_frac', 'aero.rearWing.angle_deg',
%                   'aero.rideHeightFront_mm', 'aero.rideHeightRear_mm';
%                   'aero.CD' held = the car's drag kept, not the L/D rule)
%     opts.aeroEvals  patternsearch MaxFunctionEvaluations (default 60, 25 quick)
%     opts.quick, opts.LD (3.5), opts.CdA_body (0.55), opts.aeroBox, opts.progress
%   S.x0 / S.x / S.labels / S.lb / S.ub, S.points0 / S.points, S.J0 / S.J,
%   S.CdA, S.history (table), S.note, S.lines
%
% THE MAP. The lap sim reads the coefficients through aero/aeroMap.m
% (ride-height map + wing-angle deltas). A FLAT map (the default until CFD)
% is rewritten to the new constants so aeroMap returns exactly what the
% optimizer chose; a REAL map keeps its shape and is scaled (ClA / CdA) and
% shifted (CoP) to the new levels - the ride heights then matter through it.
% With the flat map the ride heights have no effect and the wing angle is
% collinear with ClA (both just add lift area); the search is still well
% posed (bounded box) but those two variables are only informative once
% the team has a map. S.note says which case applied.
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
quick = getfield_or(opts, 'quick', false);
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
box = aeroRuleBox(car, opts);
A = getfield_or(car.aero, 'A', 1);
ap0 = car.aero;
% ---- the variables ----
names = {'aero.CL', 'aero.CoP_front_frac', 'aero.rearWing.angle_deg', 'aero.rideHeightFront_mm', 'aero.rideHeightRear_mm'};
labels = {'ClA [m^2]', 'CoP front share', 'rear wing angle [deg]', 'ride height front [mm]', 'ride height rear [mm]'};
x0all = [ap0.CL * A, ap0.CoP_front_frac, getfield_or(getfield_or(ap0, 'rearWing', struct()), 'angle_deg', 0), ...
    getfield_or(ap0, 'rideHeightFront_mm', 35), getfield_or(ap0, 'rideHeightRear_mm', 45)];
lbAll = [box.ClA_min, box.CoP(1), box.angle_deg(1), box.hF_mm(1), box.hR_mm(1)];
ubAll = [box.ClA_max, box.CoP(2), box.angle_deg(2), box.hF_mm(2), box.hR_mm(2)];
free = ~ismember(names, F.paths);
if ~isfield(ap0, 'rearWing') || ~isstruct(ap0.rearWing), free(3) = false; end
holdCD = any(strcmp(F.paths, 'aero.CD'));
held = names(~free);
if ~any(free)
    carOut = car;
    S = struct('accepted', false, 'held', {held}, 'note', 'every aero variable held - nothing to optimize', 'lines', {{}});
    S.points0 = NaN; S.points = NaN; S.x0 = x0all; S.x = x0all; S.labels = labels; return
end
x0 = min(max(x0all(free), lbAll(free)), ubAll(free)); lb = lbAll(free); ub = ubAll(free);
k = numel(x0);
flatMap = isFlat(ap0);
    function c = apply(c, xf)
        xx = x0all; xx(free) = xf;
        ClA = xx(1); cop = xx(2); ang = xx(3); hF = xx(4); hR = xx(5);
        if holdCD, CdA = ap0.CD * A; else, CdA = box.CdA_body + ClA / box.LD; end
        c.aero.CL = ClA / A; c.aero.CD = CdA / A; c.aero.CoP_front_frac = cop;
        if isfield(c.aero, 'rearWing') && isstruct(c.aero.rearWing), c.aero.rearWing.angle_deg = ang; end
        c.aero.rideHeightFront_mm = hF; c.aero.rideHeightRear_mm = hR;
        if isfield(c.aero, 'map') && isstruct(c.aero.map) && isfield(c.aero.map, 'ClA')
            mp = c.aero.map;
            if flatMap
                mp.ClA = ClA * ones(size(mp.ClA)); mp.CdA = CdA * ones(size(mp.CdA)); mp.CoP = cop * ones(size(mp.CoP));
            else
                ClA0 = max(mean(mp.ClA(:)), 1e-6); CdA0 = max(mean(mp.CdA(:)), 1e-6); cop0 = mean(mp.CoP(:));
                mp.ClA = mp.ClA * (ClA / ClA0); mp.CdA = mp.CdA * (CdA / CdA0); mp.CoP = mp.CoP + (cop - cop0);
            end
            c.aero.map = mp;
        end
    end
history = table('Size', [0, k + 1], 'VariableTypes', repmat({'double'}, 1, k + 1), 'VariableNames', [names(free), {'points'}]);
nEval = 0; maxEvals = getfield_or(opts, 'aeroEvals', ternary(quick, 25, 60));
    function J = cost(u)
        xf = lb + u .* (ub - lb);
        c = apply(car, xf);
        [p, ii] = robustPoints(c, ctx);
        nEval = nEval + 1;
        if ~isfinite(p), J = 1e4;
        elseif isfield(ii, 'rules') && ~ii.rules.allPass, J = 1e3 + 10 * ii.rules.nFailed;
        else, J = -p; end
        history(end+1, :) = [num2cell(xf), {p}]; %#ok<AGROW>
        prog(min(nEval / maxEvals, 1), sprintf('aero eval %d / %d: %.1f points', nEval, maxEvals, p));
    end
[points0, info0] = robustPoints(car, ctx);
J0 = -points0;
n = @(x) (x - lb) ./ max(ub - lb, eps);
po = optimoptions('patternsearch', 'Display', 'off', 'MaxFunctionEvaluations', maxEvals, 'MaxIterations', 4 * maxEvals, ...
    'InitialMeshSize', 0.25, 'MeshTolerance', 1e-3, 'UseCompletePoll', true, 'Cache', 'on');
[u, J] = patternsearch(@cost, n(x0), [], [], [], [], zeros(1, k), ones(1, k), [], po);
x = lb + u .* (ub - lb);
% the best point actually visited (a cached or rules-penalised incumbent is not a result)
if height(history) > 0
    [pBest, ib] = max(history.points);
    if isfinite(pBest) && -pBest < J, x = history{ib, 1:k}; J = -pBest; end
end
carOut = apply(car, x);
if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
[points, info1] = robustPoints(carOut, ctx);
xx = x0all; xx(free) = x;
S = struct('x0', x0, 'x', x, 'labels', {labels(free)}, 'names', {names(free)}, 'lb', lb, 'ub', ub, 'held', {held}, ...
    'points0', points0, 'points', points, 'J0', J0, 'J', J, 'history', history, 'nEvals', nEval, 'box', box, ...
    'ClA', xx(1), 'CoP', xx(2), 'angle_deg', xx(3), 'rideHeight_mm', xx(4:5), 'CdA', carOut.aero.CD * A, 'rules', getfield_or(info1, 'rules', []));
S.accepted = isfinite(points) && points > points0 + 1e-6 && ~isempty(S.rules) && S.rules.allPass;
S.note = sprintf('%s map; CdA = %.2f + ClA / %.1f%s; box ClA <= %.2f (front %.2f + rear %.2f + floor %.2f, T.7)', ...
    ternary(flatMap, 'flat', 'shaped'), box.CdA_body, box.LD, ternary(holdCD, ' (aero.CD held: drag kept)', ''), box.ClA_max, box.front, box.rear, box.floor);
if flatMap && any(free(4:5)), S.note = [S.note, '; ride heights have no effect until car.aero.map is a real map']; end
S.lines = {sprintf('aero: ClA %.2f -> %.2f m^2, CdA %.2f -> %.2f, CoP %.2f -> %.2f, wing %.1f -> %.1f deg, ride %.0f/%.0f -> %.0f/%.0f mm; points %.1f -> %.1f (%d evals)', ...
    x0all(1), xx(1), ap0.CD * A, S.CdA, x0all(2), xx(2), x0all(3), xx(3), x0all(4), x0all(5), xx(4), xx(5), points0, points, nEval); S.note};
if ~isempty(getfield_or(info0, 'error', '')), S.lines{end+1} = ['baseline error: ' info0.error]; end
end

function f = isFlat(ap)
f = true;
if ~isfield(ap, 'map') || ~isstruct(ap.map) || ~isfield(ap.map, 'ClA'), return, end
mp = ap.map;
f = (max(mp.ClA(:)) - min(mp.ClA(:)) < 1e-9) && (max(mp.CdA(:)) - min(mp.CdA(:)) < 1e-9) && (max(mp.CoP(:)) - min(mp.CoP(:)) < 1e-9);
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
