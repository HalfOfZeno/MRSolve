function [hpOut, result] = optimizeCornerRanked(car, corner, opts)
%OPTIMIZECORNERRANKED The ranked (lexicographic) corner optimizer - the port
% of the rebuilt FSAE_Suspension_Sim's runOptimization.m (29 Sep 2026) onto
% the suite's car struct, closed-form solver and design limits. Starts from
% a GENERIC seed built only from the car's dimensions (opt/ranked/
% seedCornerR.m, so the answer is not anchored to any earlier hardpoint
% set), then satisfies the design targets one at a time in order of the
% points they are worth (opt/ranked/rankedTargets.m, from
% reports/ranking/ranking.mat when opt/rankingStudy.m has been run): the
% hardpoint stages (roll camber, roll-centre height, bump steer, RC
% migration, anti-geometry, KPI, scrub, caster, trail, Ackermann) and then
% the actuation stages (motion ratio for the lightest catalogue spring at
% the target ride frequency, progression 1.05), each a particle swarm +
% SQP polish holding every earlier stage within its achieved error plus its
% tolerance, under the hard constraints of opt/ranked/evaluateCornerR.m and
% evaluateActuationR.m (apex angles, pivot inclination, kingpin length,
% upright points inside the rim, heave camber, tyre and ground clearance,
% cockpit intrusion, V.3.1.1 travel inside the damper stroke, hairpin steer
% D.11.1.1.d, positive trail). Normally called through
% optimizeCorner(car, corner, struct('method', 'ranked')).
%
%   [hpOut, result] = optimizeCornerRanked(car, 'front')
%   [hpOut, result] = optimizeCornerRanked(car, 'rear', opts)
%     opts.nStarts     swarm seeds around the current design (default 12;
%                      4 for a smoke test)
%     opts.seed        'generic' (default) | 'car' (start from the car's own
%                      corner, keeps its wheel centre either way)
%     opts.targets     a rankedTargets struct (default rankedTargets(car))
%     opts.stages      'corner' | 'actuation' | 'both' (default)
%     opts.rng         random seed (default 0, so a run is repeatable)
%     opts.budget      lexOptimize budget overrides (.swarmSize, .swarmIters,
%                      .maxSwarms, .polishEvals) - for a smoke test
%     opts.progress    @(msg)
%     opts.jointPolish true (default): after the lexicographic corner stages,
%                      opt/ranked/jointPolish.m minimises the sum of every
%                      stage's scaled error with the point-valued stages held
%     opts.fixed       fixedSpec output or a raw list (16 Oct 2026): the named
%                      points are held at the CAR's own corner values (even
%                      from the generic seed) and leave the search vector
%   hpOut   the corner as the suite's hardpoint struct (cornerToHp on the
%           car's own corner as the template, so side / compliance /
%           wheel fields carry over)
%   result  .corner (ranked corner struct), .metrics (evaluateCornerR),
%           .actuation (evaluateActuationR), .cornerStages / .actuationStages
%           (per-stage value / error / target reports), .history (metrics
%           after every stage, for viz/vizStages.m), .feasible, .gMax,
%           .targets, .time_s
if nargin < 3 || isempty(opts), opts = struct(); end
corner = validatestring(corner, {'front', 'rear'});
nStarts = getfield_or(opts, 'nStarts', 12);
seedMode = getfield_or(opts, 'seed', 'generic');
stages = getfield_or(opts, 'stages', 'both');
prog = getfield_or(opts, 'progress', @(msg) []);
rng(getfield_or(opts, 'rng', 0));
t0 = tic;
rp = rankedParams(car, corner);   % the rear may have its own frame half-width (engine bay)
T = getfield_or(opts, 'targets', []);
if isempty(T), T = rankedTargets(car); end
[hpF, hpR] = carHardpoints(car);
if strcmp(corner, 'front'), hpOwn = hpF; else, hpOwn = hpR; end
if strcmp(seedMode, 'car')
    c = hpToCorner(hpOwn, rp, corner);
else
    c = seedCornerR(rp, corner);
    c.wheel.center = hpOwn.wheel.center0(:)';      % the wheel centre is a team input (wheelbase / track)
    c.wheel.center(2) = abs(c.wheel.center(2));
end
result = struct('corner', [], 'cornerStages', [], 'actuationStages', [], 'history', struct('metrics', {}, 'x', {}), 'targets', T);
stageProg = @(k, msg) prog(msg);
budget = getfield_or(opts, 'budget', struct());
F = fixedSpec(getfield_or(opts, 'fixed', {}));
cOwn = hpToCorner(hpOwn, rp, corner);                   % the held points take the car's own values
cNames = {'upper','bj'; 'upper','mf'; 'upper','mr'; 'lower','bj'; 'lower','mf'; 'lower','mr'; 'tie','outer'; 'tie','inner'};
aNames = {'pushrod','outer'; 'rocker','p1'; 'rocker','p2'; 'rocker','pushrod'; 'rocker','damper'; 'damper','chassis'};
if any(strcmp(stages, {'corner', 'both'}))
    mask = fixedMask(F, corner, joinNames(cNames), 3);
    c = holdPoints(c, cOwn, cNames, mask);
    [x, lb, ub, unpack] = rankedCornerVariables(c, rp);
    xc = packNames(cOwn, cNames); x(mask) = xc(mask);        % held at the car's value even outside the box
    lb(mask) = x(mask); ub(mask) = x(mask);
    [xr, lbr, ubr, expand] = reduceFixed(x, lb, ub, mask);
    stagesC = T.(corner).corner;
    for k = 1:numel(stagesC)                                 % the stages' variable hints refer to the full vector
        if isfield(stagesC(k), 'vars') && ~isempty(stagesC(k).vars), stagesC(k).vars = find(ismember(find(~mask), stagesC(k).vars)); end
    end
    [xr, result.cornerStages, hist] = lexOptimize(xr, lbr, ubr, @(v) evaluateCornerR(unpack(expand(v)), rp), stagesC, nStarts, corner, stageProg, budget);
    for k = 1:numel(hist), hist(k).x = expand(hist(k).x); end
    result.history = hist;
    if getfield_or(opts, 'jointPolish', true)
        % 16 Oct 2026: the stages without a price in points trade against each
        % other at their tolerances; the point-valued ones keep what they achieved
        prog(sprintf('%s joint polish of the kinematic targets', corner));
        [xr, result.polish, pinfo] = jointPolish(xr, lbr, ubr, @(v) evaluateCornerR(unpack(expand(v)), rp), stagesC, ...
            struct('polishEvals', getfield_or(budget, 'polishEvals', 4000), 'held', [result.cornerStages.held]));
        result.polishInfo = pinfo;
        d = evaluateCornerR(unpack(expand(xr)), rp);
        for k = 1:numel(result.cornerStages), result.cornerStages(k).value = d.(result.cornerStages(k).metric); result.cornerStages(k).error = stageError(d, stagesC(k)); end
        result.history(end+1) = struct('metrics', d, 'x', expand(xr));
        if pinfo.skipped, msg = sprintf('%-8s polish   nothing unmet to trade', corner);
        else, msg = sprintf('%-8s polish   %s traded (%s kept): objective %.3f -> %.3f (%s)', corner, strjoin(pinfo.traded, ', '), strjoin(pinfo.kept, ', '), pinfo.J0, pinfo.J, ternary(pinfo.improved, 'improved', 'kept')); end
        fprintf('%s\n', msg); prog(msg);
    end
    x = expand(xr); c = unpack(x);
end
if any(strcmp(stages, {'actuation', 'both'}))
    mask = fixedMask(F, corner, joinNames(aNames), 3);
    if any(mask) && isfield(cOwn, 'rocker')
        c = holdPoints(c, cOwn, aNames, mask);
        [x, lb, ub, unpack] = rankedActuationVariables(c, rp);
        xc = packNames(cOwn, aNames); x(mask) = xc(mask);
    else
        [x, lb, ub, unpack] = rankedActuationVariables(c, rp); mask(:) = false;   % nothing to hold (or the car has no rocker)
    end
    lb(mask) = x(mask); ub(mask) = x(mask);
    [xr, lbr, ubr, expand] = reduceFixed(x, lb, ub, mask);
    [xr, result.actuationStages, hist] = lexOptimize(xr, lbr, ubr, @(v) evaluateActuationR(unpack(expand(v)), rp), T.(corner).actuation, nStarts, [corner ' act'], stageProg, budget);
    x = expand(xr); c = unpack(x);
    for k = 1:numel(hist), hist(k).x = expand(hist(k).x); end
    result.history = [result.history, hist];
end
result.fixed = F;
result.corner = c;
[result.metrics, gC] = evaluateCornerR(c, rp);
gA = [];
if isfield(c, 'rocker'), [result.actuation, gA] = evaluateActuationR(c, rp); else, result.actuation = struct(); end
result.gMax = max([gC(:); gA(:); -inf]);
result.feasible = result.gMax <= 1e-4;
hpOut = cornerToHp(c, hpOwn);
result.time_s = toc(t0);
prog(sprintf('%s ranked optimizer done in %.0f s: %s (max constraint %.3g)', corner, result.time_s, ternary(result.feasible, 'feasible', 'INFEASIBLE'), result.gMax));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end

function n = joinNames(names)
n = cellfun(@(a, b) [a '.' b], names(:, 1), names(:, 2), 'UniformOutput', false)';
end

function x = packNames(c, names)
x = zeros(1, 3 * size(names, 1));
for k = 1:size(names, 1), x(3*k-2:3*k) = c.(names{k,1}).(names{k,2}); end
end

function c = holdPoints(c, cOwn, names, mask)
% copy the held coordinates from the car's own corner into the seed
for k = 1:size(names, 1)
    idx = 3*k-2:3*k;
    if any(mask(idx)) && isfield(cOwn, names{k,1}) && isfield(cOwn.(names{k,1}), names{k,2})
        w = cOwn.(names{k,1}).(names{k,2});
        if isfield(c, names{k,1}) && isfield(c.(names{k,1}), names{k,2}), v = c.(names{k,1}).(names{k,2}); else, v = w; end
        v(mask(idx)) = w(mask(idx)); c.(names{k,1}).(names{k,2}) = v;
    end
end
end
