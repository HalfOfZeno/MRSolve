function R = tyreRobustness(cars, opts)
%TYREROBUSTNESS Push one or several designs through the tyre uncertainty box.
%
%   R = tyreRobustness(car)                    one design
%   R = tyreRobustness({'A', carA; 'B', carB}) several: does the ranking survive?
%   opts.nLHS (default 8)  joint Latin-hypercube samples on top of the OAT set
%   opts.bench             competitor benchmark (default: 0.97 x the FIRST design's
%                          nominal times - a rival 3 % quicker; points are then a
%                          RELATIVE score, meaningful for design comparison only)
%   opts.events            default all four
%   opts.mode              'factors' (default: MF scale factors, tp.unc) | 'physical' (8 Nov 2026: the physical box of
%                          tires/tirePhysicalBox.m, MF refitted per sample - tireEnsemble.m); opts.box, opts.factors
%   opts.pressure_kPa      physical mode: the setup tyre pressure (hot) all scenarios run at - sweep it to find the
%                          pressure whose WORST case is best (the MF 6.1 sensitivities are part of the box)
%
%   R.table     one row per design x scenario: points, event times, understeer
%               balance (mean GGV balance_indicator 10-20 m/s; >0 = understeer)
%   R.summary   per design: nominal / mean / sd / worst-case points, worst scenario,
%               mean regret (points lost vs the best design in each scenario)
%   R.tornado   one-at-a-time points swing per tyre factor (first design)
%   R.winRate   share of scenarios each design wins (ranking stability)
%
% A design is "tyre-robust" when its worst-case points stay close to its nominal and,
% when comparing designs, the same design wins in (nearly) every scenario - then the
% decision does not depend on the missing TTC data.
if nargin < 2 || isempty(opts), opts = struct(); end
if isstruct(cars), cars = {'design', cars}; end
nD = size(cars, 1);
eo = struct('nLHS', getfield_or(opts, 'nLHS', 8), 'seed', getfield_or(opts, 'seed', 1), 'mode', getfield_or(opts, 'mode', 'factors'));
for f = {'box', 'pressure_kPa', 'factors'}, if isfield(opts, f{1}), eo.(f{1}) = opts.(f{1}); end, end
E = tireEnsemble(cars{1, 2}.tires, eo);
bench = getfield_or(opts, 'bench', []);
if isempty(bench), bench = benchFromCar(cars{1, 2}); end
rows = {};
for d = 1:nD
    for k = 1:numel(E)
        c = cars{d, 2}; c.tires = E(k).tp;
        a = runAllEvents(c, bench);
        V = a.ggv.V; sel = V >= 10 & V <= 20;
        bal = mean(a.ggv.balance_indicator(sel), 'omitnan');
        rows(end+1, :) = {cars{d, 1}, E(k).name, E(k).kind, a.total.sum, a.summary.accel_s, a.summary.skidpad_s, ... %#ok<AGROW>
            a.summary.autocross_s, a.summary.endurance_lap_s, bal};
    end
end
T = cell2table(rows, 'VariableNames', {'design', 'scenario', 'kind', 'points', 'accel_s', 'skidpad_s', 'autocross_s', 'endurance_lap_s', 'balance'});
R.table = T; R.bench = bench; R.ensemble = E;
sm = cell(nD, 7);
P = zeros(numel(E), nD);
for d = 1:nD, P(:, d) = T.points(strcmp(T.design, cars{d, 1})); end
best = max(P, [], 2);
for d = 1:nD
    p = P(:, d); [w, iw] = min(p);
    sm(d, :) = {cars{d, 1}, p(1), mean(p), std(p), w, E(iw).name, mean(best - p)};
end
R.summary = cell2table(sm, 'VariableNames', {'design', 'nominal', 'mean', 'sd', 'worst', 'worstScenario', 'meanRegret'});
R.winRate = mean(P == best, 1);
R.winRateNames = cars(:, 1)';
% tornado for the first design (one-at-a-time swings)
oat = find(strcmp({E.kind}, 'oat'));
fac = unique(regexprep({E(oat).name}, '-(lo|hi)$', ''), 'stable');
tor = zeros(numel(fac), 3);
for i = 1:numel(fac)
    lo = P(strcmp({E.name}, [fac{i} '-lo']), 1) - P(1, 1);
    hi = P(strcmp({E.name}, [fac{i} '-hi']), 1) - P(1, 1);
    tor(i, :) = [lo, hi, max(abs([lo hi]))];
end
[~, o] = sort(tor(:, 3), 'descend');
R.tornado = table(fac(o)', tor(o, 1), tor(o, 2), 'VariableNames', {'factor', 'dPoints_lo', 'dPoints_hi'});
end
