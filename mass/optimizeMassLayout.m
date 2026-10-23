function [carOut, R] = optimizeMassLayout(car, opts)
%OPTIMIZEMASSLAYOUT Place the car's components for lap time (24 Oct 2026):
% component MASSES are inputs (vendor / CAD, e.g. the CBR600RR, the Ohlins
% TTX25s), POSITIONS are the design variables, boxed by mass/layoutEnvelope.m.
%
%   [carOut, R] = optimizeMassLayout(car)
%   [carOut, R] = optimizeMassLayout(car, opts)
%     opts.fixed      cellstr of component names to hold where they are
%                     (default: the two wings - their place is set by aero)
%     opts.wIzz       points per kg m^2 of yaw inertia (default 0.15: the QSS
%                     lap sim cannot see Izz; this prices it from the transient
%                     slalom - lower Izz = quicker direction change)
%     opts.map        a precomputed points map (R.map of an earlier run) to
%                     skip the sweep
%     opts.bench      scoring benchmark (default benchFromCar(car))
%     opts.frontFrac / opts.cgH   sweep grids (default 0.40:0.02:0.54, 0.22:0.02:0.32)
%
% METHOD. The QSS lap sim sees the mass only through (m, frontFraction,
% cgHeight), so (1) the points are swept once on that 2-D grid (~35 lap-sim
% runs, cached in R.map) and (2) the layout problem becomes fast algebra:
% maximise interp2(points)(frontFraction(x), cgHeight(z)) - wIzz * Izz(x, y, z)
% over the component positions, by patternsearch from the current layout.
% Teaching note: this is the "inverse design" pattern of the suite - the
% expensive physics is evaluated on the quantities that matter, the design
% variables are mapped onto them analytically (massProperties.m).
if nargin < 2 || isempty(opts), opts = struct(); end
if ~car.mass.useComponents, error('optimizeMassLayout:scalars', 'car.mass.useComponents is false - the layout is only meaningful with the component table live.'); end
fixedNames = getfield_or(opts, 'fixed', {'Front wing', 'Rear wing'});   % wing positions are an AERO decision (designAero), not a mass one
wIzz = getfield_or(opts, 'wIzz', 0.15);
bench = getfield_or(opts, 'bench', []);
if isempty(bench), bench = benchFromCar(car); end
% --- 1. the points map over (frontFraction, cgHeight) ------------------------
map = getfield_or(opts, 'map', []);
if isempty(map)
    ff = getfield_or(opts, 'frontFrac', 0.40:0.02:0.54); hh = getfield_or(opts, 'cgH', 0.22:0.02:0.32);
    P = nan(numel(hh), numel(ff));
    for i = 1:numel(hh)
        for j = 1:numel(ff)
            c = car; c.mass.useComponents = false; c.mass.frontFraction = ff(j); c.mass.cgHeight_m = hh(i);
            a = runAllEvents(c, bench); P(i, j) = a.total.sum;
        end
    end
    map = struct('frontFrac', ff, 'cgH', hh, 'points', P);
end
pts = @(f, h) interp2(map.frontFrac, map.cgH, map.points, min(max(f, map.frontFrac(1)), map.frontFrac(end)), min(max(h, map.cgH(1)), map.cgH(end)), 'linear');
% --- 2. the design variables: x, y, z of every boxed, non-fixed component ----
C = car.mass.components; L = layoutEnvelope(car);
vars = struct('row', {}, 'coord', {}, 'lo', {}, 'hi', {});
for k = 1:numel(L)
    r = find(strncmpi({C.name}, L(k).name, numel(L(k).name)), 1);
    if isempty(r) || any(strncmpi(fixedNames, L(k).name, numel(L(k).name))), continue; end
    for cc = {'x', 'y', 'z'}
        b = L(k).(cc{1});
        if numel(b) == 2 && b(2) < b(1), warning('optimizeMassLayout:box', 'Inverted %s box for "%s" (%g > %g) - component held.', cc{1}, L(k).name, b(1), b(2)); end
        if numel(b) == 2 && b(2) > b(1), vars(end+1) = struct('row', r, 'coord', cc{1}, 'lo', b(1), 'hi', b(2)); end %#ok<AGROW>
    end
end
x0 = arrayfun(@(v) min(max(C(v.row).([v.coord '_mm']), v.lo), v.hi), vars);
lb = [vars.lo]; ub = [vars.hi];
    function c = apply(c, x)
        for q = 1:numel(vars), c.mass.components(vars(q).row).([vars(q).coord '_mm']) = x(q); end
    end
    function J = cost(x)
        c = apply(car, x); Pm = massProperties(c);
        J = -pts(Pm.frontFraction, Pm.cgHeight_m) + wIzz * Pm.Izz_kgm2;
    end
J0 = cost(x0);
% search on NORMALISED variables (0..1 of each box) so a 1 mm wing move and a
% 1 mm engine move are the same mesh step; the cost is microseconds, so the
% budget is generous
n = @(x) (x - lb) ./ (ub - lb); d = @(u) lb + u .* (ub - lb);
po = optimoptions('patternsearch', 'Display', 'off', 'MaxFunctionEvaluations', 40000, 'MaxIterations', 2000, ...
    'InitialMeshSize', 0.25, 'MeshTolerance', 1e-4, 'UseCompletePoll', true, 'Cache', 'on');
[u, J] = patternsearch(@(u) cost(d(u)), n(x0), [], [], [], [], zeros(size(x0)), ones(size(x0)), [], po);
x = d(u);
carOut = apply(car, x); carOut.mass = rmfield(carOut.mass, 'fromComponents'); carOut = carRederiveTotals(carOut);
P0 = massProperties(car); P1 = massProperties(carOut);
R.map = map; R.vars = vars; R.x0 = x0; R.x = x; R.J0 = J0; R.J = J; R.before = P0; R.after = P1; R.bench = bench;
R.points0 = pts(P0.frontFraction, P0.cgHeight_m); R.points = pts(P1.frontFraction, P1.cgHeight_m);
moved = {};
for q = 1:numel(vars)
    if abs(x(q) - x0(q)) > 1
        moved(end+1, :) = {C(vars(q).row).name, vars(q).coord, x0(q), x(q)}; %#ok<AGROW>
    end
end
R.moves = cell2table(moved, 'VariableNames', {'component', 'coord', 'from_mm', 'to_mm'});
R.lines = {
    sprintf('Front fraction %.3f -> %.3f, CG height %.0f -> %.0f mm, Izz %.1f -> %.1f kg m^2', P0.frontFraction, P1.frontFraction, 1000 * P0.cgHeight_m, 1000 * P1.cgHeight_m, P0.Izz_kgm2, P1.Izz_kgm2)
    sprintf('Points (map, relative) %.1f -> %.1f; objective %.2f -> %.2f', R.points0, R.points, J0, J)
    sprintf('%d position variables over %d components; %d moved', numel(vars), numel(unique([vars.row])), size(moved, 1))};
end
