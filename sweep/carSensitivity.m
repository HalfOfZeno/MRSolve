function [results, tBase, base] = carSensitivity(car, vars, eventName, opts)
%CARSENSITIVITY One-factor-at-a-time sensitivity of an event time to any car
% parameter (dotted path into the car struct) - hardpoints, setup, mass,
% tyres, aero, powertrain all go through the same door, because the whole
% pipeline (kinematics -> derived vehicle state -> GGV -> lap) re-runs from
% the car struct, with the kinematics cached whenever they are unaffected.
%
%   [results, tBase] = carSensitivity(car, vars, 'Autocross')
%   vars : struct array with .path (e.g. 'setup.springRateFront_Npmm'),
%          .label, and .deltaFrac (+-fraction) or .deltaAbs (+-absolute);
%          or a cellstr/string array of registry paths (carRegistry.m gives
%          bounds; +-10 % of the value is used, clipped to the bounds)
%   opts : .track (custom track), .progress(frac, msg), .V_grid, .n_loops
%
%   results(k): name, path, valueLow/valueHigh, tLow/tHigh, dt_low/dt_high,
%               impact = max(|dt|), sorted by impact (descending) - the same
%               shape sweep/plot_tornado.m and viz/app/vizTornado.m read.
if nargin < 4 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
if ~isstruct(vars)
    paths = string(vars); R = carRegistry(); vs = struct('path', {}, 'label', {}, 'deltaFrac', {});
    for k = 1:numel(paths)
        i = find(R.path == paths(k), 1);
        if isempty(i), lab = paths(k); else, lab = R.label(i); end
        vs(end+1) = struct('path', char(paths(k)), 'label', char(lab), 'deltaFrac', 0.10); %#ok<AGROW>
    end
    vars = vs;
end
eo = struct('progress', @(f, m) []);
for f = {'track', 'V_grid', 'n_loops', 'mesh_m'}
    if isfield(opts, f{1}), eo.(f{1}) = opts.(f{1}); end
end
prog(0, 'Baseline');
base = runEvent(car, eventName, eo);
tBase = base.res.lap_time;
n = numel(vars);
results = struct('name', {}, 'path', {}, 'valueBase', {}, 'valueLow', {}, 'valueHigh', {}, ...
    'tLow', {}, 'tHigh', {}, 'dt_low', {}, 'dt_high', {}, 'impact', {});
for k = 1:n
    v = vars(k);
    x0 = getNested(car, v.path);
    if isfield(v, 'deltaAbs') && ~isempty(v.deltaAbs)
        xl = x0 - v.deltaAbs; xh = x0 + v.deltaAbs;
    else
        d = getfield_or(v, 'deltaFrac', 0.10);
        if x0 == 0, xl = -0.05; xh = 0.05; else, xl = x0 * (1 - d); xh = x0 * (1 + d); end
    end
    prog((k - 0.5) / n, sprintf('%s low', v.label));
    tl = runEvent(carRederiveTotals(setNested(car, v.path, xl)), eventName, eo).res.lap_time;
    prog(k / n, sprintf('%s high', v.label));
    th = runEvent(carRederiveTotals(setNested(car, v.path, xh)), eventName, eo).res.lap_time;
    results(end+1) = struct('name', v.label, 'path', v.path, 'valueBase', x0, 'valueLow', xl, 'valueHigh', xh, ...
        'tLow', tl, 'tHigh', th, 'dt_low', tl - tBase, 'dt_high', th - tBase, 'impact', max(abs([tl th] - tBase))); %#ok<AGROW>
end
[~, order] = sort([results.impact], 'descend');
results = results(order);
prog(1, 'Done');
end
