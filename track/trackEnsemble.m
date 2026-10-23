function [tracks, summary] = trackEnsemble(event, n, car, opts)
%TRACKENSEMBLE n random rule-compliant courses for one event, calibrated
% to the car (16 Oct 2026): the sample of Autocross / Endurance layouts a
% team may meet, each built by track/generateRuleTrack.m from the
% D.11.1.1 / D.12.2.2 features and tuned so that THIS car's average speed
% sits in the rule's band (40-48 / 48-57 km/h) - the band the course
% designers aim at for a typical car.
%
%   [tracks, summary] = trackEnsemble('autocross', 12, car)
%   [tracks, summary] = trackEnsemble('endurance', 8, car, opts)
%     opts.seed     base seed (default 1000; course k uses seed + k)
%     opts.veh/.ggv reuse; opts.ds_mesh; opts.calibrate (default true)
%     opts.progress @(frac, msg)
%   tracks   1 x n cell of track structs (with .features, .rules,
%            .avgSpeed_kmh, .topSpeed_kmh, .lapTime_s, .gen.severity)
%   summary  table: seed, length_m, avgSpeed_kmh, topSpeed_kmh, lapTime_s,
%            severity, nHairpins, nSlaloms, nTurns, straight_m, rulesPass
if nargin < 4 || isempty(opts), opts = struct(); end
event = validatestring(event, {'autocross', 'endurance'});
prog = getfield_or(opts, 'progress', @(f, m) []);
seed0 = getfield_or(opts, 'seed', 1000);
car = carDerive(car);
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, getfield_or(opts, 'V_grid', 0:1:45)); end
go = struct('veh', veh, 'ggv', ggv, 'calibrate', getfield_or(opts, 'calibrate', true), 'ds_mesh', getfield_or(opts, 'ds_mesh', 1.0));
tracks = cell(1, n); rows = cell(n, 11);
for k = 1:n
    prog((k - 1) / n, sprintf('%s course %d of %d', event, k, n));
    go.seed = seed0 + k;
    t = generateRuleTrack(event, go);
    tracks{k} = t;
    T = t.features;
    rows(k, :) = {t.gen.seedUsed, t.length, t.avgSpeed_kmh, t.topSpeed_kmh, t.lapTime_s, t.gen.severity, ...
        nnz(strcmp(T.type, 'hairpin')), nnz(strcmp(T.type, 'slalom')), nnz(strcmp(T.type, 'turn')) + nnz(strcmp(T.type, 'decreasing')) / 2, ...
        sum(T.value(strcmp(T.type, 'straight'))), t.rules.allPass};
end
summary = cell2table(rows, 'VariableNames', {'seed', 'length_m', 'avgSpeed_kmh', 'topSpeed_kmh', 'lapTime_s', 'severity', 'nHairpins', 'nSlaloms', 'nTurns', 'straight_m', 'rulesPass'});
prog(1, sprintf('%d %s courses: %.0f-%.0f m, %.0f-%.0f km/h', n, event, min(summary.length_m), max(summary.length_m), min(summary.avgSpeed_kmh), max(summary.avgSpeed_kmh)));
end
