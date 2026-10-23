function mc = monteCarloTracks(car, opts)
%MONTECARLOTRACKS How a car - and a design change - performs across the
% courses it may meet, not just the one example layout (16 Oct 2026). The
% Autocross and Endurance layouts are not published; the rules give the
% features and their bands (D.11.1.1, D.12.2.2) and the average speed the
% designers aim at. So: draw n rule-compliant courses per event
% (track/trackEnsemble.m, calibrated to the car), run every car on every
% course, and report the distribution - lap times, where the time goes by
% feature type, and for each compared car the per-course time delta and
% the points it is worth under D.11.4 / D.12.13 with the best car on that
% course setting Tmin. A change that wins on 20 of 20 courses is a design
% decision; one that wins on 11 of 20 is a track-dependent setup call.
%
%   mc = monteCarloTracks(car)
%   mc = monteCarloTracks(car, opts)
%     opts.n          courses per event (default 12)
%     opts.events     {'Autocross', 'Endurance'} (default both)
%     opts.compare    struct array of alternatives: .name, .car (each a car
%                     struct) - e.g. the optimizer's answer vs the baseline,
%                     or carOut of two setups
%     opts.seed       ensemble base seed (default 1000)
%     opts.tracks     reuse: struct with .autocross / .endurance, each either
%                     a cell of courses (trackEnsemble's first output, what
%                     the optimizers take) or a struct .tracks / .summary
%     opts.V_grid     GGV grid (default 0:1:45)
%     opts.progress   @(frac, msg)
%   mc.tracks.(event)      the ensembles (cell) and .summary tables
%   mc.cars                names ({'baseline', compare.name ...})
%   mc.(event).time_s      nCars x n lap / run times
%   mc.(event).avgSpeed_kmh, .points (nCars x n, rule formula, best car = Tmin)
%   mc.(event).delta_s     (nCars-1) x n time vs the baseline (negative = faster)
%   mc.(event).featureTime nCars x nTypes: mean share of the time by feature type
%   mc.(event).featureTypes
%   mc.summary             table: car x event mean / std / min / max time,
%                          mean points, wins (courses on which it is fastest)
%   mc.report              plain-language lines
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
n = getfield_or(opts, 'n', 12);
events = getfield_or(opts, 'events', {'Autocross', 'Endurance'});
cmp = getfield_or(opts, 'compare', struct('name', {}, 'car', {}));
cars = [{car}, {cmp.car}]; names = [{'baseline'}, {cmp.name}];
nC = numel(cars);
V_grid = getfield_or(opts, 'V_grid', 0:1:45);
t0 = tic;
% vehicles
veh = cell(1, nC); ggv = cell(1, nC);
for c = 1:nC
    cc = carDerive(cars{c}); veh{c} = build_vehicle(cc); ggv{c} = build_ggv(veh{c}, V_grid);
end
mc = struct('cars', {names}, 'events', {events}, 'n', n);
ens = getfield_or(opts, 'tracks', struct());
rows = cell(0, 9);
types = {'straight', 'turn', 'decreasing', 'hairpin', 'slalom', 'chicane'};
for e = 1:numel(events)
    ev = lower(events{e});
    if ~isfield(ens, ev) || isempty(ens.(ev))
        ens.(ev) = struct();
        [ens.(ev).tracks, ens.(ev).summary] = trackEnsemble(ev, n, car, struct('seed', getfield_or(opts, 'seed', 1000), 'veh', veh{1}, 'ggv', ggv{1}, 'V_grid', V_grid, ...
            'progress', @(f, m) prog((e - 1 + 0.3 * f) / numel(events), m)));
    elseif iscell(ens.(ev))
        ens.(ev) = struct('tracks', {ens.(ev)}, 'summary', ensembleSummary(ens.(ev)));   % a plain cell of courses (as the optimizers take)
    end
    trs = ens.(ev).tracks; nT = numel(trs);
    time = nan(nC, nT); avg = nan(nC, nT); ft = zeros(nC, numel(types)); top = nan(nC, nT);
    for c = 1:nC
        for k = 1:nT
            prog((e - 1 + 0.3 + 0.7 * ((c - 1) * nT + k) / (nC * nT)) / numel(events), sprintf('%s: %s on course %d of %d', events{e}, names{c}, k, nT));
            tr = trs{k};
            res = lap_sim(tr, veh{c}, ggv{c}, 1);
            time(c, k) = res.lap_time; top(c, k) = 3.6 * res.top_speed;
            Lt = tr.length - getfield_or(tr, 'timing_start_s', 0);
            avg(c, k) = 3.6 * Lt / res.lap_time;
            ft(c, :) = ft(c, :) + featureShare(tr, res, types);
        end
    end
    ft = ft / nT;
    % points: the best car on each course sets Tmin (D.11.4.1 / D.12.13.1)
    pts = nan(nC, nT);
    for k = 1:nT
        Tmin = min(time(:, k));
        for c = 1:nC
            if strcmp(ev, 'autocross'), pts(c, k) = time_score_linear(time(c, k), Tmin, 1.45 * Tmin, 118.5, 6.5);
            else, pts(c, k) = time_score_linear(time(c, k), Tmin, 1.45 * Tmin, 250, 25) + 25; end   % laps score assumed full
        end
    end
    E = struct('time_s', time, 'avgSpeed_kmh', avg, 'topSpeed_kmh', top, 'points', pts, 'delta_s', time(2:end, :) - time(1, :), ...
        'featureTime', ft, 'featureTypes', {types}, 'wins', zeros(1, nC));
    [~, best] = min(time, [], 1); for c = 1:nC, E.wins(c) = nnz(best == c); end
    mc.(ev) = E;
    for c = 1:nC
        rows(end+1, :) = {names{c}, events{e}, mean(time(c, :)), std(time(c, :)), min(time(c, :)), max(time(c, :)), mean(pts(c, :)), E.wins(c), nT}; %#ok<AGROW>
    end
end
mc.tracks = ens;
mc.summary = cell2table(rows, 'VariableNames', {'car', 'event', 'meanTime_s', 'stdTime_s', 'minTime_s', 'maxTime_s', 'meanPoints', 'wins', 'courses'});
mc.time_s = toc(t0);
% report
mc.report = {};
for e = 1:numel(events)
    ev = lower(events{e}); E = mc.(ev); S = ens.(ev).summary;
    mc.report{end+1} = sprintf('%s: %d rule courses, %.0f-%.0f m, this car %.1f-%.1f km/h average (rule %s); time %.2f +- %.2f s (%.2f .. %.2f); the time goes %s.', ...
        events{e}, numel(ens.(ev).tracks), min(S.length_m), max(S.length_m), min(E.avgSpeed_kmh(1, :)), max(E.avgSpeed_kmh(1, :)), ternary(strcmp(ev, 'autocross'), '40-48', '48-57'), ...
        mean(E.time_s(1, :)), std(E.time_s(1, :)), min(E.time_s(1, :)), max(E.time_s(1, :)), shareText(E.featureTime(1, :), types));
    for c = 2:nC
        d = E.delta_s(c - 1, :); dp = E.points(c, :) - E.points(1, :);
        mc.report{end+1} = sprintf('  %s vs baseline on %s: %+.3f s mean (%+.3f .. %+.3f), faster on %d of %d courses, %+.1f points mean (%+.1f .. %+.1f).', ...
            names{c}, events{e}, mean(d), min(d), max(d), nnz(d < 0), numel(d), mean(dp), min(dp), max(dp));
    end
end
end

function S = ensembleSummary(trs)
rows = cell(numel(trs), 6);
for k = 1:numel(trs)
    t = trs{k}; nH = 0; nS = 0;
    if isfield(t, 'features'), nH = nnz(strcmp(t.features.type, 'hairpin')); nS = nnz(strcmp(t.features.type, 'slalom')); end
    rows(k, :) = {getfield_or(getfield_or(t, 'gen', struct()), 'seedUsed', NaN), t.length, getfield_or(t, 'avgSpeed_kmh', NaN), nH, nS, getfield_or(getfield_or(t, 'rules', struct()), 'allPass', true)};
end
S = cell2table(rows, 'VariableNames', {'seed', 'length_m', 'avgSpeed_kmh', 'nHairpins', 'nSlaloms', 'rulesPass'});
end

function sh = featureShare(tr, res, types)
% share of the TIMED lap time spent in each feature type: the features tile
% the course from the timing line on, so the staging run-up of an open
% course (before track.timing_start_s, D.11.2.3) is left out of the total
sh = zeros(1, numel(types));
if ~isfield(tr, 'features'), return, end
F = tr.features; dt = res.dt(:); s = tr.s(:);
timed = s >= getfield_or(tr, 'timing_start_s', 0);
for k = 1:height(F)
    if strcmp(F.type{k}, 'course'), continue, end
    i = find(strcmp(types, F.type{k}), 1); if isempty(i), continue, end
    sh(i) = sh(i) + sum(dt(timed & s >= F.s0(k) & s < F.s1(k)));
end
sh = sh / max(sum(dt(timed)), eps);
end

function s = shareText(sh, types)
[v, o] = sort(sh, 'descend');
parts = arrayfun(@(i) sprintf('%.0f %% %s', 100 * v(i), plural(types{o(i)})), find(v > 0.02), 'UniformOutput', false);
s = strjoin(parts, ', ');
end

function p = plural(t)
switch t
    case 'straight', p = 'on straights'; case 'turn', p = 'in constant turns'; case 'decreasing', p = 'in decreasing-radius turns';
    case 'hairpin', p = 'in hairpins'; case 'slalom', p = 'in slaloms'; case 'chicane', p = 'in chicanes'; otherwise, p = t;
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
