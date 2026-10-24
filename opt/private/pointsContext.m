function ctx = pointsContext(car, opts)
%POINTSCONTEXT Build the ROBUST points objective's context once (24 Oct
% 2026, whole-car optimizer): the scoring benchmark and - when opts.robust.n
% > 0 - the rule-course ensembles (track/trackEnsemble.m) for Autocross and
% Endurance, with a benchmark Tmin for each ensemble derived from the
% STARTING car. robustPoints(car, ctx) then scores any car against it.
%
%   ctx = pointsContext(car, opts)
%     opts.bench      bench.<event>.Tmin (default benchFromCar(car): a rival
%                     3 % quicker than the starting car)
%     opts.robust     struct: .n courses per event (default 6; 0 = the
%                     suite's fixed example layouts, no ensemble), .seed
%                     (default 1000), .events ({'autocross', 'endurance'})
%     opts.tracks     reuse an ensemble: struct with .autocross / .endurance
%                     cells (trackEnsemble output) or .tracks structs (the
%                     monteCarloTracks form) - the same mechanism
%                     optimizeSetup / optimizeDriveline take
%     opts.progress   @(frac, msg)
%   ctx.bench, ctx.tracks ([] or struct of course cells), ctx.TminEns
%   (per ensemble event: the benchmark mean lap time), ctx.base (the
%   starting car's runAllEvents output), ctx.points0 (its robust points)
%
% WHY A MEAN OVER COURSES: the Autocross / Endurance layouts are not
% published, only their features (D.11.1.1 / D.12.2.2). A design tuned to
% the one example layout can be a design tuned to that layout's quirks; the
% mean over n rule-compliant courses rewards what pays everywhere (theory
% guide section 12, monteCarloTracks.m).
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
rob = getfield_or(opts, 'robust', struct());
if ~isstruct(rob), rob = struct('n', rob); end
n = getfield_or(rob, 'n', 6);
seed = getfield_or(rob, 'seed', 1000);
evs = getfield_or(rob, 'events', {'autocross', 'endurance'});
car = carRederiveTotals(car); car.model = 'qss';
car = carDerive(car, 'standard');
bench = getfield_or(opts, 'bench', []);
if isempty(bench) || ~isstruct(bench) || isempty(fieldnames(bench)), bench = benchFromCar(car); end
ctx = struct('bench', bench, 'n', n, 'tracks', [], 'TminEns', struct(), 'events', {evs});
prog(0.0, 'Objective: baseline events');
ctx.base = runAllEvents(car, bench);
veh = ctx.base.veh; ggv = ctx.base.ggv;
% reuse a given ensemble (cells, or the monteCarloTracks .tracks form)
given = getfield_or(opts, 'tracks', []);
trs = struct();
if isstruct(given)
    for e = 1:numel(evs)
        ev = evs{e};
        if isfield(given, ev) && ~isempty(given.(ev))
            if iscell(given.(ev)), trs.(ev) = given.(ev);
            elseif isstruct(given.(ev)) && isfield(given.(ev), 'tracks'), trs.(ev) = given.(ev).tracks; end
        end
    end
end
if n > 0
    for e = 1:numel(evs)
        ev = evs{e};
        if ~isfield(trs, ev)
            prog(0.2 + 0.3 * (e - 1) / numel(evs), sprintf('Objective: %d rule %s courses', n, ev));
            trs.(ev) = trackEnsemble(ev, n, car, struct('seed', seed, 'veh', veh, 'ggv', ggv, 'V_grid', car.sim.V_grid_mps));
        end
    end
end
if ~isempty(fieldnames(trs))
    ctx.tracks = trs;
    % the benchmark on the ensemble: the starting car's mean lap time scaled
    % by the same margin the fixed-track benchmark carries (bench Tmin /
    % starting car's time) - so "3 % quicker than the starting car" means the
    % same thing on the courses it may meet
    fn = fieldnames(trs);
    for e = 1:numel(fn)
        ev = fn{e}; tt = zeros(1, numel(trs.(ev)));
        for k = 1:numel(tt), rr = lap_sim(trs.(ev){k}, veh, ggv, 1); tt(k) = rr.lap_time; end
        switch ev
            case 'autocross', ratio = bench.autocross.Tmin / ctx.base.autocross.res.lap_time;
            case 'endurance', ratio = bench.endurance.Tmin / ctx.base.endurance.total_time_s;
            otherwise, ratio = 0.97;
        end
        if ~isfinite(ratio) || ratio <= 0, ratio = 0.97; end
        ctx.TminEns.(ev) = mean(tt) * ratio;
        ctx.baseEns.(ev) = tt;
    end
end
prog(0.6, 'Objective: baseline robust points');
[ctx.points0, ctx.info0] = robustPoints(car, ctx);
prog(1, sprintf('Objective ready: %.1f points (%s)', ctx.points0, ternary(isempty(ctx.tracks), 'fixed layouts', sprintf('%d courses per event', n))));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
