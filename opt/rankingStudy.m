function ranking = rankingStudy(car, opts)
%RANKINGSTUDY Rank the vehicle quantities that suspension geometry controls
% by the dynamic-event points they are worth on THIS car, with the suite's
% own lap simulation (QSS: build_ggv + lap_sim on the rule skidpad and the
% illustrative autocross / endurance tracks, scored with scoring/points_*
% against a winner 5 % faster than the baseline). The port of the rebuilt
% FSAE_Suspension_Sim's runRanking.m (29 Sep 2026) onto the SimSuite.
%
%   ranking = rankingStudy(car)
%   ranking = rankingStudy(car, opts)
%     opts.quick      true: 5-point sweeps, one descent pass, coarse speed
%                     grid, no LLTD re-tune (a few minutes; for tests and a
%                     first look)        default false (~30-60 min: run it
%                     with tests/runInBackground.m)
%     opts.V_grid     GGV speed grid (default car.sim.V_grid_mps)
%     opts.nSweep     sweep points per quantity (default 9)
%     opts.passes     coordinate-descent passes (default 2)
%     opts.retuneLLTD re-optimise LLTD at every sweep point (default true)
%     opts.outFile    where to save ('' = no file; default
%                     reports/ranking/ranking.mat, read by rankedTargets)
%     opts.progress   @(fraction, message)
%
% Method: the vehicle's roll-stiffness split (LLTD), roll gradient, roll
% camber coefficients and roll-centre heights are overridden as SCALARS
% (which switches the kinematic roll curves off, as build_vehicle does for
% a hand override), (1) coordinate descent takes every quantity to its
% points-optimal value, (2) each quantity is swept across its realistic
% FSAE range from that optimum. The front/rear split is set by springs and
% bars after the geometry is fixed, so every other sweep re-optimises LLTD
% at each point: the points that remain at stake are what the geometry
% itself is worth (PointsAtStake); PointsAtStakeFixedLLTD is the naive
% number. Static camber is held (the lap sim has no longitudinal or tyre
% temperature cost for camber, so optimising it only runs it to an edge).
% Acceleration is unaffected by these quantities and is not run.
%
% ranking: table sorted by PointsAtStake with Quantity, LTSField, Optimum,
% PointsAtStake, Skidpad, Autocross, Endurance (per-event share),
% PointsAtStakeFixedLLTD, Sweep (table Value / BestLLTD / Points /
% PointsFixedLLTD per quantity). viz/vizRanking.m draws it.
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2 || isempty(opts), opts = struct(); end
quick = getfield_or(opts, 'quick', false);
nSweep = getfield_or(opts, 'nSweep', ternary(quick, 5, 9));
passes = getfield_or(opts, 'passes', ternary(quick, 1, 2));
retune = getfield_or(opts, 'retuneLLTD', ~quick);
Vgrid = getfield_or(opts, 'V_grid', ternary(quick, 0:1:45, car.sim.V_grid_mps));
outFile = getfield_or(opts, 'outFile', fullfile(suiteRoot(), 'reports', 'ranking', 'ranking.mat'));
prog = getfield_or(opts, 'progress', @(f, m) []);
t0 = tic;

car = carDerive(car);
veh0 = build_vehicle(car);
veh0.kin.useRollCurves = false;                     % the scalar roll model: the quantities below are then the inputs
tracks = tracks_fsae(car.sim.mesh_m, veh0);
ctx.events = {tracks.skidpad, tracks.autocross_example, tracks.endurance_example};
ctx.nLapsEnd = endurance_laps_for_distance(tracks.endurance_example.length, tracks.endurance_target_total_m);
ctx.nLoops = car.sim.n_loops; ctx.Vgrid = Vgrid;
points = @(v) eventPoints(v, ctx);
ws = warning('off', 'all');
cleanup = onCleanup(@() warning(ws));
% the winner is 5 % faster than this car as it stands
[~, tBase] = eventPoints(veh0, setfield(ctx, 'tMin', [1 1 1])); %#ok<SFLD>
ctx.tMin = tBase / 1.05;
points = @(v) eventPoints(v, ctx);
veh = veh0;

P = {'Roll-stiffness split, LLTD front',   'LLTD_front',                 [0.40 0.65]
     'Roll gradient (deg/g)',              'roll_gradient_deg_per_g',    [0.6 1.6]
     'Roll camber coefficient, front',     'roll_camber_coeff_front',    [0.3 0.9]
     'Roll camber coefficient, rear',      'roll_camber_coeff_rear',     [0.3 0.9]
     'Roll centre height, front (m)',      'roll_center_height_front_m', [0.000 0.075]
     'Roll centre height, rear (m)',       'roll_center_height_rear_m',  [0.010 0.100]};
n = size(P, 1);
nDescent = ternary(quick, 5, 7);
total = passes * n * nDescent + n * nSweep * (1 + 8 * retune);
done = 0;
for pass = 1:passes
    for i = 1:n
        vals = linspace(P{i,3}(1), P{i,3}(2), nDescent);
        pts = zeros(size(vals));
        for k = 1:numel(vals)
            pts(k) = sum(points(setfield(veh, P{i,2}, vals(k)))); %#ok<SFLD>
            done = done + 1; prog(0.9 * done / total, sprintf('Descent pass %d: %s', pass, P{i,1}));
        end
        [~, k] = max(pts);
        veh.(P{i,2}) = vals(k);
    end
end
[optimum, atStake, atStakeFixedLLTD] = deal(zeros(n, 1));
perEvent = zeros(n, 3);
sweep = cell(n, 1);
for i = 1:n
    vals = linspace(P{i,3}(1), P{i,3}(2), nSweep).';
    [fixed, tuned] = deal(zeros(nSweep, 3));
    lltd = vals;
    for k = 1:nSweep
        v = setfield(veh, P{i,2}, vals(k)); %#ok<SFLD>
        fixed(k,:) = points(v);
        tuned(k,:) = fixed(k,:);
        if i > 1
            lltd(k) = veh.LLTD_front;
            if retune
                lltd(k) = bestLLTD(v, points);
                tuned(k,:) = points(setfield(v, 'LLTD_front', lltd(k))); %#ok<SFLD>
            end
        end
        done = done + 1 + 8 * retune; prog(0.9 * min(done / total, 1), sprintf('Sweep: %s (%d/%d)', P{i,1}, k, nSweep));
    end
    [~, kBest] = max(sum(tuned, 2));
    [~, kWorst] = min(sum(tuned, 2));
    optimum(i) = vals(kBest);
    atStake(i) = sum(tuned(kBest,:)) - sum(tuned(kWorst,:));
    perEvent(i,:) = tuned(kBest,:) - tuned(kWorst,:);
    atStakeFixedLLTD(i) = max(sum(fixed, 2)) - min(sum(fixed, 2));
    sweep{i} = table(vals, lltd, sum(tuned, 2), sum(fixed, 2), tuned, ...
        'VariableNames', {'Value', 'BestLLTD', 'Points', 'PointsFixedLLTD', 'PointsPerEvent'});
    fprintf('%-34s optimum %8.4f   %6.2f points at stake (%.2f with LLTD fixed)\n', P{i,1}, optimum(i), atStake(i), atStakeFixedLLTD(i));
end
ranking = table(P(:,1), P(:,2), optimum, atStake, perEvent(:,1), perEvent(:,2), perEvent(:,3), atStakeFixedLLTD, sweep, ...
    'VariableNames', {'Quantity', 'LTSField', 'Optimum', 'PointsAtStake', 'Skidpad', 'Autocross', 'Endurance', 'PointsAtStakeFixedLLTD', 'Sweep'});
ranking = sortrows(ranking, 'PointsAtStake', 'descend');
ranking.Properties.UserData = struct('car', car.meta, 'baselineTimes_s', tBase, 'tMin_s', ctx.tMin, ...
    'quick', quick, 'nSweep', nSweep, 'passes', passes, 'retuneLLTD', retune, 'date', datestr(now, 'yyyy-mm-dd HH:MM'), 'time_s', toc(t0)); %#ok<TNOW1,DATST>
if ~isempty(outFile)
    if ~isfolder(fileparts(outFile)), mkdir(fileparts(outFile)); end
    save(outFile, 'ranking');
    fprintf('Ranking saved to %s (%.0f s)\n', outFile, toc(t0));
end
prog(1, 'Done');
disp(ranking(:, 1:8));
end

function [pts, t] = eventPoints(veh, ctx)
% skidpad, autocross and endurance TIME points (D.10.4, D.11.4, D.12.13)
ggv = build_ggv(veh, ctx.Vgrid);
t = zeros(1, 3);
for k = 1:3
    res = lap_sim(ctx.events{k}, veh, ggv, ctx.nLoops);
    t(k) = res.lap_time;
end
t(3) = t(3) * ctx.nLapsEnd;                               % endurance is scored on the TOTAL time
sk = points_skidpad(struct('lap_time', t(1)), struct('Tmin', ctx.tMin(1)));
ax = points_autocross(struct('lap_time', t(2)), struct('Tmin', ctx.tMin(2)));
en = points_endurance(struct('lap_time', t(3) / ctx.nLapsEnd), ctx.nLapsEnd, ctx.nLapsEnd, struct('Tmin', ctx.tMin(3)));
pts = [sk.Score, ax.Score, en.TimeScore];
end

function lltd = bestLLTD(veh, points)
% points-optimal elastic front roll-stiffness share
lltd = fminbnd(@(x) -sum(points(setfield(veh, 'LLTD_front', x))), 0.35, 0.75, optimset('TolX', 0.005)); %#ok<SFLD>
end

function r = suiteRoot()
r = fileparts(fileparts(mfilename('fullpath')));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
