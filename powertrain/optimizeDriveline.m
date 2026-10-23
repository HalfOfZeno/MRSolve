function [carOut, result] = optimizeDriveline(car, opts)
%OPTIMIZEDRIVELINE The chain final drive as sprocket teeth, optimized on
% the dynamic events (14 Oct 2026). Two passes: (1) the final-drive ratio
% as a continuous variable over its registry range on the points-weighted
% event times, (2) the integer sprocket pairs whose ratio lies within
% +-8 % of that optimum, each with a feasible chain (even link count; the
% exact centre distance it gives, powertrain/driveline/chainDrive.m), re-run
% and the best taken. Writes dl.final_drive, frontSprocketTeeth,
% rearSprocketTeeth, chainLinks and chainCentre_mm. The gearbox ratios are
% REAL (stock CBR600RR) and not variables; shift points are the lap sim's
% own best-gear choice at every speed.
%
%   [carOut, result] = optimizeDriveline(car)
%   [carOut, result] = optimizeDriveline(car, opts)
%     opts.events      events to score (default all four)
%     opts.bench       Tmin struct for real points (else points-weighted
%                      relative times: Accel 100, Skidpad 75, Autocross 125,
%                      Endurance 275 + Efficiency 100 on the lap time)
%     opts.nRatio      continuous grid points (default 9)
%     opts.front       candidate front sprocket teeth (default 12:15)
%     opts.rear        candidate rear sprocket teeth (default 32:56)
%     opts.V_grid      GGV speed grid (default the car's)
%     opts.progress    @(frac, msg)
%     opts.tracks      struct with .autocross / .endurance course cells
%                      (track/trackEnsemble.m): those events are scored as
%                      the mean over the courses (robust gearing)
%     opts.fixed       hold 'powertrain.driveline.frontSprocketTeeth' /
%                      'rearSprocketTeeth' / 'final_drive' at the car's value
%                      (opt/fixedSpec.m); both sprockets or the final drive
%                      held = the car is kept and only spec'd
%   result.ratioScan (table), .pairs (table), .best, .J0, .J, .times0, .times,
%   .accepted (false: carOut = car and .J / .times are the baseline; the
%   candidate's are in .candidateJ / .candidateTimes), .report, .time_s
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
t0 = tic;
R = carRegistry(); j = find(R.path == "powertrain.driveline.final_drive", 1);
if isempty(j), lo = 2.6; hi = 5.2; else, lo = R.lo(j); hi = R.hi(j); end
nRatio = getfield_or(opts, 'nRatio', 9);
front = getfield_or(opts, 'front', 12:15); rear = getfield_or(opts, 'rear', 32:56);
dl0 = car.powertrain.driveline;
% opts.fixed (16 Oct 2026): hold a sprocket (or the whole final drive) at the car's value
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
if any(strcmp(F.paths, 'powertrain.driveline.frontSprocketTeeth')), front = getfield_or(dl0, 'frontSprocketTeeth', front(1)); end
if any(strcmp(F.paths, 'powertrain.driveline.rearSprocketTeeth')), rear = getfield_or(dl0, 'rearSprocketTeeth', rear(1)); end
if any(strcmp(F.paths, 'powertrain.driveline.final_drive')) || (isscalar(front) && isscalar(rear))
    % nothing to choose: spec the car as it is
    front = getfield_or(dl0, 'frontSprocketTeeth', 13); rear = getfield_or(dl0, 'rearSprocketTeeth', round(13 * dl0.final_drive));
    nRatio = 1; lo = rear / front; hi = lo;
end
pitch = getfield_or(dl0, 'chainPitch_mm', 15.875); Ct = getfield_or(dl0, 'chainCentreTarget_mm', 400);
[~, t00] = eventScore(car, opts, []);                           % the starting car's times are the reference
score = @(c) eventScore(c, opts, t00);
J0 = score(car);
% ---- pass 1: continuous ratio
ratios = linspace(lo, hi, nRatio); J1 = zeros(size(ratios)); if nRatio == 1, ratios = lo; end
for k = 1:nRatio
    prog(0.45 * k / nRatio, sprintf('Final drive %.2f', ratios(k)));
    c = car; c.powertrain.driveline.final_drive = ratios(k);
    J1(k) = score(c);
end
[~, kBest] = min(J1);
ratioStar = ratios(kBest);
if kBest > 1 && kBest < nRatio                                   % parabolic refinement of the optimum
    y = J1(kBest-1:kBest+1); dx = ratios(2) - ratios(1);
    den = y(1) - 2 * y(2) + y(3);
    if den > 0, ratioStar = ratios(kBest) - dx * (y(3) - y(1)) / (2 * den); end
end
result.ratioScan = table(ratios(:), J1(:), 'VariableNames', {'final_drive', 'J'});
% ---- pass 2: integer pairs near the optimum
pairs = [];
for f = front
    for r = rear
        rt = r / f;
        if abs(rt / ratioStar - 1) <= 0.08, pairs(end+1, :) = [f, r, rt]; end %#ok<AGROW>
    end
end
if isempty(pairs)
    [~, i] = min(abs(rear / front(1) - ratioStar)); pairs = [front(1), rear(i), rear(i) / front(1)];
end
Jp = zeros(size(pairs, 1), 1); tp = cell(size(pairs, 1), 1); ch = cell(size(pairs, 1), 1);
for k = 1:size(pairs, 1)
    prog(0.45 + 0.5 * k / size(pairs, 1), sprintf('Sprockets %d / %d', pairs(k, 1), pairs(k, 2)));
    c = car; c.powertrain.driveline.final_drive = pairs(k, 3);
    [Jp(k), tp{k}] = score(c);
    ch{k} = chainDrive(pairs(k, 1), pairs(k, 2), pitch, Ct);
end
[Jbest, ib] = min(Jp);
result.pairs = table(pairs(:, 1), pairs(:, 2), pairs(:, 3), Jp, cellfun(@(c) c.links, ch), cellfun(@(c) c.centre_mm, ch), ...
    'VariableNames', {'front', 'rear', 'ratio', 'J', 'chainLinks', 'centre_mm'});
result.pairs = sortrows(result.pairs, 'J');
best = struct('front', pairs(ib, 1), 'rear', pairs(ib, 2), 'ratio', pairs(ib, 3), 'chain', ch{ib});
carOut = car;
carOut.powertrain.driveline.final_drive = best.ratio;
carOut.powertrain.driveline.frontSprocketTeeth = best.front; carOut.powertrain.driveline.rearSprocketTeeth = best.rear;
carOut.powertrain.driveline.chainLinks = best.chain.links; carOut.powertrain.driveline.chainCentre_mm = best.chain.centre_mm;
result.best = best; result.ratioStar = ratioStar; result.J0 = J0; result.J = Jbest; result.times0 = t00; result.times = tp{ib};
result.candidateJ = Jbest; result.candidateTimes = tp{ib};
result.accepted = Jbest <= J0 + 1e-9;
if ~result.accepted
    carOut = car; result.J = J0; result.times = t00;              % the car is unchanged, so the result's numbers are the car's
end
result.time_s = toc(t0);
result.report = sprintf('Final drive %.3f -> %d / %d = %.3f (%d-link chain, %.1f mm centres): objective %.3f -> %.3f; accel %.3f -> %.3f s, autocross %.3f -> %.3f s%s', ...
    dl0.final_drive, best.rear, best.front, best.ratio, best.chain.links, best.chain.centre_mm, J0, Jbest, t00(1), tp{ib}(1), t00(3), tp{ib}(3), ternary(result.accepted, '', ' (NOT applied: no improvement - the car and result.J / times stay at the baseline)'));
prog(1, result.report);
end

function [J, t] = eventScore(car, opts, tRef)
% J = sum over the events of (max points) x (time / reference time) - lower
% is better, 575 (100 + 75 + 125 + 275) for the reference car itself - or minus the real points
% when a bench with Tmin values is given
events = getfield_or(opts, 'events', {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'});
w = containers.Map({'Acceleration', 'Skidpad', 'Autocross', 'Endurance'}, {100, 75, 125, 275});
if isempty(tRef), tRef = ones(1, 4); end
eo = struct('progress', @(f, m) []);
if isfield(opts, 'V_grid'), eo.V_grid = opts.V_grid; end
bench = getfield_or(opts, 'bench', struct());
veh = build_vehicle(car); ggv = build_ggv(veh, getfield_or(opts, 'V_grid', car.sim.V_grid_mps));
eo.veh = veh; eo.ggv = ggv;
t = nan(1, 4); J = 0; names = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
for k = 1:4
    if ~any(strcmp(events, names{k})), continue, end
    key = lower(names{k}); if strcmp(key, 'acceleration'), key = 'accel'; end
    eo.bench = getfield_or(bench, key, []);
    ensemble = getfield_or(opts, 'tracks', []);
    if isstruct(ensemble) && isfield(ensemble, key) && ~isempty(ensemble.(key))
        trs = ensemble.(key); tt = zeros(1, numel(trs));                 % robust: mean over the rule courses (16 Oct 2026)
        for j = 1:numel(trs), rr = lap_sim(trs{j}, veh, ggv, 1); tt(j) = rr.lap_time; end
        t(k) = mean(tt); J = J + w(names{k}) * t(k) / tRef(k);
        continue
    end
    o = runEvent(car, names{k}, eo);
    t(k) = o.res.lap_time;
    if ~isempty(o.pts.Score), J = J - o.pts.Score; else, J = J + w(names{k}) * t(k) / tRef(k); end
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
