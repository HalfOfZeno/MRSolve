function [T, S] = perEventSetup(car, ctx, opts)
%PEREVENTSETUP Per-event track setup (3 Nov 2026): FS allows setup changes between disciplines, so each event is run at
% its own best setup and the design is judged on those times. The trackside parameters searched are the anti-roll bars,
% static camber and static toe front / rear (registry bounds). Objective per event = the yaw-moment-diagram trimmed
% lateral limit at that event's median cornering speed (Milliken RCVD ch. 8: the steady-state limit is what a setup
% change buys; Smith, Tune to Win ch. 6-7: bars / camber / toe set balance and the usable tyre peak), with the limit kept
% yaw-stable (dN/dbeta > 0) at the event's fastest cornering speed for Autocross / Endurance. Acceleration keeps the
% Autocross setup (bars, camber, toe barely matter in a straight line; launch is TC / LC, wing angle needs aero data).
% Springs stay at the ride-frequency design (they set the aero platform, not a steady-state balance trim).
%   [T, S] = perEventSetup(car, ctx)            car: aero config already applied (e.g. aeroConfig(car, 'full'))
%   T   [accel skid AX end] times at the per-event setups (QSS events, grip calibrated per setup at the event speeds)
%   S   table: event x parameter setup sheet, plus the adjustment range the hardware must cover (min/max over events)
if nargin < 3, opts = struct(); end
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
vars = getfield_or(opts, 'vars', {'setup.arbFront_NmPerDeg', 'setup.arbRear_NmPerDeg', 'setup.staticCamberFront_deg', ...
    'setup.staticCamberRear_deg', 'setup.staticToeFront_deg', 'setup.staticToeRear_deg'});
B = cell2mat(cellfun(@(p) bnd(p), vars(:), 'UniformOutput', false));
ev = {'Skidpad', 'Autocross', 'Endurance'}; T = nan(1, 4); X = nan(numel(ev), numel(vars)); ay = nan(numel(ev), 1); Vs = cell(numel(ev), 1);
eo = struct('progress', @(f, m) []);
for e = 1:numel(ev)
    c0 = car; if isfield(c0.sim, 'ayScale'), c0.sim = rmfield(c0.sim, 'ayScale'); end
    r = runEvent(c0, ev{e}, eo); s = r.res; cor = abs(s.lat_g) > 0.5 * max(abs(s.lat_g)); v = sort(s.V(cor));
    Vmed = v(ceil(0.5 * numel(v))); Vhi = v(end); Vcal = unique(v(max(1, ceil([0.1 0.5 0.9] * numel(v)))))';
    if strcmp(ev{e}, 'Skidpad'), Vstab = []; else, Vstab = Vhi; end
    [c, ay(e)] = search(c0, vars, B, Vmed, Vstab);
    X(e, :) = cellfun(@(p) getPath(c, p), vars);
    c.sim.ayScale = ayCalibration(c, Vcal, @mmdOneSided); Vs{e} = Vcal;
    [~, info] = eventPoints('points', c, ctx); ti = info.times;            % all four on this setup; keep this event's
    k = find(strcmp({'Acceleration', 'Skidpad', 'Autocross', 'Endurance'}, ev{e})); T(k) = ti(k);
    if strcmp(ev{e}, 'Autocross'), T(1) = ti(1); end                        % acceleration on the Autocross setup
end
S = array2table(X, 'VariableNames', regexprep(vars, '^setup\.', ''), 'RowNames', ev);
S{'range_min', :} = min(X, [], 1); S{'range_max', :} = max(X, [], 1);
S.ayMMM_g = [ay; NaN; NaN];
end

function [c, best] = search(c, vars, B, V, Vstab)
% compass search on the normalised box, start at the car's own values, steps 1/4 -> 1/16 of the box
n = numel(vars); u = arrayfun(@(i) (getPath(c, vars{i}) - B(i, 1)) / diff(B(i, :)), 1:n); u = min(max(u, 0), 1);
f = @(u) score(apply(c, vars, B, u), V, Vstab); best = f(u); h = 0.25;
while h >= 0.0625
    moved = false;
    for i = 1:n
        for sgn = [1 -1]
            w = u; w(i) = min(max(w(i) + sgn * h, 0), 1); if w(i) == u(i), continue, end
            fw = f(w); if fw > best + 1e-4, u = w; best = fw; moved = true; end
        end
    end
    if ~moved, h = h / 2; end
end
c = apply(c, vars, B, u);
end

function c = apply(c, vars, B, u)
for i = 1:numel(vars), c = setPath(c, vars{i}, B(i, 1) + u(i) * diff(B(i, :))); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end

function J = score(c, V, Vstab)
try
    cd = carDerive(c, 'standard'); m = yawMomentDiagram(cd, V, mmdOneSided(c, V)); J = m.ayMaxTrim_g;
    if ~isempty(Vstab)
        ms = yawMomentDiagram(cd, Vstab, mmdOneSided(c, Vstab)); si = ms.stabilityIndexAtLimit;
        if ~(si > 0), J = J - 10; end                                       % unstable limit: rejected
    end
    if ~isfinite(J), J = -Inf; end
catch
    J = -Inf;
end
end

function v = getPath(s, p), f = strsplit(p, '.'); v = s; for k = 1:numel(f), v = v.(f{k}); end, end
function s = setPath(s, p, v), f = strsplit(p, '.'); s = setfield(s, f{:}, v); end %#ok<SFLD>
