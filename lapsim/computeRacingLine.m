function [trackRL, info] = computeRacingLine(track, veh, ggv, rl, opts)
%COMPUTERACINGLINE The optimal line for THIS car on THIS track (24 Oct 2026):
% the second half of "optimal driving". The QSS solver (lap_sim.m) is already
% the minimum-time solution for a point mass on a FIXED path - apex-speed
% limited by the GGV, acceleration / braking limited by the forward /
% backward passes. What it cannot choose is the PATH. This function chooses
% it inside the lane width and hands lap_sim a new track (s, kappa, x, y)
% to drive.
%
%   [trackRL, info] = computeRacingLine(track, veh, ggv, rl)
%   [trackRL, info] = computeRacingLine(track, veh, ggv, rl, opts)
%
%   track : build_track schema with .width (m). A track without .width gets
%           the rule minimum (3.5 m open / Autocross D.11.1.1, 4.5 m closed /
%           Endurance D.12.2.2) and info.note says so.
%   veh, ggv : build_vehicle / build_ggv of the car
%   rl    : the car.sim.racingLine struct (any field may be missing):
%       .method    'curvature' - one minimum-curvature solve
%                              (track/optimize_racing_line.m)
%                  'time'      - (default) fixed-point iteration towards
%                              minimum TIME: min-curvature line -> lap_sim
%                              speed profile -> re-weight the curvature cost
%                              by the local speed -> solve again. Where the
%                              car is fast, curvature costs the lateral grip
%                              it is using (minimise curvature there); where
%                              it is slow and power-limited, the path length
%                              matters more than its curvature. The weight is
%                              w_i = 0.25 + (V_i / V_rms)^speedExp, the
%                              classic Braghin et al. (2008) / Kapania et al.
%                              (2016) compromise, 2-3 passes are enough.
%       .maxIter   path solves in 'time' mode incl. the first (default 3)
%       .speedExp  exponent of the speed weight (default 2)
%       .smoothing moving-average window on the offset profile, m (default 0)
%       .margin_m  distance kept from each edge, m (default
%                  0.3 + veh.overall_width_m / 2: the point mass has no
%                  width, the car does, and the cones are the edges)
%       .cache     reuse a line already computed for the same track + car
%                  (default true; persistent in-session map keyed by a hash
%                  of track geometry, width, margin, method and the GGV)
%   opts.n_loops   lap_sim passes (default 3); opts.progress(frac, msg)
%
%   trackRL : optimize_racing_line's output track (s, ds, kappa, x, y,
%             heading, length recomputed; width, timing_start_s, features,
%             event ... copied through) plus trackRL.racingLine:
%       key, method, iterations, margin_m, width_m, offset_m (lateral offset
%       from the centreline per node, +left), lapTimeCentreline_s, lapTime_s
%       (QSS on the line), gain_s, fellBackToCentreline, history (lap time
%       of every candidate line), info (optimize_racing_line's info)
%   info    : the same struct (trackRL.racingLine)
%
% The centreline is itself a feasible line (offset 0), so if no candidate
% beats it the centreline is returned with gain 0 and fellBackToCentreline
% = true - a minimum-time choice never reports a negative gain.
if nargin < 4 || isempty(rl), rl = struct(); end
if nargin < 5 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
n_loops = getfield_or(opts, 'n_loops', 3);
method = lower(getfield_or(rl, 'method', 'time'));
if ~any(strcmp(method, {'curvature', 'time'}))
    error('computeRacingLine:method', 'car.sim.racingLine.method must be ''curvature'' or ''time'' (got ''%s'').', method);
end
maxIter   = max(1, round(getfield_or(rl, 'maxIter', 3)));
if strcmp(method, 'curvature'), maxIter = 1; end
speedExp  = getfield_or(rl, 'speedExp', 2);
smoothing = getfield_or(rl, 'smoothing', 0);
useCache  = getfield_or(rl, 'cache', true);
margin    = getfield_or(rl, 'margin_m', []);
if isempty(margin), margin = 0.3 + veh.overall_width_m / 2; end
closed = isfield(track, 'closed') && ~isempty(track.closed) && track.closed;
note = '';
if ~isfield(track, 'width') || isempty(track.width)
    if closed, track.width = 4.5; note = 'track had no width: the D.12.2.2 minimum 4.5 m was assumed';
    else,      track.width = 3.5; note = 'track had no width: the D.11.1.1 minimum 3.5 m was assumed';
    end
end

% ---- cache key: the track geometry, the corridor and (time mode) the car's envelope
keyS = struct('s', track.s(:)', 'kappa', track.kappa(:)', 'closed', closed, 'width', track.width, ...
    'margin', margin, 'method', method, 'maxIter', maxIter, 'speedExp', speedExp, 'smoothing', smoothing, ...
    'timing', getfield_or(track, 'timing_start_s', 0), 'n_loops', n_loops);
if strcmp(method, 'time')
    keyS.ggv = [ggv.V(:)' ggv.ay_max(:)' ggv.ax_accel_max(:)' ggv.ax_brake_max(:)'];
end
key = structHash(keyS);
persistent cacheMap
if isempty(cacheMap), cacheMap = containers.Map('KeyType', 'char', 'ValueType', 'any'); end
if useCache
    if isfield(track, 'racingLine') && isstruct(track.racingLine) && isfield(track.racingLine, 'key') && strcmp(track.racingLine.key, key) ...
            && isfield(track, 'is_racing_line')
        trackRL = track; info = track.racingLine; return      % already the line for this car
    end
    if isKey(cacheMap, key)
        hit = cacheMap(key);
        trackRL = hit.trackRL; info = hit.info; return
    end
end

% ---- the centreline is the reference (and a feasible candidate)
prog(0.05, 'Racing line: centreline reference lap');
resC = lap_sim(track, veh, ggv, n_loops);
T0 = resC.lap_time;
N = numel(track.s);
olOpts = struct('margin_m', margin, 'smoothing_m', smoothing);
w = ones(N, 1);
best = []; bestT = Inf; bestInfo = []; history = zeros(1, maxIter); bestIt = 0;
for it = 1:maxIter
    prog(0.1 + 0.8 * (it - 1) / maxIter, sprintf('Racing line: %s pass %d of %d', method, it, maxIter));
    olOpts.node_weights = w;
    [cand, infoK] = optimize_racing_line(track, veh, olOpts);
    r = lap_sim(cand, veh, ggv, n_loops);
    history(it) = r.lap_time;
    if r.lap_time < bestT
        best = cand; bestT = r.lap_time; bestInfo = infoK; bestIt = it;
    end
    if it < maxIter
        % re-weight the curvature cost by the speed the car actually carries
        % on the current line (node i of the line is node i of the centreline)
        V = r.V(:);
        Vn = V / max(sqrt(mean(V.^2)), 1);
        w = 0.25 + Vn.^speedExp;
    end
end
fellBack = false;
if isempty(best) || bestT > T0
    % no candidate beat the centreline: it is the minimum-time choice among them
    olOpts.node_weights = [];
    best = track;
    best.is_racing_line = true;
    best.n_offset = zeros(size(track.s));
    best.centerline = track;
    bestT = T0; fellBack = true; bestIt = 0;
    if isempty(bestInfo), bestInfo = struct(); end
end
info = struct('key', key, 'method', method, 'iterations', maxIter, 'bestPass', bestIt, 'margin_m', margin, ...
    'width_m', track.width, 'offset_m', best.n_offset(:)', 'lapTimeCentreline_s', T0, 'lapTime_s', bestT, ...
    'gain_s', T0 - bestT, 'fellBackToCentreline', fellBack, 'history', history, 'note', note, 'info', bestInfo);
trackRL = best;
trackRL.racingLine = info;
if useCache
    if cacheMap.Count > 64, cacheMap = containers.Map('KeyType', 'char', 'ValueType', 'any'); end
    cacheMap(key) = struct('trackRL', trackRL, 'info', info);
end
prog(1, 'Racing line done');
end
