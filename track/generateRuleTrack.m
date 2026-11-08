function track = generateRuleTrack(event, opts)
%GENERATERULETRACK A random Autocross / Endurance course built from the
% FEATURES the rules specify. Two rulesets (opts.ruleset):
%
% 'FS2027' (DEFAULT, 8 Nov 2026) - Formula Student 2027 limits:
%   FS D 6.1 (Autocross) / D 7.1 (Endurance): straights <= 80 m; slaloms =
%     cones in a straight line at 7.5-12 m (AX) / 9-15 m (END); chicanes,
%     multiple turns, decreasing-radius turns; minimum track width 3 m;
%     autocross < 1.5 km, endurance lap ~1 km (+-30 % checked)
%   FS D 1.1.10: minimum turning diameter 9 m (outside diameter of every arc
%     of the course, 2 R_centreline + width, is checked)
%   FS has no constant-turn diameter band and no average-speed envelope
%   (FSAE D.11 / D.12 have both): the corner mix is CALIBRATED to the real
%   tier-A/B FS/FSAE centreline courses of the track library
%   (data/tracks, index.csv; tools/tracks/compare_gen.py; NOTES.md) -
%   hairpin turnarounds (155-205 deg at R 4.5-9.6 m AX / 4.5-14 m END,
%   ~6 / ~4 per km), corner complexes (esses, turn-counter-turn,
%   counter-main-counter), entry/exit transitions (spirals + R 30-35 m
%   tails), <= 2 slaloms per course (0.5 AX / 0.3 END per eligible
%   straight), straights fitted so the loop closes at the target length.
%   The calibration bands are generator settings, not rules; the rule
%   checks are in track.features (pass column) and track.rules.fs2027.
%   Random draws are rand() only, so a seed gives the same course as the
%   Python port (tools/tracks/gen_rule_track.py) with numpy's MT19937.
%
% 'FSAE-legacy' - the 16 Oct 2026 generator, unchanged (FSAE D.11.1.1 /
%   D.12.2.2 bands, severity calibrated so the car's average speed lands in
%   40-48 / 48-57 km/h): reproduces every earlier result.
%
%   track = generateRuleTrack('autocross')            (random seed)
%   track = generateRuleTrack('endurance', opts)
%     opts.ruleset         'FS2027' (default) | 'FSAE-legacy'
%     opts.seed            integer (default random; stored in track.gen.seed)
%     opts.ds_mesh         node spacing, m (default 1.0)
%     opts.transition_m    build_track curvature ramp (default 0; the FS2027
%                          courses already carry their own transitions)
%     opts.width_m         lane width (default the rule minimum: 3.0 FS,
%                          3.5 / 4.5 FSAE)
%     opts.targetLength_m  (default 800 autocross, 1000 endurance)
%     opts.severity        0..1 (default 0.5 FS2027, 0.6 legacy): more
%                          vertices, smaller turns, more chicanes
%     opts.veh, opts.ggv   when given, the car's lap is simulated and stored
%                          (track.avgSpeed_kmh, .topSpeed_kmh, .lapTime_s)
%     opts.calibrate       FS2027: false (DEFAULT) | 'proxyB' | 'car' | true
%                          - false: the course is drawn from the calibrated
%                            feature mix and NOT tuned to any car;
%                          - 'proxyB': severity bisected so the course's
%                            generic-car speed (trackSpeedProxy, proxy B) hits
%                            this seed's quantile of the real courses' proxy-B
%                            distribution (R.proxyB_mps = [p10 p50 p90]; or
%                            opts.proxyTarget_mps) - car-independent;
%                          - 'car': the same on THIS car's lap_sim speed
%                            against opts.speedTarget = [p10 p50 p90] km/h
%                            (realSpeedTarget(veh, ggv, libRoot, event) on the
%                            real tier-A courses); true = 'car' when veh and
%                            speedTarget are given, else 'proxyB'.
%                          Calibrated courses are never rejected for speed.
%                          legacy: true (default) = the 40-48 / 48-57 km/h band
%     opts.speedTarget     [p10 p50 p90] km/h for 'car' (see above)
%     opts.bandOverrides   struct merged into the FS2027 bands (calibration
%                          experiments only)
%     opts.maxTries        re-rolls on self-approach / length failure (12)
%   track: the build_track schema (s, kappa, ds, closed, length, x, y,
%     heading, width, timing_start_s for the standing start) plus
%     .event, .gen (resolved options + seed, seedUsed, ruleset, calibrateMode,
%     speedTargetUsed), .rules_bands, .features (table: type, s0, s1, value,
%     rule, limit, pass [, radius_m, turn_deg for FS2027]), .rules (allPass,
%     failing rows, nFeatures [, fs2027 checks]), .closure_gap_m (closed)
% FS2027 feature values: straight = length (limit 80 m); turn / decreasing /
% hairpin / chicane = turning (outside) diameter 2 R + w (limit >= 9 m);
% slalom = cone spacing (band); course = length.
% Autocross is an OPEN course (standing start; the lap sim times from the
% staging line); Endurance is a CLOSED loop (flying laps).
if nargin < 2 || isempty(opts), opts = struct(); end
event = validatestring(event, {'autocross', 'endurance'});
ruleset = validatestring(getfield_or(opts, 'ruleset', 'FS2027'), {'FS2027', 'FSAE-legacy'});
if strcmp(ruleset, 'FSAE-legacy')
    track = generateLegacy(event, opts);
    return
end
R = ruleBandsFS(event);
ov = getfield_or(opts, 'bandOverrides', struct()); fo = fieldnames(ov);
for k = 1:numel(fo), R.(fo{k}) = ov.(fo{k}); end
o = struct('seed', [], 'ds_mesh', 1.0, 'transition_m', 0, 'width_m', R.widthMin, 'targetLength_m', R.targetLength, ...
    'maxTries', 12, 'veh', [], 'ggv', [], 'staging_m', 0.30, 'progress', @(m) [], 'noCheck', false, 'severity', 0.5, ...
    'calibrate', false, 'speedTarget', [], 'proxyTarget_mps', [], 'ruleset', ruleset);
fn = fieldnames(opts); for k = 1:numel(fn), o.(fn{k}) = opts.(fn{k}); end
if isempty(o.seed), o.seed = randi(2^31 - 1); end
mode = calibrationMode(o);
rngSaved = rng; cleanup = onCleanup(@() rng(rngSaved));
ggv = [];
if ~isempty(o.veh), ggv = o.ggv; if isempty(ggv), ggv = build_ggv(o.veh, 0:1:45); end, end
seed = o.seed; why = ''; vt = NaN; sev = o.severity; ok = false;
for attempt = 1:o.maxTries
    [track, F, ok, why] = buildFS(event, R, o, seed, o.severity);
    sev = o.severity;
    if ok && ~strcmp(mode, 'none')
        % the same seed (same polygon and draws) at the severity that puts
        % the course on this seed's quantile of the target distribution
        vt = targetSpeed(o, R, mode);
        v = measureSpeed(track, event, o, ggv, mode);
        lo = 0; hi = 1; best = struct('err', abs(v - vt), 'track', track, 'F', {F}, 'sev', sev);
        for it = 1:8
            if best.err <= 0.02 * vt, break, end
            if v > vt, lo = sev; else, hi = sev; end
            sev = (lo + hi) / 2;
            [t2, F2, ok2] = buildFS(event, R, o, seed, sev);
            if ~ok2, continue, end
            v = measureSpeed(t2, event, o, ggv, mode);
            if abs(v - vt) < best.err, best = struct('err', abs(v - vt), 'track', t2, 'F', {F2}, 'sev', sev); end
        end
        track = best.track; F = best.F; sev = best.sev;
    end
    if ok, break, end
    o.progress(sprintf('seed %d rejected (%s), re-rolling', seed, why));
    seed = seed + 7919;
end
if ~ok, error('generateRuleTrack:noCourse', 'No rule-compliant %s course in %d tries from seed %d (last: %s).', event, o.maxTries, o.seed, why); end
if ~isempty(o.veh), track = speedOf(track, event, o, ggv); end
o.seedUsed = seed; o.severityRequested = o.severity; o.severity = sev; o.calibrateMode = mode; o.speedTargetUsed = vt;
track.event = event; track.width = o.width_m; track.gen = o; track.rules_bands = R;
% ---- the rule table (every feature against its FS 2027 limit)
w = o.width_m;
L = track.length - strcmp(event, 'autocross') * o.staging_m;
for k = 1:size(F, 1)
    v = F{k, 4};
    switch F{k, 1}
        case 'straight',                             F{k, 7} = v <= R.straightMax + 1e-9;
        case {'turn', 'decreasing', 'hairpin', 'chicane'}, F{k, 7} = v >= R.minTurnDia - 1e-9;
        case 'slalom',                               F{k, 7} = v >= R.slalom(1) - 1e-9 && v <= R.slalom(2) + 1e-9 && 2 * F{k, 8} + w >= R.minTurnDia - 1e-9;
        otherwise,                                   F{k, 7} = true;
    end
end
lenOk = lengthOk(L, R, o.targetLength_m);
F(end+1, :) = {'course', 0, L, L, R.ruleLength, o.targetLength_m, lenOk, NaN, NaN};
F = cell2table(F, 'VariableNames', {'type', 's0', 's1', 'value', 'rule', 'limit', 'pass', 'radius_m', 'turn_deg'});
track.features = F;
% course-level FS 2027 checks, measured on the built course itself
isS = strcmp(F.type, 'straight'); isSl = strcmp(F.type, 'slalom');
chk.longestStraight_m = max([0; runStraights(F)]);
chk.minTurningDia_m = 2 / max(abs(track.kappa)) + w;
chk.width_m = w;
chk.nSlaloms = nnz(isSl); chk.nHairpins = nnz(strcmp(F.type, 'hairpin'));
chk.length_m = L;
chk.pass = struct('straights', chk.longestStraight_m <= R.straightMax + 1e-6, 'turningDiameter', chk.minTurningDia_m >= R.minTurnDia - 1e-6, ...
    'width', w >= R.widthMin - 1e-9, 'slaloms', chk.nSlaloms <= R.slalomMax, 'length', lenOk);
chk.rules = struct('straights', R.ruleStraight, 'turningDiameter', R.ruleTurnDia, 'width', R.ruleWidth, 'slaloms', R.ruleSlalom, 'length', R.ruleLength);
pv = struct2cell(chk.pass);
track.rules = struct('allPass', all(F.pass) && all([pv{:}]), 'failing', F(~F.pass, :), 'nFeatures', height(F) - 1, 'fs2027', chk);
if ~any(isS), track.rules.allPass = false; end
end

% ======================================================================
% FS 2027
% ======================================================================
function R = ruleBandsFS(event)
% FS 2027 limits (RULES: straightMax, minTurnDia, widthMin, slalom band,
% lengthMax / the 30 % length band) + the generator's CALIBRATION bands (not
% rules; fitted 8 Nov 2026 to the tier-A/B real centreline courses with
% tools/tracks/compare_gen.py, NOTES.md). Units: m, deg, per km.
%   nVert        polygon vertices (each a corner complex or a turnaround)
%   turnDia      constant-turn centreline diameter band, turnBias its skew
%   hairpinTurn  turnaround angle; hairpinR its radius band (hairpinRbias
%                skew); hairpinRate turnarounds per km of target length
%   subDeg       counter-turn angle in a complex; mainMaxDeg cap of a non-
%                hairpin turn; complexP = P(1 corner), P(2 corners) per vertex
%   spiral, spiralCap, tailR, tailLen  entry / exit transitions (expandFS)
%   linkMax      straight link inside a complex; straightMin edge straight
%   slalomProb   per eligible straight (<= slalomMax per course); chicaneProb
%   featMargin   plain straight kept at each end of a slalom / chicane
%   proxyB_mps   the real courses' proxy-B speed p10 / p50 / p90 (calibrate 'proxyB')
R = struct('ruleset', 'FS2027', 'straightMax', 80, 'minTurnDia', 9, 'widthMin', 3.0, 'slalomMax', 2, ...
    'hairpinTurn', [155 205], 'nSp', 3, 'radJitter', 0.5);
switch event
    case 'autocross'
        R2 = struct('slalom', [7.5 12.0], 'targetLength', 800, 'lengthMax', 1500, 'slalomProb', 0.5, ...
            'nVert', [8 10], 'turnDia', [20 36], 'turnBias', 1.15, 'spiral', 0.65, 'spiralCap', 0.85, 'tailR', 35, 'tailLen', 7.0, ...
            'subDeg', [20 87], 'linkMax', 8.3, 'chicaneProb', 0.02, 'pDecreasing', 0.45, 'mainMaxDeg', 145, 'complexP', [0.16 0.65], ...
            'straightMin', 3.0, 'featMargin', 3.8, 'hairpinR', [4.5 9.6], 'hairpinRbias', 1.36, 'hairpinRate', [6.4 11.0], ...
            'proxyB_mps', [12.86 15.40 16.48], ...
            'ruleStraight', 'FS D 6.1', 'ruleSlalom', 'FS D 6.1', 'ruleWidth', 'FS D 6.1', 'ruleLength', 'FS D 6.1 (< 1.5 km)');
    case 'endurance'
        R2 = struct('slalom', [9.0 15.0], 'targetLength', 1000, 'lengthMax', 1300, 'slalomProb', 0.3, ...
            'nVert', [7 10], 'turnDia', [17 58], 'turnBias', 0.8, 'spiral', 1.0, 'spiralCap', 0.55, 'tailR', 30, 'tailLen', 10, ...
            'subDeg', [30 90], 'linkMax', 2.0, 'chicaneProb', 0.086, 'pDecreasing', 0.21, 'mainMaxDeg', 145, 'complexP', [0.28 0.63], ...
            'straightMin', 6.2, 'featMargin', 6.7, 'hairpinR', [4.5 14.0], 'hairpinRbias', 0.8, 'hairpinRate', [3.3 5.25], ...
            'proxyB_mps', [15.90 17.42 18.24], ...
            'ruleStraight', 'FS D 7.1', 'ruleSlalom', 'FS D 7.1', 'ruleWidth', 'FS D 7.1', 'ruleLength', 'FS D 7.1 (lap ~1 km)');
end
f = fieldnames(R2); for k = 1:numel(f), R.(f{k}) = R2.(f{k}); end
R.ruleTurnDia = 'FS D 1.1.10';
R.ruleCorner = sprintf('%s / D 1.1.10', R.ruleStraight);
end

function mode = calibrationMode(o)
c = o.calibrate;
if islogical(c) || isnumeric(c)
    if ~c, mode = 'none';
    elseif ~isempty(o.veh) && ~isempty(o.speedTarget), mode = 'car';
    else, mode = 'proxyB';
    end
else
    mode = validatestring(c, {'none', 'proxyB', 'car'});
end
if strcmp(mode, 'car') && (isempty(o.veh) || isempty(o.speedTarget))
    error('generateRuleTrack:calibrate', 'calibrate = ''car'' needs opts.veh and opts.speedTarget = [p10 p50 p90] km/h (realSpeedTarget).');
end
end

function vt = targetSpeed(o, R, mode)
% this seed's target: the golden-ratio quantile of the seed (no draw from the
% course's random stream) on the piecewise-linear quantile function through
% (0.1, p10), (0.5, p50), (0.9, p90)
if strcmp(mode, 'car'), p = o.speedTarget; else, p = getfield_or(o, 'proxyTarget_mps', R.proxyB_mps); end
q = mod(double(o.seed) * 0.6180339887498949, 1);
if q <= 0.5, vt = p(1) + (q - 0.1) * (p(2) - p(1)) / 0.4; else, vt = p(2) + (q - 0.5) * (p(3) - p(2)) / 0.4; end
end

function v = measureSpeed(track, event, o, ggv, mode)
if strcmp(mode, 'car')
    t = speedOf(track, event, o, ggv); v = t.avgSpeed_kmh;
else
    P = trackSpeedProxy(track); v = P.vavgB_mps;
end
end

function ok = lengthOk(L, R, Lt)
ok = abs(L / Lt - 1) <= 0.3 && L < R.lengthMax;
end

function [track, F, ok, why] = buildFS(event, R, o, seed, sev)
% one draw of the course at this seed and severity, built and checked
rng(seed, 'twister');
oo = o; oo.severity = sev;
track = []; F = cell(0, 9);
[segs, F, ok, why] = drawCourseFS(event, R, oo);
if ~ok, return, end
if strcmp(event, 'autocross')
    track = build_track([{{'straight', o.staging_m}}, segs], o.ds_mesh, false, o.transition_m);
    track.timing_start_s = o.staging_m;
    for k = 1:size(F, 1), F{k, 2} = F{k, 2} + o.staging_m; F{k, 3} = F{k, 3} + o.staging_m; end
else
    track = build_track(segs, o.ds_mesh, true, o.transition_m);
end
[ok, why] = checkPlan(track, o.width_m, o.transition_m == 0);
Lc = track.length - strcmp(event, 'autocross') * o.staging_m;
if ok && ~lengthOk(Lc, R, o.targetLength_m), ok = false; why = sprintf('course %.0f m outside the length band', Lc); end
if o.noCheck, ok = true; end
end

function [segs, F, ok, why] = drawCourseFS(event, R, o)
% The course is a rounded star-shaped polygon (as the legacy generator), but
% every vertex is a corner COMPLEX or a hairpin TURNAROUND (an arc chain with
% links whose net turn is the vertex turn, solved onto the polygon's edges by
% its tangent lengths), every arc carries entry / exit transitions, and the
% polygon is scaled ONCE, exactly, so the course is targetLength long
% (corners do not scale with the polygon: perimeter = L + sum(tangents) -
% sum(corner lengths)). Straights shorter than straightMin are lengthened by
% fitStraights (least-squares change of all straights that keeps the loop
% closed and the length exact); corners shrink only if that is infeasible.
% Edges carry slaloms / chicanes (zero-net features). Draw order (rand only):
% n, polygon angles, radii, hairpin rate, hairpin scores, then per vertex 9
% (complex) or 6 (turnaround) draws, then per straight 4 (+2 for a chicane).
w = o.width_m; Ltarget = o.targetLength_m; closed = strcmp(event, 'endurance');
sev = min(max(o.severity, 0), 1);
ok = false; why = 'no skeleton'; segs = {}; F = cell(0, 9);
for attempt = 1:30
    n = R.nVert(1) + floor((R.nVert(2) - R.nVert(1) + 1) * rand) + floor(2 * sev + 0.5);
    R0 = Ltarget / (2 * pi) * 1.05;
    th = sort(mod((0:n-1) * 2*pi/n + 0.5 * (2*pi/n) * (rand(1, n) - 0.5), 2*pi));
    rad = R0 * (1 + R.radJitter * (0.5 + sev) * (2 * rand(1, n) - 1));
    V = [rad .* cos(th); rad .* sin(th)]';
    rate = R.hairpinRate(1) + rand * diff(R.hairpinRate);
    score = rand(1, n);
    [L, u, phi] = vertexTurns(V);
    if any(abs(phi) > deg2rad(140)) || any(abs(phi) < deg2rad(12)), why = 'vertex turn'; continue, end
    nHp = min(floor(rate * Ltarget / 1000 + 0.5), floor(n / 2));
    key = score + abs(phi)' / pi;
    [~, ordK] = sort(key, 'descend');
    isHp = false(1, n);
    for i = ordK
        if nnz(isHp) >= nHp, break, end
        if isHp(mod(i-2, n) + 1) || isHp(mod(i, n) + 1), continue, end    % no two turnarounds on neighbouring vertices
        isHp(i) = true;
    end
    corners = cell(1, n);
    for i = 1:n
        if isHp(i), corners{i} = designHairpinFS(phi(i), R, w, sev); else, corners{i} = designCornerFS(phi(i), R, w, sev); end
    end
    % the polygon scale that makes the course Ltarget long, then the straights
    % closest to the polygon's that keep the loop closed and are all >=
    % straightMin (fitStraights); only when that is infeasible are the
    % corners made smaller
    good = false; S = [];
    for shrink = 1:7
        tin = zeros(n, 1); tout = zeros(n, 1);
        for i = 1:n, [tin(i), tout(i)] = tangentsFS(corners{i}, R, u(mod(i-2, n) + 1, :), u(i, :)); end
        C = sum(cellfun(@(c) cornerLenFS(c, R), corners));
        P = Ltarget + sum(tin) + sum(tout) - C;
        if P > 0
            S = L * (P / sum(L)) - tout - tin([2:n, 1]);
            if any(S < R.straightMin - 1e-9), S = fitStraights(S, u, R.straightMin, Ltarget - C); end
            if ~isempty(S), good = true; break, end
        end
        for i = 1:n, corners{i} = shrinkCornerFS(corners{i}, R, w); end
    end
    if ~good, why = 'corners do not fit the polygon'; continue, end
    % ---- assemble; autocross starts on the longest straight
    order = 1:n;
    if ~closed, [~, i0] = max(S); order = [i0:n, 1:i0-1]; end
    segs = {}; F = cell(0, 9); s = 0; nSl = 0;
    for q = 1:n
        i = order(q);
        [fsegs, rows, nSl] = straightFeatureFS(S(i), R, w, sev, nSl);
        [segs, F, s] = appendRows(segs, F, s, fsegs, rows);
        c = corners{mod(i, n) + 1};
        P = expandFS(c, R);
        for k = 1:numel(c.isArc)
            sel = P.base == k;
            if ~any(sel), continue, end
            if ~c.isArc(k)
                sg = {{'straight', c.r(k)}};
                [segs, F, s] = appendRows(segs, F, s, sg, {'straight', 1, c.r(k), R.ruleStraight, R.straightMax, NaN, NaN});
                continue
            end
            idx = find(sel); sg = cell(1, numel(idx));
            for j = 1:numel(idx), sg(j) = arcSeg(P.r(idx(j)), P.ang(idx(j))); end
            row = {c.part{k}, numel(idx), 2 * abs(c.r(k)) + w, R.ruleCorner, R.minTurnDia, abs(c.r(k)), rad2deg(sum(P.ang(idx)))};
            [segs, F, s] = appendRows(segs, F, s, sg, row);
        end
    end
    ok = true; why = '';
    break
end
end

function [segs, F, s] = appendRows(segs, F, s, fsegs, rows)
% rows: {type, nSegments, value, rule, limit, radius_m, turn_deg} per row,
% the rows covering fsegs in order; F rows get their s-range here
k = 1;
for i = 1:size(rows, 1)
    nsub = rows{i, 2}; Ls = 0;
    for j = k:k + nsub - 1, Ls = Ls + segLen(fsegs{j}); end
    F(end+1, :) = {rows{i, 1}, s, s + Ls, rows{i, 3}, rows{i, 4}, rows{i, 5}, true, rows{i, 6}, rows{i, 7}}; %#ok<AGROW>
    s = s + Ls; k = k + nsub;
end
segs = [segs, fsegs];
end

function [L, u, phi] = vertexTurns(V)
n = size(V, 1);
E = circshift(V, -1) - V; L = hypot(E(:, 1), E(:, 2)); u = E ./ L;
phi = zeros(n, 1);
for i = 1:n, a = u(mod(i-2, n) + 1, :); b = u(i, :); phi(i) = atan2(a(1)*b(2) - a(2)*b(1), a*b'); end
end

function S = fitStraights(S0, u, Smin, Ltot)
% the straights closest to S0 (least squares) that keep the loop closed
% (sum S_i u_i unchanged), give the course its length (sum S_i = Ltot) and
% are all >= Smin: equality-constrained least squares with the violators
% clamped at Smin one round at a time; [] when infeasible
n = numel(S0); S0 = S0(:);
A = [u(:, 1)'; u(:, 2)'; ones(1, n)];
b = A * S0; b(3) = Ltot;
fixed = false(n, 1);
for it = 1:n
    free = ~fixed;
    if nnz(free) < 3, S = []; return, end
    Af = A(:, free); bf = b - A(:, fixed) * (Smin * ones(nnz(fixed), 1));
    M = Af * Af';
    if abs(det(M)) < 1e-9, S = []; return, end
    x = S0(free) + Af' * (M \ (bf - Af * S0(free)));
    S = Smin * ones(n, 1); S(free) = x;
    bad = free & (S < Smin - 1e-9);
    if ~any(bad), return, end
    fixed = fixed | bad;
end
S = [];
end

function D = turnDiaFS(R, sev, uu)
% constant-turn diameter (centreline) inside the calibration band, biased to
% the small end by turnBias and the severity
D = R.turnDia(1) + uu ^ (R.turnBias * (0.5 + sev)) * diff(R.turnDia);
end

function c = chainOf(type, isArc, r, ang, part)
% a corner chain: piece k is an arc (signed radius r(k), angle ang(k) rad)
% or a link (straight of length r(k)); tf = transition scale (shrinks)
c = struct('type', type, 'isArc', logical(isArc), 'r', r, 'ang', ang, 'part', {part}, 'tf', 1);
end

function c = designCornerFS(phi, R, w, sev)
% an ordinary vertex (net turn phi) as a complex of k = 1, 2 or 3 corners:
% k = 1 a constant or decreasing-radius turn; k = 2 a counter-turn linked to
% the main turn (esses); k = 3 turn - counter - turn or counter - main -
% counter; links 0-linkMax m between. Always nine draws.
a = abs(phi); sg = sign(phi);
U = rand(1, 9); uk = U(1); up = U(2); um1 = U(3); um2 = U(4);
r1 = turnDiaFS(R, sev, U(5)) / 2; r2 = turnDiaFS(R, sev, U(6)) / 2; r3 = turnDiaFS(R, sev, U(7)) / 2;
lo = deg2rad(R.subDeg(1)); hi = deg2rad(R.subDeg(2)); m1 = lo + um1 * (hi - lo); m2 = lo + um2 * (hi - lo);
l1 = U(8) * R.linkMax; l2 = U(9) * R.linkMax;
amax = deg2rad(R.mainMaxDeg); amin = deg2rad(15);
P = R.complexP;
if uk < P(1)
    if up < R.pDecreasing && a > deg2rad(50)
        rb = max([0.55 * r1, 6.0, (R.minTurnDia - w) / 2]);
        a1 = a * (0.4 + 0.2 * um1);
        c = chainOf('decreasing', [1 1], sg * [r1 rb], [a1, a - a1], {'decreasing', 'decreasing'});
    else
        c = chainOf('turn', 1, sg * r1, a, {'turn'});
    end
    return
end
if uk < P(1) + P(2)
    m = min(m1, max(amax - a, amin));
    isA = [1 0 1]; r = [-sg * r2, l1, sg * r1]; an = [m, 0, a + m];
    if up >= 0.5, isA = fliplr(isA); r = fliplr(r); an = fliplr(an); end
    c = chainOf('esses', isA, r, an, partsOf(isA));
    return
end
if up < 0.5                                         % turn - counter - turn
    m1 = max(min(m1, a + m2 - amin), amin);
    m2 = min(m2, max(amax - a + m1, amin));          % the last turn stays <= mainMaxDeg
    r = [sg * r1, l1, -sg * r2, l2, sg * r3]; an = [m1, 0, m2, 0, a - m1 + m2];
else                                                % counter - main - counter
    f = min(1, max(amax - a, 2 * amin) / (m1 + m2));
    m1 = m1 * f; m2 = m2 * f;
    r = [-sg * r1, l1, sg * r2, l2, -sg * r3]; an = [m1, 0, a + m1 + m2, 0, m2];
end
c = chainOf('complex', [1 0 1 0 1], r, an, partsOf([1 0 1 0 1]));
end

function p = partsOf(isA)
p = repmat({'straight'}, 1, numel(isA)); p(logical(isA)) = {'turn'};
end

function c = designHairpinFS(phi, R, w, sev)
% the turnaround (FS D 6.1 / D 7.1 hairpin; >= 9 m turning diameter,
% D 1.1.10): a counter-turn, a link, a 155-205 deg hairpin, a link, a
% counter-turn - net turn = the vertex turn phi. Always six draws.
a = abs(phi); sg = sign(phi);
U = rand(1, 6);
th = deg2rad(R.hairpinTurn(1) + U(1) * diff(R.hairpinTurn));
rh = R.hairpinR(1) + U(2) ^ R.hairpinRbias * diff(R.hairpinR);
rh = max(rh, (R.minTurnDia - w) / 2);
ex = th - a;
g1 = ex * (0.25 + 0.5 * U(3)); g2 = ex - g1;
rc = turnDiaFS(R, sev, U(4)) / 2;
c = chainOf('hairpin', [1 0 1 0 1], [-sg * rc, U(5) * R.linkMax, sg * rh, U(6) * R.linkMax, -sg * rc], [g1, 0, th, 0, g2], ...
    {'turn', 'straight', 'hairpin', 'straight', 'turn'});
end

function c = shrinkCornerFS(c, R, w)
% a corner whose tangents do not fit its edges: radii and links x 0.8, radii
% never below the band / the 9 m turning diameter, its transitions x 0.7; a
% turnaround keeps its hairpin radius (the real hairpin-radius
% distribution), only its counter-turns shrink
rmin = max((R.minTurnDia - w) / 2, R.turnDia(1) / 2);
rdec = max(6.0, (R.minTurnDia - w) / 2);
for k = 1:numel(c.r)
    if ~c.isArc(k), c.r(k) = c.r(k) * 0.8; continue, end
    if strcmp(c.part{k}, 'hairpin'), continue, end
    if strcmp(c.type, 'decreasing') && k == 2, lo = rdec; else, lo = rmin; end
    c.r(k) = sign(c.r(k)) * max(abs(c.r(k)) * 0.8, lo);
end
if strcmp(c.type, 'decreasing'), c.r(2) = sign(c.r(2)) * min(abs(c.r(2)), abs(c.r(1))); end
c.tf = c.tf * 0.7;
end

function P = expandFS(c, R)
% the corner's pieces with entry / exit transitions: an arc that starts from
% (ends into) a straight, a link or an arc of the other sign gets, on that
% side, a tail arc of radius Rt = max(tailR, 2.5 |r|) and length tailLen,
% then a spiral of length spiral |r| as nSp sub-arcs of curvature
% k (j - 0.5) / nSp; transitions taking more than spiralCap of the arc's turn
% are scaled down; the arc keeps the rest of its angle (net turn unchanged).
% Every sub-arc radius >= its base radius. P: isArc, r (radius or link
% length), ang, base (index into c)
n = numel(c.r); M = R.nSp;
isA = false(1, 0); rr = zeros(1, 0); aa = zeros(1, 0); bb = zeros(1, 0);
for k = 1:n
    if ~c.isArc(k)
        if c.r(k) > 1e-9, isA(end+1) = false; rr(end+1) = c.r(k); aa(end+1) = 0; bb(end+1) = k; end %#ok<AGROW>
        continue
    end
    r = c.r(k); ang = c.ang(k); ar = abs(r); sg = sign(r);
    sIn = k == 1 || ~c.isArc(k-1) || sign(c.r(k-1)) ~= sg;
    sOut = k == n || ~c.isArc(k+1) || sign(c.r(k+1)) ~= sg;
    ns = sIn + sOut;
    Rt = max(R.tailR, 2.5 * ar); Ls = R.spiral * ar * c.tf; Lt = R.tailLen * c.tf;
    use = ns * (Ls / (2 * ar) + Lt / Rt);
    if ns > 0, f0 = min(1, R.spiralCap * ang / use); else, f0 = 0; end
    Ls = Ls * f0; Lt = Lt * f0;
    core = ang - ns * (Ls / (2 * ar) + Lt / Rt);
    fj = ((1:M) - 0.5) / M;
    if sIn
        if Lt > 1e-9, isA(end+1) = true; rr(end+1) = sg * Rt; aa(end+1) = Lt / Rt; bb(end+1) = k; end %#ok<AGROW>
        isA = [isA, true(1, M)]; rr = [rr, r ./ fj]; aa = [aa, Ls / M * fj / ar]; bb = [bb, k * ones(1, M)]; %#ok<AGROW>
    end
    isA(end+1) = true; rr(end+1) = r; aa(end+1) = core; bb(end+1) = k; %#ok<AGROW>
    if sOut
        fr = fliplr(fj);
        isA = [isA, true(1, M)]; rr = [rr, r ./ fr]; aa = [aa, Ls / M * fr / ar]; bb = [bb, k * ones(1, M)]; %#ok<AGROW>
        if Lt > 1e-9, isA(end+1) = true; rr(end+1) = sg * Rt; aa(end+1) = Lt / Rt; bb(end+1) = k; end %#ok<AGROW>
    end
end
P = struct('isArc', isA, 'r', rr, 'ang', aa, 'base', bb);
end

function q = chainPose(P)
q = [0 0 0];
for k = 1:numel(P.r)
    if ~P.isArc(k)
        q(1:2) = q(1:2) + P.r(k) * [cos(q(3)), sin(q(3))];
    else
        r = P.r(k); th0 = q(3); th1 = th0 + sign(r) * P.ang(k);
        q(1) = q(1) + (sin(th1) - sin(th0)) * r; q(2) = q(2) - (cos(th1) - cos(th0)) * r; q(3) = th1;
    end
end
end

function [tin, tout] = tangentsFS(c, R, uin, uout)
% the chain's chord in the frame of the incoming edge, then the tangent
% lengths that put the chain between the two edge lines. A negative length
% (a chain that starts past / ends before the vertex on the edge line) is
% valid geometry for the asymmetric complexes; the straights and checkPlan decide.
q = chainPose(expandFS(c, R));
al = atan2(uin(2), uin(1));
W = [cos(al) -sin(al); sin(al) cos(al)] * q(1:2)';
t = [uin', uout'] \ W;
tin = t(1); tout = t(2);
end

function Lc = cornerLenFS(c, R)
P = expandFS(c, R);
Lc = sum(P.r(~P.isArc)) + sum(abs(P.r(P.isArc)) .* P.ang(P.isArc));
end

function [fsegs, rows, nSl] = straightFeatureFS(L, R, w, sev, nSl)
% a straight of length L: a slalom (probability slalomProb per eligible
% straight while the course has fewer than slalomMax, FS D 6.1 / D 7.1),
% else a double chicane (chicaneProb x (0.5 + severity), or always when
% L > the 80 m limit), else plain. Exactly four draws before the feature's own.
U = rand(1, 4);
mg = 2 * R.featMargin;                              % plain straight kept at each end of a feature
canSlalom = nSl < R.slalomMax && L - mg >= 4 * R.slalom(1);
canChicane = L - mg >= 40;
if canSlalom && U(1) < R.slalomProb
    kind = 'slalom';
elseif canChicane && (U(2) < R.chicaneProb * (0.5 + sev) || L > R.straightMax)
    kind = 'chicane';
elseif canSlalom && L > R.straightMax
    kind = 'slalom';
else
    fsegs = {{'straight', L}}; rows = {'straight', 1, L, R.ruleStraight, R.straightMax, NaN, NaN}; return
end
avail = L - mg;
if strcmp(kind, 'slalom')
    [ss, p, adv, rmin] = slalomSegsFS(R, avail, U(3), U(4));
    nSl = nSl + 1;
    rowM = {'slalom', numel(ss), p, R.ruleSlalom, R.slalom(2), rmin, NaN};
else
    [ss, rc, adv] = chicaneSegsFS(avail, U(3), U(4));
    rowM = {'chicane', numel(ss), 2 * rc + w, R.ruleCorner, R.minTurnDia, rc, NaN};
end
L1 = (L - adv) / 2;
if L1 > R.straightMax                               % still too long: each half gets its own feature
    [s1, r1, nSl] = straightFeatureFS(L1, R, w, sev, nSl);
    [s2, r2, nSl] = straightFeatureFS(L1, R, w, sev, nSl);
else
    s1 = {{'straight', L1}}; r1 = {'straight', 1, L1, R.ruleStraight, R.straightMax, NaN, NaN}; s2 = s1; r2 = r1;
end
fsegs = [s1, ss, s2];
rows = [r1; rowM; r2];
end

function [fsegs, p, adv, rmin] = slalomSegsFS(R, avail, u3, u4)
% cones in a straight line at spacing p in the FS band, 4 or 6 cones; the
% legacy zero-net weave (A = 1.2 m); rmin = the tightest radius of the weave
lo = R.slalom(1); hi = R.slalom(2);
p = lo + u3 * (hi - lo);
nHalf = 4 + 2 * (u4 < 0.5);
if nHalf * p > avail, nHalf = 4; end
if nHalf * p > avail, p = max(lo, avail / nHalf); end
A = 1.2; M = 6; kmax = A * (pi / p)^2; rmin = 1 / kmax;
fsegs = {};
for h = 1:nHalf
    sg = -(-1)^(h - 1);
    for j = 1:M
        kap = sg * kmax * cos(pi * (j - 0.5) / M); Lsub = p / M;
        if abs(kap) < 1e-4, fsegs{end+1} = {'straight', Lsub}; else, fsegs{end+1} = {'corner', 1 / kap, rad2deg(Lsub * abs(kap))}; end %#ok<AGROW>
    end
end
[q, ~] = simulateSegs(fsegs, [0 0 0], 10);
adv = q(1);
end

function [fsegs, r, adv] = chicaneSegsFS(avail, u3, u4)
% a double chicane (FS D 6.1 / D 7.1 'chicanes'): offset out, a short
% straight, offset back - zero net heading and offset; two more draws
r = 8 + u3 * 6; a = deg2rad(30 + u4 * 25); Lm = 6 + rand * 8; flip = rand < 0.5;
while 4 * r * sin(a) + Lm > avail && r > 6, r = r * 0.85; Lm = max(4, Lm * 0.8); end
out = [arcSeg(r, a), arcSeg(-r, a)]; back = [arcSeg(-r, a), arcSeg(r, a)];
if flip, out = [arcSeg(-r, a), arcSeg(r, a)]; back = [arcSeg(r, a), arcSeg(-r, a)]; end
fsegs = [out, {{'straight', Lm}}, back];
[q, ~] = simulateSegs(fsegs, [0 0 0], 10);
adv = q(1);
end

function Ls = runStraights(F)
% lengths of the runs of consecutive 'straight' rows (a straight split only
% by zero-length pieces is one straight)
Ls = zeros(0, 1); run = 0;
for k = 1:height(F)
    if strcmp(F.type{k}, 'straight'), run = run + F.value(k);
    elseif ~strcmp(F.type{k}, 'course'), Ls(end+1, 1) = run; run = 0; %#ok<AGROW>
    end
end
Ls(end+1, 1) = run;
end

% ======================================================================
% shared
% ======================================================================
function track = speedOf(track, event, o, ggv)
res = lap_sim(track, o.veh, ggv, 1);
v = 3.6 * (track.length - strcmp(event, 'autocross') * o.staging_m) / res.lap_time;
track.avgSpeed_kmh = v; track.topSpeed_kmh = 3.6 * res.top_speed; track.lapTime_s = res.lap_time;
end

function sg = arcSeg(rSigned, ang)
sg = {{'corner', rSigned, rad2deg(ang)}};
end

function L = segLen(sg)
if strcmpi(sg{1}, 'straight'), L = sg{2}; else, L = abs(sg{2}) * deg2rad(sg{3}); end
end

function L = segLength(fsegs)
L = sum(cellfun(@(sg) segLen(sg), fsegs));
end

function [pose, pts] = simulateSegs(fsegs, pose, dsSample)
% integrate the segments from pose; pts = points every ~dsSample m
pts = zeros(0, 2);
for k = 1:numel(fsegs)
    sg = fsegs{k};
    if strcmpi(sg{1}, 'straight')
        L = sg{2}; n = max(1, ceil(L / dsSample));
        for i = 1:n, pose(1:2) = pose(1:2) + (L / n) * [cos(pose(3)), sin(pose(3))]; pts(end+1, :) = pose(1:2); end %#ok<AGROW>
    else
        rS = sg{2}; ang = deg2rad(sg{3}); L = abs(rS) * ang; n = max(1, ceil(L / dsSample));
        k1 = 1 / rS;
        for i = 1:n
            th0 = pose(3); th1 = th0 + sign(rS) * ang / n;
            pose(1) = pose(1) + (sin(th1) - sin(th0)) / k1; pose(2) = pose(2) - (cos(th1) - cos(th0)) / k1; pose(3) = th1;
            pts(end+1, :) = pose(1:2); %#ok<AGROW>
        end
    end
end
end

function [ok, why] = checkPlan(track, w, exact)
% no self-crossing, and no two non-adjacent parts of the course closer than
% the lane width + 1 m (a course cannot overlap itself)
ok = true; why = '';
x = track.x(:); y = track.y(:); N = numel(x);
step = max(1, round(5 / mean(track.ds(1:end-1))));          % test every ~5 m
idx = 1:step:N;
P = [x(idx), y(idx)];
D = sqrt((P(:,1) - P(:,1)').^2 + (P(:,2) - P(:,2)').^2);
m = numel(idx);
near = abs((1:m)' - (1:m)) >= 6;                              % further apart than ~30 m along the course
near = near & abs((1:m)' - (1:m)) <= m - 6;                    % ... and the end meets the start by design (a loop, open or closed)
dmin = min(D(near));                                          % D(near) is a vector
if ~isempty(dmin) && dmin < w + 1.0, ok = false; why = sprintf('course passes %.1f m from itself', dmin); end
if track.closed && exact && track.closure_gap_m > 0.5, ok = false; why = sprintf('closure gap %.2f m', track.closure_gap_m); end
end

% ======================================================================
% FSAE-legacy (16 Oct 2026 generator, unchanged)
% ======================================================================
function track = generateLegacy(event, opts)
% the 16 Oct 2026 generateRuleTrack body: FSAE D.11.1.1 / D.12.2.2 bands,
% severity bisected so THIS car's average speed lands in 40-48 / 48-57 km/h
R = ruleBands(event);
o = struct('seed', [], 'ds_mesh', 1.0, 'transition_m', 0, 'width_m', R.widthMin, 'targetLength_m', R.targetLength, ...
    'maxTries', 12, 'veh', [], 'ggv', [], 'staging_m', 0.30, 'progress', @(m) [], 'noCheck', false, 'severity', 0.6, 'calibrate', true);
fn = fieldnames(opts); for k = 1:numel(fn), o.(fn{k}) = opts.(fn{k}); end
if isempty(o.seed), o.seed = randi(2^31 - 1); end
rngSaved = rng; cleanup = onCleanup(@() rng(rngSaved));
seed = o.seed;
for attempt = 1:o.maxTries
    rng(seed, 'twister');
    [segs, F, ok, why, poseEnd] = drawCourse(event, R, o);
    if o.noCheck && ~ok, ok = true; end
    if ok
        if strcmp(event, 'autocross')
            track = build_track([{{'straight', o.staging_m}}, segs], o.ds_mesh, false, o.transition_m);
            track.timing_start_s = o.staging_m;
            for k = 1:size(F, 1), F{k, 2} = F{k, 2} + o.staging_m; F{k, 3} = F{k, 3} + o.staging_m; end
        else
            track = build_track(segs, o.ds_mesh, true, o.transition_m);
        end
        [ok, why] = checkPlan(track, o.width_m, o.transition_m == 0);
        Lc = track.length - strcmp(event, 'autocross') * o.staging_m;
        if ok && abs(Lc / o.targetLength_m - 1) > 0.3, ok = false; why = sprintf('course %.0f m is outside 30 %% of the %.0f m target', Lc, o.targetLength_m); end
        if o.noCheck, track.check = why; ok = true; end
    end
    if ok && ~isempty(o.veh)
        ggv = o.ggv; if isempty(ggv), ggv = build_ggv(o.veh, 0:1:45); end
        [track, v, res] = speedOfLegacy(track, event, o, ggv); %#ok<ASGLU>
        if o.calibrate && (v < R.avgSpeed(1) || v > R.avgSpeed(2))
            % the same seed (same skeleton) at the severity that puts this car
            % in the band: bisection on the severity
            lo = 0; hi = 1; centre = mean(R.avgSpeed); half = diff(R.avgSpeed) / 2; best = []; bestV = NaN; bestF = []; bestSev = o.severity;
            for it = 1:8
                if v > centre, lo = o.severity; else, hi = o.severity; end
                o.severity = (lo + hi) / 2;
                rng(seed, 'twister');
                [segs, F2, ok2] = drawCourse(event, R, o);
                if ~ok2, continue, end
                if strcmp(event, 'autocross')
                    tr2 = build_track([{{'straight', o.staging_m}}, segs], o.ds_mesh, false, o.transition_m); tr2.timing_start_s = o.staging_m;
                    for k = 1:size(F2, 1), F2{k, 2} = F2{k, 2} + o.staging_m; F2{k, 3} = F2{k, 3} + o.staging_m; end
                else
                    tr2 = build_track(segs, o.ds_mesh, true, o.transition_m);
                end
                if ~checkPlan(tr2, o.width_m, o.transition_m == 0), continue, end
                [tr2, v, res] = speedOfLegacy(tr2, event, o, ggv); %#ok<ASGLU>
                if v >= R.avgSpeed(1) && v <= R.avgSpeed(2) && (isempty(best) || abs(v - centre) < abs(bestV - centre))
                    best = tr2; bestV = v; bestF = F2; bestSev = o.severity;
                end
                if ~isempty(best) && abs(bestV - centre) <= 0.4 * half, break, end     % near the middle of the band: good enough
            end
            if ~isempty(best), track = best; v = bestV; F = bestF; o.severity = bestSev; end
        end
        if v < R.avgSpeed(1) || v > R.avgSpeed(2), ok = false; why = sprintf('average speed %.1f km/h outside %g-%g at severity %.2f', v, R.avgSpeed, o.severity); end
    end
    if ok, break, end
    o.progress(sprintf('seed %d rejected (%s), re-rolling', seed, why));
    seed = seed + 7919;
end
if ~ok, error('generateRuleTrack:noCourse', 'No rule-compliant %s course in %d tries from seed %d (last: %s).', event, o.maxTries, o.seed, why); end
o.seedUsed = seed;
o.ruleset = 'FSAE-legacy';
track.poseEnd = poseEnd;
track.event = event; track.width = o.width_m; track.gen = o; track.rules_bands = R;
% ---- the rule table (every feature against its limit)
L = track.length - strcmp(event, 'autocross') * o.staging_m;
for k = 1:size(F, 1)
    v = F{k, 4};
    switch F{k, 1}
        case 'straight',  F{k, 7} = v <= F{k, 6} + 1e-9;
        case 'turn',      F{k, 7} = v >= R.turnDia(1) - 1e-9 && v <= R.turnDia(2) + 1e-9;
        case 'hairpin',   F{k, 7} = v >= R.hairpinOdMin - 1e-9;
        case 'slalom',    F{k, 7} = v >= R.slalom(1) - 1e-9 && v <= R.slalom(2) + 1e-9;
        otherwise,        F{k, 7} = true;
    end
end
F(end+1, :) = {'course', 0, L, L, R.ruleLength, o.targetLength_m, abs(L / o.targetLength_m - 1) <= 0.3};
F = cell2table(F, 'VariableNames', {'type', 's0', 's1', 'value', 'rule', 'limit', 'pass'});
track.features = F;
track.rules = struct('allPass', all(F.pass), 'failing', F(~F.pass, :), 'nFeatures', height(F) - 1);
end

function [track, v, res] = speedOfLegacy(track, event, o, ggv)
res = lap_sim(track, o.veh, ggv, 1);
v = 3.6 * (track.length - strcmp(event, 'autocross') * o.staging_m) / res.lap_time;
track.avgSpeed_kmh = v; track.topSpeed_kmh = 3.6 * res.top_speed; track.lapTime_s = res.lap_time;
end

function R = ruleBands(event)
switch event
    case 'autocross'
        R = struct('straightHairpinMax', 60, 'straightWideMax', 45, 'turnDia', [23 45], 'hairpinOdMin', 9, 'slalom', [7.62 12.19], ...
            'widthMin', 3.5, 'targetLength', 800, 'avgSpeed', [40 48], 'ruleStraight', 'D.11.1.1.a/b', 'ruleTurn', 'D.11.1.1.c', ...
            'ruleHairpin', 'D.11.1.1.d', 'ruleSlalom', 'D.11.1.1.e', 'ruleMisc', 'D.11.1.1.f', 'ruleWidth', 'D.11.1.1.g', 'ruleLength', 'D.11.1.1.h');
    case 'endurance'
        R = struct('straightHairpinMax', 77, 'straightWideMax', 61, 'turnDia', [30 54], 'hairpinOdMin', 9, 'slalom', [9 15], ...
            'widthMin', 4.5, 'targetLength', 1000, 'avgSpeed', [48 57], 'ruleStraight', 'D.12.2.2.a/b', 'ruleTurn', 'D.12.2.2.c', ...
            'ruleHairpin', 'D.12.2.2.d', 'ruleSlalom', 'D.12.2.2.e', 'ruleMisc', 'D.12.2.2.f', 'ruleWidth', 'D.12.2.2.g', 'ruleLength', 'D.12.2.1 (22 km total, ~1 km laps)');
end
R.ruleset = 'FSAE-legacy';
end

function [segs, F, ok, why, pose] = drawCourse(event, R, o)
% The course is a rounded polygon: a random star-shaped loop of 9-12
% vertices, every vertex turned into a hairpin, a constant-radius turn or
% a decreasing-radius turn inside its rule band (the arc chain's tangent
% lengths are solved so the arcs join the polygon's edges exactly), every
% edge a straight that carries a slalom or a double chicane when the rule
% limit on straights asks for it (zero-net features, so the loop still
% closes exactly). A star-shaped polygon cannot cross itself, so the course
% cannot either; checkPlan verifies the lane clearance afterwards. The
% polygon is scaled twice to hit the target length. Autocross: the loop is
% opened at the start of its longest straight and run once from a standing
% start; Endurance: the closed loop.
w = o.width_m; Ltarget = o.targetLength_m; closed = strcmp(event, 'endurance');
sev = min(max(getfield_or(o, 'severity', 0.6), 0), 1);
ok = false; why = 'no skeleton'; segs = {}; F = cell(0, 7); pose = [0 0 0];
for attempt = 1:30
    n = 9 + randi(4) + round(3 * sev);
    R0 = Ltarget / (2 * pi) * 1.05;
    th = sort(mod((0:n-1) * 2*pi/n + 0.5 * (2*pi/n) * (rand(1, n) - 0.5), 2*pi));
    rad = R0 * (1 + (0.3 + 0.35 * sev) * (2 * rand(1, n) - 1));
    V = [rad .* cos(th); rad .* sin(th)]';                     % n x 2, CCW
    good = false; phi = 0;
    % two scaling passes to meet the target length
    for pass = 1:2
        E = circshift(V, -1) - V; L = hypot(E(:, 1), E(:, 2)); u = E ./ L;
        phi = zeros(n, 1);
        for i = 1:n, a = u(mod(i-2, n) + 1, :); b = u(i, :); phi(i) = atan2(a(1)*b(2) - a(2)*b(1), a*b'); end   % turn at vertex i (into edge i)
        if any(abs(phi) > deg2rad(140)) || any(abs(phi) < deg2rad(12)), good = false; break, end
        % corner designs
        corners = cell(n, 1); tin = zeros(n, 1); tout = zeros(n, 1); good = true;
        for i = 1:n
            corners{i} = designCorner(phi(i), R, w, sev);
            [tin(i), tout(i)] = tangents(corners{i}, u(mod(i-2, n) + 1, :), u(i, :));
        end
        % straights: edge i runs from corner i's exit to corner i+1's entry
        S = L - tout - tin([2:n, 1]);
        shrink = 0;
        while any(S < 8) && shrink < 6
            shrink = shrink + 1;
            for i = find(S < 8)'
                for k = [i, mod(i, n) + 1]
                    corners{k} = shrinkCorner(corners{k}, R, w);
                    [tin(k), tout(k)] = tangents(corners{k}, u(mod(k-2, n) + 1, :), u(k, :));
                end
            end
            S = L - tout - tin([2:n, 1]);
        end
        if any(S < 8), good = false; end
        if ~good, break, end
        Lc = sum(S) + sum(cellfun(@(c) sum(abs(c.r) .* c.ang), corners));
        if pass == 1, V = V * (Ltarget / Lc); end
    end
    if ~good, continue, end
    % ---- assemble, starting with edge 1's straight; autocross starts on the longest straight
    order = 1:n;
    if ~closed, [~, i0] = max(S); order = [i0:n, 1:i0-1]; end
    segs = {}; F = cell(0, 7); s = 0;
    for q = 1:n
        i = order(q); nextC = mod(i, n) + 1;
        [fsegs, rows] = straightFeature(S(i), R, w, sev);
        rows = rowsWithS(rows, fsegs, s); segs = [segs, fsegs]; F = [F; rows]; s = s + segLength(fsegs); %#ok<AGROW>
        c = corners{nextC};
        for k = 1:numel(c.r)
            sg = arcSeg(c.r(k), c.ang(k)); rows = {c.type, s, s + abs(c.r(k)) * c.ang(k), c.value(k), c.rule, c.limit, true};
            segs = [segs, sg]; F = [F; rows]; s = s + abs(c.r(k)) * c.ang(k); %#ok<AGROW>
        end
    end
    [pose, ~] = simulateSegs(segs, [0 0 0], 5);
    ok = true; why = '';
    break
end
if ~ok, return, end
nF = size(F, 1);
for k = 1:nF
    if strcmp(F{k, 1}, 'straight')
        before = strcmp(F{mod(k-2, nF) + 1, 1}, 'hairpin'); after = strcmp(F{mod(k, nF) + 1, 1}, 'hairpin');
        F{k, 6} = R.straightHairpinMax * (before && after) + R.straightWideMax * ~(before && after);
    end
end
end

function c = designCorner(phi, R, w, sev)
% the turn at a vertex: angle phi (signed), as one of the rule's features;
% severity moves vertices into hairpins, turns towards the small end of the
% diameter band and more of them into decreasing-radius turns
a = abs(phi); sg = sign(phi);
if a > deg2rad(120 - 55 * sev)
    rc = max(4.5, (R.hairpinOdMin - w) / 2 + 0.75) + rand * 2.0;
    c = struct('type', 'hairpin', 'r', sg * rc, 'ang', a, 'value', 2 * rc + w, 'rule', R.ruleHairpin, 'limit', NaN);
elseif rand < 0.15 + 0.25 * sev && a > deg2rad(50)
    D = R.turnDia(1) + rand^(1 + 3 * sev) * diff(R.turnDia); r1 = D / 2; r2 = max(0.55 * r1, 6);
    a1 = a * (0.4 + 0.2 * rand); a2 = a - a1;
    c = struct('type', 'decreasing', 'r', sg * [r1 r2], 'ang', [a1 a2], 'value', 2 * [r1 r2], 'rule', R.ruleMisc, 'limit', NaN);
else
    D = R.turnDia(1) + rand^(1 + 3 * sev) * diff(R.turnDia); r = D / 2;
    c = struct('type', 'turn', 'r', sg * r, 'ang', a, 'value', D, 'rule', R.ruleTurn, 'limit', R.turnDia(2));
end
end

function c = shrinkCorner(c, R, w)
% a corner whose tangents do not fit its edges: smaller radii, inside the band
switch c.type
    case 'hairpin',    rmin = max(4.5, (R.hairpinOdMin - w) / 2 + 0.75);
    otherwise,         rmin = R.turnDia(1) / 2;
end
c.r = sign(c.r) .* max(abs(c.r) * 0.8, rmin);
if strcmp(c.type, 'decreasing'), c.r(2) = sign(c.r(2)) * max(abs(c.r(2)), 6) ; c.r(2) = sign(c.r(2)) * min(abs(c.r(2)), abs(c.r(1))); end
c.value = 2 * abs(c.r) + strcmp(c.type, 'hairpin') * w;
end

function [tin, tout] = tangents(c, uin, uout)
% chord of the arc chain in the frame of the incoming edge, then the
% tangent lengths that put the chain between the two edge lines
q = [0 0 0];
for k = 1:numel(c.r)
    k1 = 1 / c.r(k); th0 = q(3); th1 = th0 + sign(c.r(k)) * c.ang(k);
    q(1) = q(1) + (sin(th1) - sin(th0)) / k1; q(2) = q(2) - (cos(th1) - cos(th0)) / k1; q(3) = th1;
end
al = atan2(uin(2), uin(1));
W = [cos(al) -sin(al); sin(al) cos(al)] * q(1:2)';
t = [uin', uout'] \ W;
tin = t(1); tout = t(2);
if tin < 0 || tout < 0, tin = 1e9; tout = 1e9; end            % geometry impossible: forces a shrink / re-roll
end

function rows = rowsWithS(rows, fsegs, s0)
% fill the s-ranges of the rows from the segment lengths: rows map 1:1 onto
% segments except a slalom row (many sub-arcs) and straight rows that were
% split around a slalom - so walk the segments by the rows' own lengths
L = cellfun(@(sg) segLen(sg), fsegs);
cs = [0, cumsum(L)];
k = 1;
for i = 1:size(rows, 1)
    switch rows{i, 1}
        case {'slalom', 'chicane'}
            nsub = rows{i, 3};                                % number of sub-segments stored temporarily
            rows{i, 2} = s0 + cs(k); k = k + nsub; rows{i, 3} = s0 + cs(k);
        otherwise
            rows{i, 2} = s0 + cs(k); rows{i, 3} = s0 + cs(k + 1); k = k + 1;
    end
end
end


function [fsegs, rows] = straightFeature(L, R, w, sev)
% a straight longer than the rule allows - or, with severity, longer than
% a fraction of that - carries a slalom or a double chicane; the plain
% straights around it are shortened so the feature still ADVANCES exactly L
if nargin < 4, sev = 0; end
lim = R.straightWideMax;
thr = lim * (1 - 0.8 * sev);
if L <= thr || (L <= lim && rand > 0.5 + 0.5 * sev), fsegs = {{'straight', L}}; rows = {'straight', 0, 0, L, R.ruleStraight, lim, true}; return, end
avail = L - 16;                                               % >= 8 m of plain straight at each end
if rand < 0.3 && avail >= 40
    [ss, rowsM, adv] = chicaneSegs(R, avail);
else
    [ss, p, adv] = slalomSegs(R, avail, sev); rowsM = {'slalom', 0, numel(ss), p, R.ruleSlalom, R.slalom(2), true};
end
L1 = (L - adv) / 2;
if L1 < 5, fsegs = {{'straight', L}}; rows = {'straight', 0, 0, L, R.ruleStraight, lim, true}; return, end   % cannot fit: the rule table flags it
[s1, r1] = straightFeature(L1, R, w, 0);
fsegs = [s1, ss, s1];
rows = [r1; rowsM; r1];
end

function [fsegs, rows, adv] = chicaneSegs(R, avail)
% a double chicane (D.11.1.1.f / D.12.2.2.f): offset out, a short straight,
% offset back - zero net heading and offset, so it sits in a straight like
% a slalom does. Each offset = two opposite arcs of radius r through angle a.
if nargin < 2, avail = inf; end
r = 8 + rand * 6; a = deg2rad(30 + rand * 25); Lm = 6 + rand * 8;
while 4 * r * sin(a) + Lm > avail && r > 6, r = r * 0.85; Lm = max(4, Lm * 0.8); end
out = [arcSeg(r, a), arcSeg(-r, a)]; back = [arcSeg(-r, a), arcSeg(r, a)];
if rand < 0.5, out = [arcSeg(-r, a), arcSeg(r, a)]; back = [arcSeg(r, a), arcSeg(-r, a)]; end
fsegs = [out, {{'straight', Lm}}, back];
rows = {'chicane', 0, numel(fsegs), 2 * r, R.ruleMisc, NaN, true};
[q, ~] = simulateSegs(fsegs, [0 0 0], 10);
adv = q(1);
end

function [fsegs, p, adv] = slalomSegs(R, avail, sev)
% cones in a straight line at the rule spacing p (D.11.1.1.e / D.12.2.2.e).
% The car's path is y = A (cos(pi s / p) - 1): it leaves the straight with
% heading 0, weaves +-A about a cone line offset A to one side, and after an
% EVEN number of half-waves (= number of cones, 4 or 6) is back on the
% straight with heading 0 - a zero-net feature, exactly (the heading sum of
% the midpoint curvatures over a half-wave is zero by symmetry, the lateral
% offset over a full wave by antisymmetry). A = 1.2 m (half a car + cone
% clearance); adv = the net advance along the straight (shorter than the
% path length).
if nargin < 2, avail = inf; end
if nargin < 3, sev = 0.5; end
p = R.slalom(1) + rand^(1 + sev) * diff(R.slalom);
nHalf = 4 + 2 * (rand < 0.3 + 0.6 * sev);
if nHalf * p > avail, nHalf = 4; end
if nHalf * p > avail, p = max(R.slalom(1), avail / nHalf); end            % shortest slalom the rule allows
A = 1.2; M = 6; kmax = A * (pi / p)^2;
fsegs = {};
for h = 1:nHalf
    sg = -(-1)^(h - 1);
    for j = 1:M
        kap = sg * kmax * cos(pi * (j - 0.5) / M); Lsub = p / M;
        if abs(kap) < 1e-4, fsegs{end+1} = {'straight', Lsub}; else, fsegs{end+1} = {'corner', 1 / kap, rad2deg(Lsub * abs(kap))}; end %#ok<AGROW>
    end
end
[q, ~] = simulateSegs(fsegs, [0 0 0], 10);
adv = q(1);
end
