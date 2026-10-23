function track = generateRuleTrack(event, opts)
%GENERATERULETRACK A random Autocross / Endurance course built from the
% FEATURES the rules specify, each inside its rule band (16 Oct 2026):
%   D.11.1.1 (Autocross): straights <= 60 m with hairpins at both ends,
%     <= 45 m with wide turns on the ends; constant turns 23-45 m diameter;
%     hairpins >= 9 m outside diameter; slaloms = cones in a straight line
%     at 7.62-12.19 m; chicanes, multiple turns, decreasing-radius turns;
%     track width >= 3.5 m; ~0.80 km per run; average speed 40-48 km/h
%   D.12.2.2 (Endurance): straights <= 77 / 61 m; constant turns 30-54 m
%     diameter; hairpins >= 9 m OD; slaloms at 9-15 m; width >= 4.5 m;
%     average speed 48-57 km/h, top speed ~105 km/h; ~22 km total (D.12.2.1)
% The earlier generate_procedural_track.m is a smooth jittered spline inside
% the envelope; this one draws the course the way a course designer does -
% feature by feature with the rule limits on every one - so a set of seeds
% is a sample of the courses a team may meet (sweep/monteCarloTracks.m).
%
%   track = generateRuleTrack('autocross')            (random seed)
%   track = generateRuleTrack('endurance', opts)
%     opts.seed            integer (default random; stored in track.gen.seed)
%     opts.ds_mesh         node spacing, m (default 1.0)
%     opts.transition_m    corner-entry/exit curvature ramp (default 0 =
%                          exact arcs; the illustrative tracks use 3)
%     opts.width_m         lane width (default the rule minimum)
%     opts.targetLength_m  (default 800 autocross, 1000 endurance)
%     opts.severity        0..1 (default 0.6): how much of the course is slow
%                          features - the hairpin share, the slalom / chicane
%                          insertion threshold on straights, the bias of the
%                          constant-turn diameters towards the small end of
%                          the band; 0 is a flowing course, 1 a cone-heavy one
%     opts.veh, opts.ggv   when given, the severity is calibrated per seed
%                          (opts.calibrate, default true) so that THIS car's
%                          average speed lands inside the rule's band - the
%                          band is what the course designers aim at for a
%                          typical car; seeds that cannot be brought into the
%                          band are re-rolled (opts.maxTries). The achieved
%                          speed is in track.avgSpeed_kmh, the severity in
%                          track.gen.severity
%     opts.maxTries        re-rolls on self-intersection / closure failure
%   track: the build_track schema (s, kappa, ds, closed, length, x, y,
%     heading, width, timing_start_s for the standing start) plus
%     .event, .gen (resolved options + seed), .features (table: one row per
%     feature with its type, s-range, parameter, rule, limit, pass),
%     .rules (allPass, the failing rows), .closure_gap_m (closed tracks)
% Autocross is an OPEN course (standing start, D.11.2.3; the lap sim times
% from the staging line); Endurance is a CLOSED loop (flying laps), closed
% with a Dubins arc-straight-arc path at a rule-band constant-turn radius.
if nargin < 2 || isempty(opts), opts = struct(); end
event = validatestring(event, {'autocross', 'endurance'});
R = ruleBands(event);
o = struct('seed', [], 'ds_mesh', 1.0, 'transition_m', 0, 'width_m', R.widthMin, 'targetLength_m', R.targetLength, ...
    'maxTries', 12, 'veh', [], 'ggv', [], 'staging_m', 0.30, 'progress', @(m) [], 'noCheck', false, 'severity', 0.6, 'calibrate', true);
fn = fieldnames(opts); for k = 1:numel(fn), o.(fn{k}) = opts.(fn{k}); end
if isempty(o.seed), o.seed = randi(2^31 - 1); end
rngSaved = rng; cleanup = onCleanup(@() rng(rngSaved)); %#ok<NASGU>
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
        [track, v, res] = speedOf(track, event, o, ggv);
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
                [tr2, v, res] = speedOf(tr2, event, o, ggv);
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

% ======================================================================
function [track, v, res] = speedOf(track, event, o, ggv)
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

function sg = arcSeg(rSigned, ang)
sg = {{'corner', rSigned, rad2deg(ang)}};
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
dmin = min(D(near), [], 'all');
if ~isempty(dmin) && dmin < w + 1.0, ok = false; why = sprintf('course passes %.1f m from itself', dmin); end
if track.closed && exact && track.closure_gap_m > 0.5, ok = false; why = sprintf('closure gap %.2f m', track.closure_gap_m); end
end

