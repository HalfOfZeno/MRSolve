function [hp, info] = slideFrontLegs(hp, V, opts)
%SLIDEFRONTLEGS Move the front wishbones' FRONT inboard pivots (FUFAI, FLFAI) ALONG THEIR OWN HINGE AXES onto one shared
% post - the rack post when the tab window allows it (4 Nov 2026, MR005-F, team: "movement along axes to shorten tubes").
%
% Theory: a wishbone's kinematics depend only on its hinge axis (the line through its two inboard pivots - axisPoint /
% axisDir in the corner struct). Sliding a pivot along that line leaves camber gain, roll centre, anti-dive, bump steer and
% every other kinematic quantity EXACTLY unchanged; it changes only the leg spread (and with it the pickup loads, ~ 1 /
% spread) and where the pivot lands on the frame. So the frame can be shortened for free: design A had three front-bay
% posts (FLFAI X -198, FUFAI X -61, rack X -305); landing both front legs on the rack's X leaves one.
%
%   [hp, info] = slideFrontLegs(hp, V)          hp: front corner (hpFront), V: CAD variables (struct or file)
%   opts.tab     tab window [lo hi] mm, hole centre to tube surface (default [17.1 23]: Aurora MM-5 hardware window narrowed
%                by the ISO 13920 class B +-2 mm build tolerance, carMR004)
%   opts.minSep  front-to-rear leg separation in X, mm (default 50, evaluateCornerR's leg-separation constraint)
%   opts.zClear  pivot centre to the FBHS rail centreline, mm (default r + 10: the tab must clear the rail's weld)
% info: Xc, the old / new pivots, tabs, number of posts, slide distances, feasible flag.
if nargin < 3, opts = struct(); end
if ischar(V) || isstring(V), V = readVars(V); end
tab = getfield_or(opts, 'tab', [17.1 23]); minSep = getfield_or(opts, 'minSep', 50);
r = getfield_or(V, 'TUBE_OD', 25.4) / 2; zc = getfield_or(opts, 'zClear', r + 10);
bx = V.BH_X; fx = V.FH_X; t = @(x) (x - bx) / (fx - bx);
yRail = @(x) V.BH_Y + (V.FH_Y - V.BH_Y) * t(x);
zLo = @(x) V.BH_Z0 + (getfield_or(V, 'FH_BASE_Z', V.SIS_LO_Z) - V.BH_Z0) * t(x);
zHi = @(x) V.BH_Z1 + (getfield_or(V, 'FUP_Z', 412) - V.BH_Z1) * t(x);
rackX = getfield_or(V, 'RACK_LAT_X', NaN);
w = {'upper', 'lower'}; P0 = zeros(2, 3); front = zeros(1, 2); rearX = zeros(1, 2);
for k = 1:2
    lp = hp.(w{k}).legPoints; [~, front(k)] = min(lp(:, 1)); P0(k, :) = lp(front(k), :); rearX(k) = max(lp(:, 1));
end
xs = (ceil(bx + r + 15):1:floor(min(rearX) - minSep))';
best = []; bs = inf;
for i = 1:numel(xs)
    x = xs(i); ok = true; P = zeros(2, 3); tb = zeros(1, 2);
    for k = 1:2
        d = hp.(w{k}).axisDir; s = (x - P0(k, 1)) / d(1); P(k, :) = P0(k, :) + s * d;
        tb(k) = abs(P(k, 2)) - yRail(x) - r;
        ok = ok && tb(k) >= tab(1) - 1e-9 && tb(k) <= tab(2) + 1e-9 && P(k, 3) >= zLo(x) + zc && P(k, 3) <= zHi(x) - zc;
    end
    if ~ok, continue, end
    posts = 2 - (abs(x - rackX) <= 0.5);                 % sharing the rack post leaves one post
    sc = 1e6 * posts + sum(abs(P(:, 1) - P0(:, 1)));      % then the smallest slide (pickup loads stay closest to the solve)
    if sc < bs, bs = sc; best = struct('x', x, 'P', P, 'tab', tb, 'posts', posts); end
end
% also try the rack X exactly (the 1 mm grid may straddle it)
info = struct('feasible', ~isempty(best), 'P0', P0, 'rackX', rackX);
if isfinite(rackX)
    x = rackX; ok = true; P = zeros(2, 3); tb = zeros(1, 2);
    for k = 1:2
        d = hp.(w{k}).axisDir; s = (x - P0(k, 1)) / d(1); P(k, :) = P0(k, :) + s * d; tb(k) = abs(P(k, 2)) - yRail(x) - r;
        ok = ok && tb(k) >= tab(1) && tb(k) <= tab(2) && P(k, 3) >= zLo(x) + zc && P(k, 3) <= zHi(x) - zc && x <= min(rearX) - minSep;
    end
    info.rackTabs = tb; info.rackOk = ok;
    if ok, best = struct('x', x, 'P', P, 'tab', tb, 'posts', 1); info.feasible = true; end
end
if isempty(best), info.Xc = NaN; return, end
for k = 1:2, hp.(w{k}).legPoints(front(k), :) = best.P(k, :); hp.(w{k}).legSpread = norm(diff(hp.(w{k}).legPoints)); end
info.Xc = best.x; info.P = best.P; info.tab = best.tab; info.posts = best.posts; info.slide = vecnorm(best.P - P0, 2, 2)';
end

function V = readVars(file)
L = splitlines(fileread(file)); V = struct();
for i = 1:numel(L)
    tk = regexp(L{i}, '^"([A-Za-z0-9_]+)"\s*=\s*([-0-9.eE+]+)', 'tokens', 'once');
    if ~isempty(tk), V.(tk{1}) = str2double(tk{2}); end
end
end
