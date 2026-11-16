function C = cockpitTemplates(S, obstacles, opts)
%COCKPITTEMPLATES Cockpit-opening and internal-cross-section template checks on the frame stations (chassis/frameStations.m),
% 3 Nov 2026. DEFAULT (MR005, 4 Nov 2026) = Formula Student Rules 2027 V1.0 T 4.1 / T 4.2, Figure 11 (read off the FS PDF):
%   FS T 4.1.1 opening: the SAME outline as below (600 long; 400 wide at the front, +75 per side to 550 at 500 mm, 100 x 100
%         chamfers to 350 at the rear; steering may pass a 100 x 50 mm centre slot at the front), but held horizontally it
%         must pass "to below the upper side impact member" -> template plane at the USIS BOTTOM surface (zU - r).
%   FS T 4.2.1 internal: 350 x 350, 50 x 50 corner chamfers, max thickness 7 mm, PLUS R50 semicircular notches at the top
%         and bottom centre; only PARTS OF THE STEERING SYSTEM may pass the 50 mm centre band (obstacles(k).steering = true);
%         swept from the cockpit opening to 100 mm behind the face of the rearmost pedal (inoperative, pedals frontmost).
%   opts.ruleset 'FSAE2027' restores the FSAE 2027 checks below.
% FSAE 2027 template dimensions from the rules figures (T.1.1, T.1.2, supplied by the team):
%   T.1.1 opening (plan view, held horizontally, lowered until 25 mm below the lowest point of the top of the Side Impact
%         Structure, T.1.1.2.a): 600 mm long; 400 mm wide at the front, 550 mm at 500 mm from the front, then 100 x 100 mm
%         chamfers to 350 mm at the rear end; fore/aft translation allowed (T.1.1.3); steering column through the front slot.
%   T.1.2 internal cross-section (front view, held vertically): 350 x 350 mm, 50 x 50 mm corner chamfers; swept from the rear
%         of the steering column to 100 mm behind the face of the rearmost pedal (T.1.2.2), may move vertically (T.1.2.2.c);
%         components may pass through the 50 mm centre band (T.1.2.3.f).
%
%   C = cockpitTemplates(S)                  frame structure only
%   C = cockpitTemplates(S, obstacles)       + extra items in the cockpit: struct array with fields p1, p2 (segment ends,
%                                            mm) and r (radius, mm), e.g. dampers, rockers, pushrods; optional
%                                            logical field steering (FS: only steering parts may use the centre band)
%   opts.ruleset  'FS2027' (default; or S.ruleset) | 'FSAE2027'
%   C.t11margin   min over the template of (inner half-width of the upper SIS - template half-width), mm, best placement
%   C.t11length   room along X for the 600 mm template between the FH rear face and the MH front face, mm (>= 0)
%   C.t12margin   min over the sweep of the vertical room left for the 350 mm template, mm (>= 0 passes)
%   C.t12worstX   where that minimum is;  C.yMreq  Main-Hoop half-width at the USIS that T.1.1 needs (for frameStations)
if nargin < 2 || isempty(obstacles), obstacles = struct('p1', {}, 'p2', {}, 'r', {}); end
if nargin < 3 || isempty(opts), opts = struct(); end
rs = upper(getfield_or(opts, 'ruleset', getfield_or(S, 'ruleset', 'FS2027'))); isFS = ~strcmp(rs, 'FSAE2027'); C.ruleset = rs;
r = S.tubeR;
% ---- FS T 4.1.1 / T.1.1 --------------------------------------------------------------------------------------------------------
zU = getfield_or(opts, 'usisZ', S.usisZ);                        % USIS centreline (lowest), mm
if isFS, zT = zU - r;                                            % template plane: below the USIS, FS T 4.1.1
else, zT = zU + r - 25; end                                      % template plane, T.1.1.2.a
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
XF = S.fh.x; XM = mhx(zU);                                       % USIS ends (FH node, MH node)
yF = S.fh.y; yM = S.mh.y;
xFront0 = XF + r; xRearMax = mhx(zT) - r;                        % the template lives between the FH rear face and MH front face
C.t11length = (xRearMax - xFront0) - 600;
w = @(s) (s <= 500) .* (400 + 150 * s / 500) + (s > 500) .* (550 - 200 * (s - 500) / 100);
s = 0:5:600;
yRail = @(x) yF + (x - XF) / (XM - XF) * (yM - yF);
best = -inf;
for xr = linspace(max(xFront0 + 600, xRearMax - 400), xRearMax, 41)          % rear end positions (rails widen rearward)
    x = xr - 600 + s; m = min(yRail(x) - r - w(s) / 2); best = max(best, m);
end
C.t11margin = best; C.t11plane = zT;
% Main Hoop half-width (at the USIS) that the template needs, template rear at the MH front face
x = xRearMax - 600 + s; f = (x - XF) / (XM - XF);
tw = getfield_or(opts, 't11half', buildTolerance().t11half);   % build tolerance per side (ISO 13920 class B: +-3 on ~600 -> 1.5)
C.yMreq = max((w(s) / 2 + tw + r - yF .* (1 - f)) ./ f);
% ---- FS T 4.2.1 / T.1.2 --------------------------------------------------------------------------------------------------------
xs = mean([S.sw.top(1), S.sw.bot(1)]);                           % rear of the steering column = the wheel hub
xe = S.driver.toe(1) + 100;                                      % 100 mm behind the pedal face (Percy toe on the pedal)
X = xe:5:xs; lo = -inf(size(X)); hi = inf(size(X));              % template bottom: lo <= z0 <= hi (z0 + 350 = top)
% full-width laterals (bottom obstacles): FH base, FH lower-pickup node lateral (worst case Z 200), FH-brace laterals none
lat = [S.fh.x, S.fh.baseZ; S.fh.x, getfield_or(opts, 'fhLowerNodeZ', 200)];
for k = 1:size(lat, 1)
    in = abs(X - lat(k, 1)) <= r + 3.5; lo(in) = max(lo(in), lat(k, 2) + r);
end
% floor: the template cannot go below the lowest structural surface between the side rails
lo = max(lo, S.sisLoZ + r);
% Front Hoop opening (top tube + R bends): highest template top that fits the inner profile
in = abs(X - S.fh.x) <= r + 3.5; hi(in) = min(hi(in), fhTop(S, r) - 350);
% Front Hoop braces: bulkhead top corner -> FH brace node (inside |Y| < 175 near the hoop)
yb = @(t) S.bh.y + t * (fhY(S, S.fh.braceZ) - S.bh.y); zb = @(t) S.bh.z1 + t * (S.fh.braceZ - S.bh.z1);
t = (X - S.bh.x) / (S.fh.x - S.bh.x); ok = t >= 0 & t <= 1;
hi(ok) = min(hi(ok), topUnder(yb(t(ok)), zb(t(ok)), r) - 350);
% extra obstacles (dampers, rockers, pushrods): sampled along each segment
for k = 1:numel(obstacles)
    P = obstacles(k).p1 + linspace(0, 1, 40)' * (obstacles(k).p2 - obstacles(k).p1); ro = obstacles(k).r;
    for q = 1:size(P, 1)
        band = abs(P(q, 2)) - ro <= 25 && (~isFS || getfield_or(obstacles(k), 'steering', false));   % FS: steering parts only
        if band || abs(P(q, 2)) - ro >= 175, continue; end                         % centre band / outside the template
        j = abs(X - P(q, 1)) <= ro + 3.5; if ~any(j), continue; end
        mid = (max(lo(j)) + min(hi(j)) + 350) / 2;                                  % below or above the template window
        if isFS                                                                     % R50 notches + chamfers, FS Figure 11
            dz = edgeDepthFS(abs(P(q, 2)) - ro, abs(P(q, 2)) + ro);
            if P(q, 3) < mid, lo(j) = max(lo(j), P(q, 3) + ro - dz); else, hi(j) = min(hi(j), P(q, 3) - ro + dz - 350); end
        elseif P(q, 3) < mid, lo(j) = max(lo(j), P(q, 3) + ro + chamferLift(abs(P(q, 2)) - ro));
        else, hi(j) = min(hi(j), topUnder(abs(P(q, 2)), P(q, 3), ro) - 350); end
    end
end
room = hi - lo; [C.t12margin, i] = min(room); C.t12worstX = X(i); C.t12sweep = [xe xs];
end

function dz = edgeDepthFS(y0, y1)
% FS T 4.2.1 template (Figure 11 right): how far the top (or bottom) edge is recessed from its flat line over |Y| in
% [y0, y1] - R50 notch at the centre, flat 50..125, 50 x 50 chamfer 125..175, nothing beyond 175; the obstacle can
% intrude by the SMALLEST recess over its width
yy = linspace(max(y0, 0), y1, 25);
d = zeros(size(yy));
n = yy < 50; d(n) = sqrt(50^2 - yy(n).^2);
c = yy > 125; d(c) = min(50, yy(c) - 125); d(yy >= 175) = inf;
dz = min(d);
end

function d = chamferLift(y)
% bottom chamfer: at |Y| in (125, 175) the template edge is (|Y| - 125) above its bottom
d = -max(0, min(50, y - 125));
end

function top = topUnder(y, z, rr)
% highest template top below an obstacle at half-width y, height z (radius rr): flat top to |Y| 125, chamfer to 175
ye = abs(y) - rr;
top = z - rr + max(0, min(50, ye - 125));
top(ye >= 175) = inf;
end

function y = fhY(S, z)
% Front Hoop centreline half-width at height z (straight legs, R bends, flat top)
yc = S.fh.y - S.fh.r; zc = S.fh.topZ - S.fh.r;
if z <= zc, y = S.fh.y; else, y = yc + sqrt(max(S.fh.r^2 - (z - zc)^2, 0)); end
end

function top = fhTop(S, r)
% highest template top inside the Front Hoop's inner profile
yc = S.fh.y - S.fh.r; zc = S.fh.topZ - S.fh.r; Ri = S.fh.r - r;
yy = [0:5:125, 125:5:175]; dz = [zeros(1, 26), (125:5:175) - 125];       % template top edge, then chamfer
lim = inf(size(yy));
for k = 1:numel(yy)
    if yy(k) <= yc, lim(k) = S.fh.topZ - r + dz(k);
    elseif yy(k) < yc + Ri, lim(k) = zc + sqrt(Ri^2 - (yy(k) - yc)^2) + dz(k);
    else, lim(k) = -inf; end
end
top = min(lim);
end
