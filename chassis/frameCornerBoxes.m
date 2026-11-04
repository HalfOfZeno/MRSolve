function [boxF, boxR, info] = frameCornerBoxes(S, opts)
%FRAMECORNERBOXES MR003 pickup boxes from the frame stations (2 Nov 2026):
% every inboard pickup sits on a named frame node with a flat tab that leaves
% the tube OUTBOARD, hole centre in tabRange() mm from the tube surface (14..25 for MR003),
% so the optimizer's Y band IS the tab length range and the solver picks the
% tab length. Topology (team decision, 2 Nov 2026):
%   front upper REAR leg  -> Front Hoop at the Upper SIS node (F.6.4.4 band)
%   front lower REAR leg  -> Front Hoop base node
%   rear  upper FRONT leg -> Main Hoop at the Upper SIS node (leaned hoop)
%   rear  lower FRONT leg -> Main Hoop base node
%   front FRONT legs      -> posts on the front-bulkhead supports
%   rear  REAR legs       -> rear post (straddling the half shaft)
%   rack / toe link       -> rack box ahead of the FH / free toe-link box
%   [boxF, boxR, info] = frameCornerBoxes(S)      S = frameStations output
%   opts.tab          [lo hi] tab length, mm (default [8 25], the team rule); the
%                     upper end is cut where the box lets the hole sit off the
%                     leaned hoop line in X, so the TRUE (perpendicular) tab stays
%                     <= 25: hi = sqrt((r + 25)^2 - dx^2) - r
%   opts.baseZone     how far above the base node a "base" pickup may sit
%                     (default 117.3: up to Z 200, the team's MR002 hoop-leg band)
%   opts.usisBand     USIS centreline Z band (default exactly F.6.4.4.b: top edge
%                     290..345 above the lowest point of the lower SIS)
%   opts.halfShaftZ   wheel-centre / half-shaft height (default 255.8)
% info.tabOf(name, p) -> tab length of a pickup p (mm), for the reports.
if nargin < 2 || isempty(opts), opts = struct(); end
BT = buildTolerance();
tab = getfield_or(opts, 'tab', BT.tab);   % [16 23]: hardware window tabRange() [14 25] narrowed by the +-2 build tolerance
bz = getfield_or(opts, 'baseZone', 200 - 82.7);   % lower pickups on the hoop leg from the base up to Z 200: the team's MR002 band
                                                 % (carMR002 hoopBaseBand_mm [83 200]; MR002E CAD FLRAI Z 200). The pickup sits at a node:
                                                 % front - a Front Hoop lateral at that Z (MR002E macro); rear - a side-plane diagonal
                                                 % from the leg to the lower rail (no lateral can cross the engine bay).
r = S.tubeR;
% USIS centreline band = FSAE 2027 F.6.4.4.b (top edge 290..345 above the LSIS bottom) INTERSECTED with FS 2027 T 3.15.1
% (member completely 240..320 above the lowest inside chassis point = LSIS top): the frame is legal under both rulebooks.
usisFSAE = [S.sisLoZ - r + 290 - r, S.sisLoZ - r + 345 - r]; usisFS = [S.sisLoZ + r + 240 + r, S.sisLoZ + r + 320 - r];
if strcmpi(getfield_or(S, 'ruleset', 'FS2027'), 'FSAE2027'), band = [max(usisFSAE(1), usisFS(1)), min(usisFSAE(2), usisFS(2))];
else, band = usisFS; end                                  % MR005: FS 2027 T 3.15.1 only
usis = getfield_or(opts, 'usisBand', [band(1) + BT.usis, band(2) - BT.usis]);   % +-3 build tolerance (buildTolerance)
zs = getfield_or(opts, 'halfShaftZ', 255.8); base = S.fh.baseZ;
dxU = diff(usis) * tand(S.mh.lean); dxB = bz * tand(S.mh.lean);          % X spread of a box on the leaned hoop
cut = @(dx) [tab(1), sqrt((r + tab(2))^2 - dx^2) - r];
yF = S.fh.y + r + tab; yP = S.post.y + r + tab;
% FBHS rail (front-arm FRONT legs, FUFAI / FLFAI) runs BH_Y at the bulkhead -> FH_Y at the front hoop, so its Y depends on
% the pickup X. Box Y = [wider end + tab lo, narrower end + tab hi]: every tab is in range wherever along the rail the solver lands it.
yB = [max(S.bh.y, S.fh.y) + r + tab(1), min(S.bh.y, S.fh.y) + r + tab(2)];
yRU = S.mh.y + r + cut(dxU); yRB = S.mh.y + r + cut(dxB); yR = S.mh.y + r + tab;
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
d = S.v.dxD; fhx = S.fh.x;
rackY = getfield_or(opts, 'rackHalfSpan', 289.5 / 2);
% rack height (4 Nov 2026): with a pedal-box envelope the rack (Narrco collar R11.25) sits above it with the 15 mm team
% part clearance, up to the upper-FBHS centreline height (the rack is inboard of the rails, so they do not cap it)
tieZ = [205 225];
if isfield(S, 'pedalEnv')
    zUpL = @(x) S.bh.z1 + (412 - S.bh.z1) * (x - S.bh.x) / (S.fh.x - S.bh.x);
    tieZ = [S.pedalEnv(3, 2) + 15 + 11.25, min(zUpL([-290 -150] + S.v.dxD))];
end   % tie-rod inner points = the rack-end clevis bolts, straight ahead (15T-11.4_NARRco_Rack_V2.STEP)
boxF = struct( ...
    'upper_mr', [fhx yF(1) usis(1); fhx yF(2) usis(2)], ...
    'lower_mr', [fhx yF(1) base; fhx yF(2) base + bz], ...
    'upper_mf', [-300 + d, yB(1), 200; min(350 + d, fhx - 50), yB(2), 420], ...   % 50: the solver's own leg-separation constraint (evaluateCornerR)
    'lower_mf', [-300 + d, yB(1), base; min(350 + d, fhx - 50), yB(2), 300], ...
    'tie_inner', [-290 + d, rackY, tieZ(1); -150 + d, rackY, tieZ(2)]);   % Narrco 15T-11.4 rack: clevis bolts 289.5 apart (team STEP) -> |Y| 144.75
boxR = struct( ...
    'upper_mf', [mhx(usis(1)) yRU(1) usis(1); mhx(usis(2)) yRU(2) usis(2)], ...
    'lower_mf', [mhx(base) yRB(1) base; mhx(base + bz) yRB(2) base + bz], ...
    'upper_mr', [S.post.x yP(1) zs + 60; S.post.x yP(2) 420], ...
    'lower_mr', [S.post.x yP(1) base; S.post.x yP(2) zs - 60], ...
    'tie_inner', [S.L - 400, yR(1), base; S.L + 400, yR(2), 420]);
info.tab = tab; info.baseZone = bz; info.usis = usis;
info.rack = [-290 -150] + d;
info.tubeY = struct('FH', S.fh.y, 'MH', S.mh.y, 'POST', S.post.y, 'BH', S.bh.y);
info.tabOf = @(yTube, p) abs(p(2)) - yTube - r;
end
