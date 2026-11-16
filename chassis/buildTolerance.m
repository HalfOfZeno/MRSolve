function T = buildTolerance()
%BUILDTOLERANCE Fabrication tolerances designed into the frame, from the relevant standards (rev 16 Nov 2026; first
% version 3 Nov 2026, user: "add reasonable tolerances everywhere based on risk + manufacturing constraint"; 16 Nov
% 2026, user: "You should be adding in tolerances as per relevant standards").
%
% STANDARDS
%   ISO 13920 (general tolerances for welded constructions), CLASS B - the normal class; class A needs a precision
%   fixture the team does not have yet. Table 1 (linear, +-mm, by nominal length):
%       2-30: 1 | >30-120: 2 | >120-400: 2 | >400-1000: 3 | >1000-2000: 4 | >2000-4000: 6 | >4000-8000: 8
%   Table 2 (angular, by the SHORTER leg): <= 400: 45' | >400-1000: 30' | > 1000: 20'.
%   (Rev 16 Nov: the 3 Nov table had every linear value one size band too high - 120-400: 3, 400-1000: 4, 1000-2000: 6 -
%   conservative, but not the standard. Values checked against the class tables, e.g. modulusmetal.com's ISO 13920 page;
%   confirm against the team's copy of the current edition, ISO 13920:2023.)
%   ISO 2768-1 (general tolerances, machined parts), class m: 6-30: 0.2 | 30-120: 0.3 | 120-400: 0.5 | 400-1000: 0.8;
%   class c (coarse; printed / laid-up parts with no tighter callout): 6-30: 0.5 | 30-120: 0.8 | 120-400: 1.2 | 400-1000: 2.
%   Tube sizes: NOMINAL, per the supplier's specification (user, 16 Nov 2026: "You can trust supplier spec, let's
%   maintain minimum tube sizes") - no minimum-material row; FS T 3.2.1 Table 2 is checked on the nominal sizes, as the
%   SES does. (A513 Type 5 DOM walls are typically -0.003 in: a 0.049 in wall would read 1.17 mm at the minimum-material
%   condition; the supplier's certificate is what the team relies on.)
%
% RISK RULE (3 Nov 2026, kept): every RULE gate (a miss fails technical inspection) and every PACKAGING check (a miss is
% a clash in the car) carries the FULL tolerance of the dimension(s) that control it, ADDED to any design margin
% already there (the team's 55 mm helmet circle, the 15 mm part-to-tube clearance, the 16 Nov production margins). A
% clearance between parts that sit on DIFFERENT dimensions of the weldment stacks worst-case (the sum): the stack is
% written out in the basis text. SES tube-size rows carry none (the SES uses nominal sizes; the minimum-material check
% is its own row).
%   T.rows    {regexp on 'rule | check', tolerance, basis}  (first match wins: specific keys before generic ones) - used
%             by rules/checkFrameRules.m; each key matches the FSAE 2027 cite AND the FS 2027 cite of the same check
%   T.lin(L)  ISO 13920 class B linear tolerance for a nominal length L (mm);  T.ang(l) angular (deg) for shorter leg l
%   T.m2768(L) / T.c2768(L)  ISO 2768-1 class m / c
%   T.tab     tab-length window [lo hi] after the +-2 (30-120) tab-length tolerance: tabRange() narrowed
%   T.usis    USIS centreline band shrink per side (USIS height ~265-320 above the LSIS: 120-400, +-2)
%   T.t11half T 4.1.1 cockpit-width margin PER SIDE (width ~600: 400-1000, +-3 on the width -> 1.5 per side)
%   T.pickup  suspension pickup position (tab on its tube, 120-400 from the nearest datum node: +-2)
%   T.part    part-to-tube local tube position (+-2) - added to the 15 mm part-to-tube clearance
%   T.cvAngle(Lshaft)  half-shaft angle tolerance (deg): inboard joint (diff carriers, +-2) and outboard joint (wheel
%                      centre from the pickups, +-2) worst-case over the shaft length
T.lin = @(L) isoClassB(L);
T.ang = @(l) (l <= 400) * 0.75 + (l > 400 & l <= 1000) * 0.5 + (l > 1000) * (1 / 3);
T.m2768 = @(L) iso2768(L, [0.1 0.1 0.2 0.3 0.5 0.8 1.2]);
T.c2768 = @(L) iso2768(L, [0.2 0.3 0.5 0.8 1.2 2.0 3.0]);
T.pickup = T.lin(300); T.part = T.lin(300);
T.cvAngle = @(Ls) atand((T.lin(300) + T.lin(300)) ./ Ls);
T.rows = {
    % --- 16 Nov 2026: rows added with the engine pose, the production margins, the pedal box and the intake / exhaust
    'FS T 7\.3\.1',              T.lin(300), 'skid line: engine-mount tabs to the lower-rail nodes, 120-400 (+-2)'
    'FS CV 1\.3\.1',             T.lin(1100) + T.lin(300) + T.c2768(300), ['intake inside the surface envelope: MH top height ' ...
                                     '1000-2000 (+-4) + engine-mount height 120-400 (+-2) + the intake part itself ISO 2768-c 120-400 (+-1.2)']
    'FS CV 1\.3\.2',             T.lin(300) + T.c2768(300), 'intake >= 350 above ground: engine-mount height (+-2) + intake part (+-1.2)'
    'FS CV 3\.1\.2',             T.lin(300) + T.lin(300), 'exhaust outlet: hanger tabs to the rear-pickup post 120-400 (+-2) + exhaust weldment 120-400 (+-2)'
    'FS T 2\.2\.1',              T.lin(300), 'ground clearance of a frame-hung part: hanger tab height 120-400 (+-2)'
    'Exhaust envelope.*half shaft', T.lin(300) + T.lin(300), 'exhaust to the half shafts: exhaust weldment (+-2) + diff carriers (+-2)'
    'Exhaust envelope',          T.lin(300) + T.part, 'exhaust to the frame: exhaust weldment (+-2) + local tube position (+-2)'
    'Intake envelope',           T.c2768(300) + T.part, 'intake to the frame: intake part ISO 2768-c (+-1.2) + local tube position (+-2)'
    % --- 3 Nov 2026 rows, values per ISO 13920 class B (rev 16 Nov)
    'F\.5\.6\.4|FS T 4\.3\.1',    T.lin(1100), 'helmet line: MH top height 1000-2000 (+-4)'
    'F\.5\.8\.3|FS T 3\.9\.(2|4)', T.ang(700), 'MH lean: leg above the USIS 400-1000 (30'')'
    'F\.5\.8\.4',                T.lin(570),  'MH inside width ~570: 400-1000 (+-3)'
    'F\.5\.9\.5|FS T 3\.11\.3 angle', T.ang(700), 'MH-brace angle: 400-1000 (30'')'
    'F\.5\.9\.(3|4)|FS T 3\.11\.(2|3) \|', T.lin(300), 'MH brace attachment: 120-400 (+-2)'
    'F\.5\.7\.(6)|F\.6\.3\.5|FS T 3\.10\.3|FS T 3\.12\.4', T.ang(700), 'FH angle: 400-1000 (30'')'
    'F\.6\.3\.4|FS T 3\.12\.2',   T.lin(40),   'FH brace depth ~40: 30-120 (+-2)'
    'F\.5\.7\.(4|5)|FS T 2\.8\.(6|8)|Wheel rim', T.lin(700), 'FH top / FH-to-wheel: 400-1000 (+-3)'
    'T\.2\.6\.1|FS T 5\.5\.5',    T.ang(300),  'shoulder-belt angle: harness bar over a <= 400 leg (45'')'
    'T\.2\.8|FS T 5\.7',          T.lin(300),  'head-restraint room: 120-400 (+-2)'
    'T\.1\.3|FS T 4\.6\.1|FS T 4\.2\.3|Heel|Feet', T.lin(300), 'driver containment / feet: 120-400 (+-2)'
    'F\.8\.6\.3|FS T 3\.20\.1',   T.lin(300),  'pedal box to bulkhead: pedal-tray mounts to the bulkhead 120-400 (+-2)'
    'V\.1\.2|FS T 2\.9\.1',        T.lin(1550), 'wheelbase 1550: 1000-2000 (+-4)'
    'Chain wrap',                T.ang(300),  'sprocket centres over the chain centre distance (<= 400 leg, 45'')'
    'Sprocket|Chain centre|Half shaft|Engine box|Diff sprocket|Diff output', T.lin(300), 'drivetrain mount positions: 120-400 (+-2)'
    'Engine \(CAD\)|Diff \(CAD\)', T.part,    'part-to-tube: local tube position 120-400 (+-2), on top of the 15 mm clearance'
    'length room FH',            T.lin(700),  'T 4.1.1 length FH -> MH: 400-1000 (+-3)'
    'vertical room',             T.lin(300),  'T 4.2.1 vertical room: 120-400 (+-2)'
    'width margin at the USIS',  T.lin(600) / 2, 'T 4.1.1 width: +-3 on ~600 mm -> 1.5 per side'
    };
T.tab = tabRange() + [1 -1] * T.lin(60);
T.usis = T.lin(300);
T.t11half = T.lin(600) / 2;
end

function t = isoClassB(L)
% ISO 13920 Table 1, class B
edges = [30 120 400 1000 2000 4000 8000 12000 16000 20000];
vals = [1 2 2 3 4 6 8 10 12 14 16];
t = zeros(size(L));
for k = 1:numel(L), t(k) = vals(find([L(k) <= edges, true], 1)); end
end

function t = iso2768(L, vals)
% ISO 2768-1 Table 1 ranges 0.5-3 | 3-6 | 6-30 | 30-120 | 120-400 | 400-1000 | 1000-2000
edges = [3 6 30 120 400 1000 2000];
t = zeros(size(L));
for k = 1:numel(L), i = find(L(k) <= edges, 1); if isempty(i), i = numel(vals); end, t(k) = vals(i); end
end
