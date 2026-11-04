function T = buildTolerance()
%BUILDTOLERANCE Fabrication tolerances designed into the MR003 frame (3 Nov 2026, user: "add reasonable tolerances
% everywhere based on risk + manufacturing constraint"; no jig exists yet).
% Basis: ISO 13920 general tolerances for welded constructions, CLASS B (the normal class; class A needs a precision
% fixture the team does not have yet):
%   linear (+-mm)  30-120: 2 | 120-400: 3 | 400-1000: 4 | 1000-2000: 6
%   angular        shorter leg <= 400: 45' (0.75 deg) | 400-1000: 30' (0.5 deg) | > 1000: 20' (0.33 deg)
% Risk rule: every RULE gate (a miss fails technical inspection) and every PACKAGING check (a miss = a clash in the car)
% carries the FULL class-B tolerance of the dimension that controls it, ADDED to any design margin already there
% (e.g. the team's 55 mm helmet circle, the 15 mm part-to-tube clearance). Material / SES size rows carry none.
%   T.rows  {regexp on 'rule | check', tolerance, basis}  (first match wins) - used by rules/checkFrameRules.m;
%           each key matches the FSAE 2027 cite AND the FS 2027 cite of the same check (MR005, 4 Nov 2026)
%   T.tab   tab-length window [lo hi] after the +-2 (30-120 class) tab-length tolerance: tabRange() narrowed
%   T.usis  USIS centreline band shrink per side (height ~265-320 above the LSIS: 120-400 class, +-3)
%   T.t11half  T.1.1 cockpit-width margin PER SIDE (width ~600, 400-1000 class +-4 on the width -> 2 per side)
T.rows = {
    'F\.5\.6\.4|FS T 4\.3\.1',    6,    'helmet line: MH top height 1000-2000 class (+-6)'
    'F\.5\.8\.3|FS T 3\.9\.(2|4)', 0.5,  'MH lean: leg above the USIS 400-1000 class (30'')'
    'F\.5\.8\.4',                4,    'MH inside width ~570: 400-1000 class'
    'F\.5\.9\.5|FS T 3\.11\.3 angle', 0.5,  'MH-brace angle: 400-1000 class (30'')'
    'F\.5\.9\.(3|4)|FS T 3\.11\.(2|3) \|', 3,    'MH brace attachment: 120-400 class'
    'F\.5\.7\.(6)|F\.6\.3\.5|FS T 3\.10\.3|FS T 3\.12\.4', 0.5,  'FH angle: 400-1000 class (30'')'
    'F\.6\.3\.4|FS T 3\.12\.2',   2,    'FH brace depth ~40: 30-120 class'
    'F\.5\.7\.(4|5)|FS T 2\.8\.(6|8)|Wheel rim', 4,    'FH top / FH-to-wheel: 400-1000 class'
    'T\.2\.6\.1|FS T 5\.5\.5',    0.75, 'shoulder-belt angle: harness bar over <=400 leg (45'')'
    'T\.2\.8|FS T 5\.7',          3,    'head-restraint room: 120-400 class'
    'T\.1\.3|FS T 4\.6\.1|FS T 4\.2\.3|Heel|Feet', 3,    'driver containment / feet: 120-400 class'
    'F\.8\.6\.3|FS T 3\.20\.1',   3,    'pedal box to bulkhead: bulkhead position, 120-400 class'
    'V\.1\.2|FS T 2\.9\.1',        6,    'wheelbase 1550: 1000-2000 class'
    'Chain wrap',                0.75, 'sprocket centres +-3 over the chain centre distance (<=400 leg, 45'')'
    'Sprocket|Chain centre|Half shaft|Engine box|Diff sprocket|Diff output', 3, 'drivetrain mount positions: 120-400 class'
    'Engine \(CAD\)|Diff \(CAD\)', 3, 'part-to-tube: local tube position, 120-400 class, on top of the 15 mm clearance'
    'length room FH',            4,    'T.1.1 length FH -> MH: 400-1000 class'
    'vertical room',             3,    'T.1.2 vertical room: 120-400 class'
    'width margin at the USIS',  2,    'T.1.1 width: +-4 on ~600 mm width -> 2 per side'
    };
T.tab = tabRange() + [2 -2];
T.usis = 3;
T.t11half = 2;
end
