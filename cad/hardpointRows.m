function R = hardpointRows(corner)
%HARDPOINTROWS The CAD <-> suite mapping of one corner's hardpoints: one row
% per exported point (or direction) with the spreadsheet description, the
% suite field path, the SolidWorks-style global-variable stem and the kind.
%
%   R = hardpointRows('front') / hardpointRows('rear')
%   R(k).desc   text in the 'Hardpoint Description' column of the team's
%               'Suspension Hardpoints.xlsx' (the existing names are kept
%               verbatim; new rows follow the same style)
%   R(k).path   dot path inside the hp struct ('upper.ballJoint0', ...), or
%               'upper.axis:front' / 'upper.axis:rear' for the two inboard
%               wishbone leg points DERIVED from axisPoint +- legSpread/2 *
%               axisDir (what CAD needs: two points on the pivot axis)
%   R(k).var    global-variable stem, e.g. 'FUBJO' -> FUBJO_X / _Y / _Z
%   R(k).kind   'point' (mm), 'axisleg' (mm, derived), 'direction' (unit
%               vector, dimensionless)
%   R(k).optional  true for members a corner may not have (bellcrank,
%               driveshaft): skipped silently when absent
%
% Frame (same as the hardpoint files and the team's sheet): whole-car, mm,
% X rearward positive (front wheel centre near 0), Y toward the LEFT side
% positive (left corner exported, mirror for the right), Z up from ground
% at static ride. See docs/cad_roundtrip.md.
corner = validatestring(corner, {'front', 'rear'});
if strcmp(corner, 'front'), C = 'Front'; v = 'F'; else, C = 'Rear'; v = 'R'; end
R = struct('desc', {}, 'path', {}, 'var', {}, 'kind', {}, 'optional', {});
add([C ' Lower Wishbone Outboard (LBJ)'],      'lower.ballJoint0',    [v 'LBJO'],  'point',     false);
add([C ' Lower Wishbone Inboard (Front)'],     'lower.axis:front',    [v 'LFAI'],  'axisleg',   false);
add([C ' Lower Wishbone Inboard (Rear)'],      'lower.axis:rear',     [v 'LRAI'],  'axisleg',   false);
add([C ' Upper Wishbone Outboard (UBJ)'],      'upper.ballJoint0',    [v 'UBJO'],  'point',     false);
add([C ' Upper Wishbone Inboard (Front)'],     'upper.axis:front',    [v 'UFAI'],  'axisleg',   false);
add([C ' Upper Wishbone Inboard (Rear)'],      'upper.axis:rear',     [v 'URAI'],  'axisleg',   false);
if strcmp(corner, 'front')
    add('Tie-Rod Outboard (Steering)',         'tie.outer0',          'TRO',       'point',     false);
    add('Tie-Rod Inboard (Rack End)',          'tie.inner0',          'TRI',       'point',     false);
    add('Tie-Rod Rack Axis Direction',         'tie.rackAxisDir',     'TRAX',      'direction', true);
else
    add('Rear Toe-Link Outboard',              'tie.outer0',          'RTLO',      'point',     false);
    add('Rear Toe-Link Inboard',               'tie.inner0',          'RTLI',      'point',     false);
    add('Rear Toe-Link Axis Direction',        'tie.rackAxisDir',     'RTLAX',     'direction', true);
end
add([C ' Wheel Centre'],                       'wheel.center0',       [v 'WC'],    'point',     false);
add([C ' Pushrod Outboard End (on wishbone)'], 'pushrod.inboardOnArm', [v 'PRO'],  'point',     true);
add([C ' Bellcrank Pivot'],                    'bellcrank.pivot',     [v 'BCP'],   'point',     true);
add([C ' Bellcrank Axis Direction'],           'bellcrank.axisDir',   [v 'BCAX'],  'direction', true);
add([C ' Bellcrank Pushrod Arm Point'],        'bellcrank.pushrodArmPoint0', [v 'BCPR'], 'point', true);
add([C ' Bellcrank Damper Arm Point'],         'bellcrank.damperArmPoint0',  [v 'BCDA'], 'point', true);
add([C ' Damper Chassis Point'],               'damper.chassisPoint', [v 'DCP'],   'point',     true);
if strcmp(corner, 'rear')
    add('Rear Driveshaft Inboard (Differential)', 'driveshaft.inboardPoint', 'RDSI', 'point', true);
end
    function add(desc, path, var, kind, optional)
        R(end+1) = struct('desc', desc, 'path', path, 'var', var, 'kind', kind, 'optional', optional);
    end
end
