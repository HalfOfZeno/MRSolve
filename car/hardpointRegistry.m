function R = hardpointRegistry(car)
%HARDPOINTREGISTRY Sweep / optimizer registry rows for every hardpoint
% coordinate of the left-front and left-rear corners (the right side is
% mirrored), in the same table shape as carRegistry.m so the sweeps and
% the app can list them next to the setup parameters.
%
%   R = hardpointRegistry()        rows with +-15 mm bounds about the
%   R = hardpointRegistry(car)     current value (car defaults to carDefault)
%
%   R.path is e.g. 'geometry.hpFront.tie.inner0(3)' (getNested / setNested
%   understand the element index), R.label 'Front tie-rod inner Z', units
%   mm, tag 'HARDPOINT', group 'Hardpoints F' / 'Hardpoints R'.
if nargin < 1 || isempty(car), car = carDefault(); end
pts = {
    'upper.ballJoint0',            'upper ball joint'
    'upper.axisPoint',             'upper arm inner (axis point)'
    'lower.ballJoint0',            'lower ball joint'
    'lower.axisPoint',             'lower arm inner (axis point)'
    'tie.outer0',                  'tie-rod outer'
    'tie.inner0',                  'tie-rod inner'
    'pushrod.inboardOnArm',        'pushrod on arm'
    'bellcrank.pivot',             'bellcrank pivot'
    'bellcrank.pushrodArmPoint0',  'bellcrank pushrod arm'
    'bellcrank.damperArmPoint0',   'bellcrank damper arm'
    'damper.chassisPoint',         'damper chassis point'
    };
ax = {'X', 'Y', 'Z'};
rows = cell(0, 9);
for side = {'Front', 'Rear'}
    hpName = ['hp' side{1}];
    hp = car.geometry.(hpName);
    for i = 1:size(pts, 1)
        v = getNested(hp, pts{i, 1}, []);
        if isempty(v) || numel(v) ~= 3, continue, end
        for j = 1:3
            path = sprintf('geometry.%s.%s(%d)', hpName, pts{i, 1}, j);
            label = sprintf('%s %s %s', side{1}, pts{i, 2}, ax{j});
            tip = sprintf('Left-%s corner, chassis frame (X rearward, Y outboard, Z up), mm. Moving it re-solves the kinematics (cached by content).', lower(side{1}));
            rows(end+1, :) = {path, label, 'mm', 'HARDPOINT', ['Hardpoints ' side{1}(1)], v(j) - 15, v(j) + 15, true, tip}; %#ok<AGROW>
        end
    end
end
R = cell2table(rows, 'VariableNames', {'path', 'label', 'units', 'tag', 'group', 'lo', 'hi', 'sweepable', 'tip'});
R.path = string(R.path); R.label = string(R.label); R.units = string(R.units); R.tag = string(R.tag);
R.group = string(R.group); R.tip = string(R.tip);
end
