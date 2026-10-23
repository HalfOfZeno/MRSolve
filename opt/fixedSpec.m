function F = fixedSpec(fixed, car)
%FIXEDSPEC Parse the "hold these, optimize the rest" list every optimizer
% accepts as opts.fixed (16 Oct 2026). One list, one syntax, any optimizer:
% each optimizer takes what applies to it and leaves the rest to the others
% (optimizeCar reports what nothing consumed in result.fixedUnused).
%
%   F = fixedSpec(fixed)            fixed: cellstr / string array / char
%   F = fixedSpec(fixed, car)       also expands 'FIXED' (every registry row
%                                   tagged FIXED) and checks the paths
%   Entries:
%     registry paths        'setup.springRateFront_Npmm', 'setup.brakeBiasFront',
%                           'powertrain.driveline.frontSprocketTeeth', ...
%                           (optimizeSetup drops the variable; optimizeDriveline
%                           holds the sprocket / final drive; tuneDampers holds
%                           a damper adjuster; the value is the car's own)
%     hardpoints            the suite's corner field paths - 'upper.ballJoint0',
%                           'upper.axisPoint', 'lower.ballJoint0', 'lower.axisPoint',
%                           'tie.outer0', 'tie.inner0', 'pushrod.inboardOnArm',
%                           'bellcrank.pivot', 'bellcrank.pushrodArmPoint0',
%                           'bellcrank.damperArmPoint0', 'damper.chassisPoint' -
%                           whole point, or one coordinate: 'tie.inner0(3)',
%                           'tie.inner0.z'; prefix 'front:' / 'rear:' limits it
%                           to one corner (default both)
%     axis tilt             'upper.axisTilt' / 'lower.axisTilt' (the PSO
%                           optimizer's anti-geometry angles)
%     ranked names          'upper.bj', 'upper.mf', 'upper.mr', 'lower.*',
%                           'tie.outer', 'tie.inner', 'pushrod.outer',
%                           'rocker.p1/p2/pushrod/damper', 'damper.chassis'
%                           (the ranked optimizer's own corner struct; the
%                           suite names above map onto them automatically)
%     'FIXED'               every registry parameter tagged FIXED
%   F.paths     registry paths (cellstr)
%   F.points    struct array: .corner ('front'|'rear'|''), .field (suite or
%               ranked name), .coord (1..3 or [] for all)
%   F.tilt      {'upper'|'lower'} axis tilts held
%   F.raw       the list as given
if nargin < 1 || isempty(fixed), fixed = {}; end
if isstruct(fixed) && isfield(fixed, 'raw'), F = fixed; return, end     % already parsed
if ischar(fixed), fixed = {fixed}; end
fixed = cellstr(string(fixed));
F = struct('paths', {{}}, 'points', struct('corner', {}, 'field', {}, 'coord', {}), 'tilt', {{}}, 'raw', {fixed});
hpFields = {'upper.ballJoint0', 'upper.axisPoint', 'lower.ballJoint0', 'lower.axisPoint', 'tie.outer0', 'tie.inner0', ...
    'pushrod.inboardOnArm', 'bellcrank.pivot', 'bellcrank.pushrodArmPoint0', 'bellcrank.damperArmPoint0', 'damper.chassisPoint', ...
    'upper.bj', 'upper.mf', 'upper.mr', 'lower.bj', 'lower.mf', 'lower.mr', 'tie.outer', 'tie.inner', ...
    'pushrod.outer', 'rocker.p1', 'rocker.p2', 'rocker.pushrod', 'rocker.damper', 'damper.chassis'};
for k = 1:numel(fixed)
    s = strtrim(fixed{k});
    if isempty(s), continue, end
    if strcmpi(s, 'FIXED')
        if nargin < 2, error('fixedSpec:car', '''FIXED'' needs the car (fixedSpec(fixed, car)).'); end
        R = carRegistry(); F.paths = [F.paths, cellstr(R.path(R.tag == "FIXED"))'];
        continue
    end
    corner = '';
    if startsWith(s, 'front:'), corner = 'front'; s = s(7:end); elseif startsWith(s, 'rear:'), corner = 'rear'; s = s(6:end); end
    if any(strcmpi(s, {'upper.axisTilt', 'lower.axisTilt'}))
        F.tilt{end+1} = lower(s(1:5)); continue
    end
    coord = [];
    m = regexp(s, '^(.*)\((\d)\)$', 'tokens', 'once');
    if ~isempty(m), s = m{1}; coord = str2double(m{2}); end
    m = regexp(s, '^(.*)\.([xyz])$', 'tokens', 'once');
    if ~isempty(m) && any(strcmp(m{1}, hpFields)), s = m{1}; coord = find('xyz' == m{2}); end
    if any(strcmp(s, hpFields))
        F.points(end+1) = struct('corner', corner, 'field', s, 'coord', coord);
    else
        F.paths{end+1} = s;
    end
end
F.paths = unique(F.paths, 'stable');
if nargin >= 2 && ~isempty(F.paths)
    for k = 1:numel(F.paths)
        try, getNested(car, F.paths{k}); catch, warning('fixedSpec:path', 'opts.fixed: ''%s'' is neither a car field nor a hardpoint name - ignored.', F.paths{k}); end
    end
end
end
