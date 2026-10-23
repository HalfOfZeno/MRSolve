function mask = fixedMask(F, corner, fieldPaths, perField, tiltFields)
%FIXEDMASK Which entries of a packed hardpoint vector are held (16 Oct 2026).
%   mask = fixedMask(F, corner, fieldPaths, perField)
%   mask = fixedMask(F, corner, fieldPaths, perField, tiltFields)
%     F           fixedSpec output (or the raw list)
%     corner      'front' | 'rear' (the corner being optimized)
%     fieldPaths  the packed fields, in order (3 coordinates each by default)
%     perField    coordinates per field (3)
%     tiltFields  cellstr of trailing scalar entries after the points, e.g.
%                 {'upper', 'lower'} for the anti-geo tilt angles
%   mask        logical, numel = perField * numel(fieldPaths) + numel(tiltFields)
% Suite names map onto the ranked optimizer's ('upper.ballJoint0' -> 'upper.bj',
% 'upper.axisPoint' -> both mounts 'upper.mf' + 'upper.mr', 'tie.inner0' ->
% 'tie.inner', 'damper.chassisPoint' -> 'damper.chassis', 'pushrod.inboardOnArm'
% -> 'pushrod.outer', 'bellcrank.pivot' -> 'rocker.p1' + 'rocker.p2',
% 'bellcrank.pushrodArmPoint0' -> 'rocker.pushrod', 'bellcrank.damperArmPoint0'
% -> 'rocker.damper') and back, so one list serves both optimizers.
if nargin < 5, tiltFields = {}; end
if ~isstruct(F), F = fixedSpec(F); end
alias = {'upper.ballJoint0', {'upper.bj'}; 'lower.ballJoint0', {'lower.bj'}; 'upper.axisPoint', {'upper.mf', 'upper.mr'}; 'lower.axisPoint', {'lower.mf', 'lower.mr'}; ...
    'tie.outer0', {'tie.outer'}; 'tie.inner0', {'tie.inner'}; 'pushrod.inboardOnArm', {'pushrod.outer'}; 'bellcrank.pivot', {'rocker.p1', 'rocker.p2'}; ...
    'bellcrank.pushrodArmPoint0', {'rocker.pushrod'}; 'bellcrank.damperArmPoint0', {'rocker.damper'}; 'damper.chassisPoint', {'damper.chassis'}};
n = perField * numel(fieldPaths) + numel(tiltFields);
mask = false(1, n);
for p = F.points
    if ~isempty(p.corner) && ~strcmp(p.corner, corner), continue, end
    names = {p.field};
    i = find(strcmp(alias(:, 1), p.field), 1);
    if ~isempty(i), names = [names, alias{i, 2}]; end                     % suite name -> ranked names
    for j = 1:size(alias, 1)
        if any(strcmp(alias{j, 2}, p.field)), names{end+1} = alias{j, 1}; end %#ok<AGROW> % ranked name -> suite name
    end
    for q = find(ismember(fieldPaths, names))
        idx = perField * (q - 1) + (1:perField);
        if isempty(p.coord), mask(idx) = true; else, mask(idx(p.coord)) = true; end
    end
end
for t = 1:numel(tiltFields)
    if any(strcmp(F.tilt, tiltFields{t})), mask(perField * numel(fieldPaths) + t) = true; end
end
end
