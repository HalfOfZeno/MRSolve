function T = chassisNodes(car, file)
%CHASSISNODES The frame-attached suspension points - the nodes the tubular
% chassis must provide - for both sides, in the car frame (mm; X rearward
% from the front-axle line, Y to the left, Z up from the ground at static
% ride). Written for the chassis CAD: every point here is where a tube
% node / bracket must be; nothing outboard (ball joints, tie-rod outer,
% pushrod on the arm) is included.
%
%   T = chassisNodes(car)             table: node, corner, side, X, Y, Z, note
%   T = chassisNodes(car, file)       also writes file (.xlsx or .csv)
%
% Per corner: upper wishbone front / rear mounts, lower wishbone front /
% rear mounts (the kinematic pivot axis +- legSpread/2 - what the solver
% uses), tie-rod inner (front: the rack end; rear: the toe-link mount),
% rocker pivot as two points +-20 mm along its axis (a bracket pair), the
% damper chassis mount, and for the rear the differential output centre as
% a datum (not a frame node: it is where the half-shaft inboard joint sits).
rows = {};
for c = {'front', 'rear'}
    if strcmp(c{1}, 'front'), hp = car.geometry.hpFront; else, hp = car.geometry.hpRear; end
    for w = {'upper', 'lower'}
        a = hp.(w{1}); half = a.legSpread / 2 * a.axisDir(:)';
        pf = a.axisPoint - half; pr = a.axisPoint + half;
        if pf(1) > pr(1), [pf, pr] = deal(pr, pf); end
        rows(end+1, :) = {sprintf('%s wishbone front mount', w{1}), c{1}, pf, 'kinematic pivot axis end'}; %#ok<AGROW>
        rows(end+1, :) = {sprintf('%s wishbone rear mount', w{1}), c{1}, pr, 'kinematic pivot axis end'}; %#ok<AGROW>
    end
    rows(end+1, :) = {ternary(strcmp(c{1}, 'front'), 'tie rod inner (rack end)', 'toe link chassis mount'), c{1}, hp.tie.inner0, ''}; %#ok<AGROW>
    if isfield(hp, 'bellcrank')
        u = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir);
        rows(end+1, :) = {'rocker pivot bracket A', c{1}, hp.bellcrank.pivot - 20 * u, 'pivot axis -20 mm'}; %#ok<AGROW>
        rows(end+1, :) = {'rocker pivot bracket B', c{1}, hp.bellcrank.pivot + 20 * u, 'pivot axis +20 mm'}; %#ok<AGROW>
    end
    if isfield(hp, 'damper') && isfield(hp.damper, 'chassisPoint')
        rows(end+1, :) = {'damper chassis mount', c{1}, hp.damper.chassisPoint, ''}; %#ok<AGROW>
    end
    if isfield(hp, 'driveshaft')
        rows(end+1, :) = {'differential output (datum)', c{1}, hp.driveshaft.inboardPoint, 'half-shaft inboard joint centre, not a frame node'}; %#ok<AGROW>
    end
end
n = size(rows, 1);
node = [rows(:, 1); rows(:, 1)]; corner = [rows(:, 2); rows(:, 2)];
side = [repmat({'L'}, n, 1); repmat({'R'}, n, 1)];
P = cell2mat(rows(:, 3)); P = [P; P .* [1 -1 1]];
note = [rows(:, 4); rows(:, 4)];
T = table(node, corner, side, round(P(:, 1), 2), round(P(:, 2), 2), round(P(:, 3), 2), note, ...
    'VariableNames', {'node', 'corner', 'side', 'X_mm', 'Y_mm', 'Z_mm', 'note'});
if nargin >= 2 && ~isempty(file)
    [~, ~, ext] = fileparts(file);
    if strcmpi(ext, '.xlsx'), writetable(T, file, 'Sheet', 'Frame nodes'); else, writetable(T, file); end
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
