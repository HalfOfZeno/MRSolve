function out = hardpointsToXlsx(car, file)
%HARDPOINTSTOXLSX Export the car's front and rear hardpoints to the team's
% CAD spreadsheet layout (Suspension Hardpoints.xlsx):
%   'Coordinates'      one row per point: Hardpoint Description, X, Y, Z (mm),
%                      the suite field path, kind, units and a note
%   'Team Variables'   the team's own SolidWorks global variables (FLBJO_X,
%                      FUCAI_Y, TR_X, ... - the names that drive their
%                      @SuspensionPoints sketch, cad/teamVariableMap.m) with
%                      the value this geometry needs, and a CHECK whenever
%                      the sketch's shared dimension cannot express it (two
%                      legs at different Z, a tilted axis, tie-rod ends at
%                      different X ...)
%   'Global Variables' one variable per coordinate in the suite's own naming
%                      (every point, signed, nothing shared)
%   'Both Sides'       (8 Oct 2026) every point for the LEFT corners as
%                      designed and the RIGHT corners mirrored (Y -> -Y),
%                      with the rocker pivot axis as two points 20 mm either
%                      side of the pivot - the table CAD can place directly
%   'Vehicle'          wheelbase, tracks, cambers, rack travel, frame convention
%
%   out = hardpointsToXlsx(car, file)
%     file : .xlsx path (default: hardpoints_<yyyy-mm-dd>.xlsx)
%     out.file, out.coordinates, out.teamVariables, out.variables (tables),
%     out.checks (cellstr of the CHECK notes)
%
% Wishbone pivot axes go out as the two inboard leg points on the KINEMATIC
% axis (axisPoint -+ legSpread/2 * axisDir, ordered by X so 'Front' is the
% smaller X), i.e. what the solver uses - not the drawing legPoints. Where
% legSpread is the solver's 70 mm placeholder the note says so: the real
% pickup spacing is a chassis decision. hardpointsFromXlsx reads this file
% (or the team's hand-made one) back.
if nargin < 2 || isempty(file), file = sprintf('hardpoints_%s.xlsx', char(datetime('now', 'Format', 'yyyy-MM-dd'))); end
[hpF, hpR] = carHardpoints(car);
rows = {}; vars = {};
for c = {'front', 'rear'}
    if strcmp(c{1}, 'front'), hp = hpF; pre = 'hpFront.'; else, hp = hpR; pre = 'hpRear.'; end
    R = hardpointRows(c{1});
    for k = 1:numel(R)
        [p, ok, note] = pointOf(hp, R(k).path);
        if ~ok
            if R(k).optional, continue, end
            error('hardpointsToXlsx:missing', '%s hardpoints have no %s', c{1}, R(k).path);
        end
        if strcmp(R(k).kind, 'direction'), units = 'unit vector'; else, units = 'mm'; end
        rows(end+1, :) = {R(k).desc, p(1), p(2), p(3), [pre R(k).path], R(k).kind, units, note}; %#ok<AGROW>
        ax = 'XYZ';
        for a = 1:3
            vars(end+1, :) = {sprintf('%s_%s', R(k).var, ax(a)), ax(a), p(a), R(k).desc}; %#ok<AGROW>
        end
    end
end
T = cell2table(rows, 'VariableNames', {'Hardpoint Description', 'X (mm)', 'Y (mm)', 'Z (mm)', 'Suite field', 'Kind', 'Units', 'Note'});
V = cell2table(vars, 'VariableNames', {'Solidworks Global Variable', 'Axis', 'Value', 'Hardpoint Description'});
% ---- the team's own variables, with the sketch-consistency check ----
VM = teamVariableMap(); tv = cell(0, 5); checks = {};
desc = T.("Hardpoint Description"); XYZ = [T.("X (mm)") T.("Y (mm)") T.("Z (mm)")];
for k = 1:numel(VM)
    ai = find('XYZ' == VM(k).axis);
    vals = nan(1, numel(VM(k).descs));
    for j = 1:numel(VM(k).descs)
        i = find(strcmp(desc, VM(k).descs{j}), 1);
        if ~isempty(i), vals(j) = XYZ(i, ai); end
    end
    if VM(k).abs, shown = abs(vals); else, shown = vals; end
    chk = '';
    if any(isnan(vals))
        chk = 'point not in this geometry';
    elseif max(shown) - min(shown) > 1
        chk = sprintf('CHECK: the sketch shares one %s dimension between %s but this geometry needs %s', VM(k).axis, strjoin(VM(k).descs, ' / '), mat2str(round(shown, 2)));
        checks{end+1} = sprintf('%s: %s', VM(k).name, chk); %#ok<AGROW>
    end
    tv(end+1, :) = {VM(k).name, VM(k).axis, round(mean(shown, 'omitnan'), 3), strjoin(VM(k).descs, ' / '), chk}; %#ok<AGROW>
end
TV = cell2table(tv, 'VariableNames', {'Solidworks Global Variable', 'Axis', 'Value(mm)', 'Dimensions', 'Check'});
geo = deriveVehicleGeometry(hpF, hpR);
veh = {
    'Wheelbase (mm)', geo.wheelbase
    'Track front (mm)', geo.trackFront
    'Track rear (mm)', geo.trackRear
    'Tyre static radius (mm)', hpF.wheel.staticRadius
    'Static camber front (deg)', hpF.wheel.staticCamber0
    'Static camber rear (deg)', hpR.wheel.staticCamber0
    'Rack travel lock-to-lock (mm)', car.steering.rackTravel_mm
    'Frame', 'X rearward +, Y to the LEFT +, Z up from ground at static ride; LEFT corners exported (mirror Y for the right side)'
    'Team Variables sheet', sprintf('%d of %d sketch dimensions need a CHECK (see that sheet)', numel(checks), numel(VM))
    'Exported', char(datetime('now'))
    'Exported by', 'FSAE_SimSuite hardpointsToXlsx'
    };
Vh = cell2table(veh, 'VariableNames', {'Item', 'Value'});
BS = bothSidesTable(T, hpF, hpR);
if isfile(file), delete(file); end
writetable(T, file, 'Sheet', 'Coordinates');
writetable(TV, file, 'Sheet', 'Team Variables');
writetable(V, file, 'Sheet', 'Global Variables');
writetable(BS, file, 'Sheet', 'Both Sides');
writetable(Vh, file, 'Sheet', 'Vehicle');
out = struct('file', file, 'coordinates', T, 'teamVariables', TV, 'variables', V, 'bothSides', BS, 'checks', {checks});
end

function BS = bothSidesTable(T, hpF, hpR)
% left corners as designed, right corners mirrored; directions are not
% mirrored into points, the rocker axis goes out as two points instead
isPoint = ~strcmp(T.Kind, 'direction');
desc = T.("Hardpoint Description")(isPoint);
P = [T.("X (mm)")(isPoint), T.("Y (mm)")(isPoint), T.("Z (mm)")(isPoint)];
for c = {{'Front', hpF}, {'Rear', hpR}}
    hp = c{1}{2};
    if isfield(hp, 'bellcrank')
        u = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir); piv = hp.bellcrank.pivot(:)';
        desc = [desc; {[c{1}{1} ' Rocker Pivot Axis Point 1']; [c{1}{1} ' Rocker Pivot Axis Point 2']}]; %#ok<AGROW>
        P = [P; piv - 20 * u; piv + 20 * u]; %#ok<AGROW>
    end
end
n = numel(desc);
side = [repmat({'Left'}, n, 1); repmat({'Right'}, n, 1)];
PP = round([P; P .* [1 -1 1]], 2);
BS = table(side, [desc; desc], PP(:, 1), PP(:, 2), PP(:, 3), 'VariableNames', {'Side', 'Hardpoint Description', 'X (mm)', 'Y (mm)', 'Z (mm)'});
end

function [p, ok, note] = pointOf(hp, path)
% resolve a mapping path on the hp struct; 'member.axis:front|rear' derives
% the inboard leg point from the pivot axis (ordered by X: front = smaller X)
ok = true; p = [NaN NaN NaN]; note = '';
if contains(path, '.axis:')
    parts = split(path, '.axis:'); m = parts{1}; which = parts{2};
    if ~isfield(hp, m), ok = false; return, end
    s = hp.(m);
    spread = getfield_or(s, 'legSpread', 70);
    dirn = s.axisDir(:).' / norm(s.axisDir);
    if dirn(1) < 0, dirn = -dirn; end                        % +X so that 'front' is the smaller X
    if strcmp(which, 'front'), p = s.axisPoint(:).' - 0.5 * spread * dirn; else, p = s.axisPoint(:).' + 0.5 * spread * dirn; end
    if abs(spread - 70) < 1e-9, note = 'leg spacing 70 mm is the solver placeholder (not a design): pick the real chassis pickup spacing along this axis'; end
    if isfield(s, 'legPoints')
        lp = s.legPoints; off = 0;
        for q = 1:size(lp, 1), d = lp(q, :) - s.axisPoint(:).'; off = max(off, norm(d - dot(d, dirn) * dirn)); end
        if off > 1, note = sprintf('%sdrawing legPoints sit %.0f mm off the kinematic axis; the axis points are exported', ternary(isempty(note), '', [note '; ']), off); end
    end
    return
end
parts = split(path, '.');
s = hp;
for k = 1:numel(parts)
    if ~isstruct(s) || ~isfield(s, parts{k}), ok = false; return, end
    s = s.(parts{k});
end
p = s(:).';
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
