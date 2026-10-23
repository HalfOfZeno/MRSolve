function [car, info] = hardpointsFromXlsx(file, car)
%HARDPOINTSFROMXLSX Read hardpoints back from a CAD spreadsheet (the file
% hardpointsToXlsx writes, or the team's hand-made Suspension
% Hardpoints.xlsx) into car.geometry.hpFront / hpRear.
%
%   [car, info] = hardpointsFromXlsx(file)        onto carDefault()
%   [car, info] = hardpointsFromXlsx(file, car)   onto the given car
%
% Rows are matched by the 'Suite field' column when the sheet has one, else
% by the 'Hardpoint Description' text (case/space-insensitive, 'Center' =
% 'Centre') against hardpointRows. The two inboard wishbone leg rows rebuild
% the pivot axis: axisPoint = midpoint, axisDir = unit(rear - front),
% legSpread = distance (the 'Front' leg must have the smaller X - swapped
% with a warning otherwise; legPoints, where the corner had them, are set
% to the two points so the drawing agrees with the solver). Points not in
% the sheet keep the base car's values and are listed in info.kept; rows
% the suite does not know are listed in info.ignored; a member whose main
% points changed while its dependent points (pushrod on that wishbone,
% bellcrank, damper) were kept is listed in info.warnings.
%
% The team's sheet carries a second block, their SolidWorks global
% variables (columns 'Solidworks Global Variable' / 'Axis' / 'Value(mm)').
% It is NOT imported (the sketch dimensions are shared magnitudes), but it
% is checked against the coordinate block through cad/teamVariableMap.m:
% every disagreement over 1 mm is listed in info.variableMismatches and
% warned about - when this was written the two blocks disagreed on the
% tie-rod height by 110-133 mm, i.e. exactly the bump-steer variable.
% Any 'derived' results are dropped so the next carDerive re-solves the
% corners. Nothing else is validated here: run carDerive / checkRules.
if nargin < 2 || isempty(car), car = carDefault(); end
if ~isfile(file), error('hardpointsFromXlsx:noFile', 'File not found: %s', file); end
sheets = sheetnames(file);
if any(strcmpi(sheets, 'Coordinates')), T = readtable(file, 'Sheet', 'Coordinates', 'VariableNamingRule', 'preserve');
else, T = readtable(file, 'VariableNamingRule', 'preserve'); end
names = T.Properties.VariableNames;
iDesc = findCol(names, {'Hardpoint Description', 'Description', 'Hardpoint'});
iX = findCol(names, {'X (mm)', 'X'}); iY = findCol(names, {'Y (mm)', 'Y'}); iZ = findCol(names, {'Z (mm)', 'Z'});
iField = findCol(names, {'Suite field'});
if isempty(iDesc) || isempty(iX) || isempty(iY) || isempty(iZ)
    error('hardpointsFromXlsx:columns', 'Need columns Hardpoint Description, X (mm), Y (mm), Z (mm); found: %s', strjoin(names, ', '));
end
desc = string(T{:, iDesc}); xyz = [num(T{:, iX}) num(T{:, iY}) num(T{:, iZ})];
if ~isempty(iField), fld = string(T{:, iField}); else, fld = strings(height(T), 1); end
info = struct('matched', {{}}, 'kept', {{}}, 'ignored', {{}}, 'warnings', {{}}, 'variableMismatches', {{}}, 'file', file);
used = false(height(T), 1);
for c = {'front', 'rear'}
    if strcmp(c{1}, 'front'), hp = car.geometry.hpFront; pre = 'hpFront.'; else, hp = car.geometry.hpRear; pre = 'hpRear.'; end
    R = hardpointRows(c{1});
    legs = struct(); changed = {};
    for k = 1:numel(R)
        key = [pre R(k).path];
        i = find(strcmpi(strtrim(fld), key), 1);
        if isempty(i), i = find(norm_(desc) == norm_(R(k).desc), 1); end
        if isempty(i)
            if ~R(k).optional || hasPath(hp, R(k).path), info.kept{end+1} = key; end
            continue
        end
        p = xyz(i, :);
        if any(~isfinite(p)), error('hardpointsFromXlsx:nan', 'Row "%s" has a non-numeric coordinate', desc(i)); end
        used(i) = true; info.matched{end+1} = key;
        if contains(R(k).path, '.axis:')
            parts = split(R(k).path, '.axis:'); legs.(parts{1}).(parts{2}) = p; changed{end+1} = parts{1}; %#ok<AGROW>
        elseif strcmp(R(k).kind, 'direction')
            hp = setPath(hp, R(k).path, p / norm(p));
        else
            hp = setPath(hp, R(k).path, p); changed{end+1} = strtok(R(k).path, '.'); %#ok<AGROW>
        end
    end
    % rebuild the wishbone pivot axes from the two leg points
    for m = fieldnames(legs).'
        L = legs.(m{1});
        if ~isfield(L, 'front') || ~isfield(L, 'rear')
            error('hardpointsFromXlsx:legs', '%s %s wishbone: need BOTH inboard (Front) and (Rear) rows', c{1}, m{1});
        end
        if L.front(1) > L.rear(1)
            info.warnings{end+1} = sprintf('%s %s wishbone: the (Front) leg has the larger X (%.1f > %.1f) - swapped (X is rearward positive)', c{1}, m{1}, L.front(1), L.rear(1));
            tmp = L.front; L.front = L.rear; L.rear = tmp;
        end
        d = L.rear - L.front; sp = norm(d);
        if sp < 1, error('hardpointsFromXlsx:legs', '%s %s wishbone inboard points coincide', c{1}, m{1}); end
        hp.(m{1}).axisPoint = 0.5 * (L.front + L.rear);
        hp.(m{1}).axisDir = d / sp;
        hp.(m{1}).legSpread = sp;
        if isfield(hp.(m{1}), 'legPoints'), hp.(m{1}).legPoints = [L.front; L.rear]; end
    end
    % dependent points kept while their parent member moved
    changed = unique(changed);
    keptHere = info.kept(startsWith(info.kept, pre));
    dep = {'pushrod.inboardOnArm', 'bellcrank.pivot', 'bellcrank.pushrodArmPoint0', 'bellcrank.damperArmPoint0', 'damper.chassisPoint', 'wheel.center0'};
    if any(ismember({'upper', 'lower', 'tie'}, changed))
        keptDep = dep(ismember(strcat(pre, dep), keptHere));
        if ~isempty(keptDep)
            info.warnings{end+1} = sprintf('%s: wishbone / tie-rod points imported but %s kept from the base car - check they still belong to this geometry', c{1}, strjoin(keptDep, ', '));
        end
    end
    if strcmp(c{1}, 'front'), car.geometry.hpFront = hp; else, car.geometry.hpRear = hp; end
end
info.ignored = cellstr(desc(~used & desc ~= ""));
% ---- the team's SolidWorks variable block: consistency check against the coordinates ----
iVar = findCol(names, {'Solidworks Global Variable', 'Global Variable', 'Variable'});
iVal = findCol(names, {'Value(mm)', 'Value (mm)', 'Value'});
if ~isempty(iVar) && ~isempty(iVal)
    vn = string(T{:, iVar}); vv = num(T{:, iVal}); VM = teamVariableMap();
    for k = 1:numel(VM)
        i = find(strcmpi(strtrim(vn), VM(k).name), 1);
        if isempty(i) || ~isfinite(vv(i)), continue, end
        ai = find('XYZ' == VM(k).axis);
        for j = 1:numel(VM(k).descs)
            r = find(norm_(desc) == norm_(VM(k).descs{j}), 1);
            if isempty(r), continue, end
            coord = xyz(r, ai); if VM(k).abs, coord = abs(coord); end
            if abs(abs(vv(i)) - abs(coord)) > 1
                info.variableMismatches{end+1} = sprintf('%s = %.2f but "%s" %s = %.2f in the coordinate block', VM(k).name, vv(i), VM(k).descs{j}, VM(k).axis, xyz(r, ai));
            end
        end
    end
    if ~isempty(info.variableMismatches)
        warning('hardpointsFromXlsx:variableBlock', 'The sheet''s SolidWorks variable block disagrees with its coordinate block (%d mismatches over 1 mm; the COORDINATES were imported):\n  %s', ...
            numel(info.variableMismatches), strjoin(info.variableMismatches, newline + "  "));
    end
end
if ~isempty(info.warnings), warning('hardpointsFromXlsx:check', '%s', strjoin(info.warnings, newline)); end
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end

function i = findCol(names, cands)
i = [];
for k = 1:numel(cands)
    j = find(strcmpi(strtrim(names), cands{k}), 1);
    if ~isempty(j), i = j; return, end
end
end

function v = num(col)
if isnumeric(col), v = double(col(:)); else, v = str2double(string(col(:))); end
end

function s = norm_(s)
s = lower(regexprep(string(s), ['[\s\-_()' char(160) char(8211) char(8212) ']'], ''));
s = replace(s, 'center', 'centre');
end

function tf = hasPath(hp, path)
if contains(path, '.axis:'), parts = split(path, '.axis:'); tf = isfield(hp, parts{1}); return, end
parts = split(path, '.'); s = hp; tf = true;
for k = 1:numel(parts)
    if ~isstruct(s) || ~isfield(s, parts{k}), tf = false; return, end
    s = s.(parts{k});
end
end

function hp = setPath(hp, path, v)
parts = split(path, '.');
hp = setfield(hp, parts{:}, v(:).'); %#ok<SFLD>
end
