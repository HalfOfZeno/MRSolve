function V = viewCornersPack(out)
%VIEWCORNERSPACK View payload of stage 'cornersPack' (stageCornersPack), schema 1 (20 Nov 2026): what the Corners &
% kinematics page draws.
%
%   V = viewCornersPack(out)
% V (mm, deg; car frame: X rearward from the front axle, Y left, Z up)
%   .schema 1 .stage .specId .specHash .label .files
%   .points    hardpoints of both sides from the skeleton (groups WHEEL PICKUP OUTBOARD ACTUATION): name group xyz axle
%   .links     name group ('SUSPENSION' | 'ACTUATION') A B (n x 3 end points) axle
%   .frame     A B (frame tube centre-lines of the skeleton: MEMBER rows and HOOP polygons)
%   .kin       struct array: metric front rear          corner metrics of the two corner runs (text, as stored)
%   .act       struct array: metric front rear          actuation metrics of the check (motion ratio, progression, ...)
%   .clear     struct array: item front rear frontOld rearOld    clearance check on the real frame tubes; Old = the
%              previous corners on the same rows
%   .moved     struct array: name old new moved_mm      .axes  rocker axes old / new
%   .num       numbers the page compares between runs: .motionRatio .progression .usableTravel [front rear]
%   .cv        rear half shaft over the wheel travel (travel_mm inboard_deg outboard_deg plunge_mm limits ...) or []
%   .recheck   frame-rule re-check table at the solved stations (as stored) .recheckSource
%   .summary   struct array: quantity value unit source
%   .docs      tables of the actuation note
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'cornersPack', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'label', out.label, 'files', out.files);
S = out.skeleton; P = S.point; pn = {P.name};
keep = ismember({P.group}, {'WHEEL', 'PICKUP', 'OUTBOARD', 'ACTUATION'});
X = vertcat(P.xyz);
V.points = struct('name', {reshape(pn(keep), [], 1)}, 'group', {reshape({P(keep).group}, [], 1)}, 'xyz', X(keep, :), ...
    'axle', {axleOf(pn(keep))});
Lk = S.link; nL = numel(Lk); A = nan(nL, 3); B = nan(nL, 3);
for k = 1:nL, A(k, :) = pointOf(P, pn, Lk(k).a); B(k, :) = pointOf(P, pn, Lk(k).b); end
V.links = struct('name', {reshape({Lk.name}, [], 1)}, 'group', {reshape({Lk.group}, [], 1)}, 'A', A, 'B', B, 'axle', {axleOf({Lk.name})});
FA = zeros(0, 3); FB = zeros(0, 3);
for k = 1:numel(S.member), FA(end + 1, :) = pointOf(P, pn, S.member(k).a); FB(end + 1, :) = pointOf(P, pn, S.member(k).b); end %#ok<AGROW>
for k = 1:numel(S.hoop)
    nd = S.hoop(k).nodes;
    for j = 1:numel(nd) - 1, FA(end + 1, :) = pointOf(P, pn, nd{j}); FB(end + 1, :) = pointOf(P, pn, nd{j + 1}); end %#ok<AGROW>
end
V.frame = struct('A', FA, 'B', FB);

ax = out.axle;
V.axles = struct('name', {ax.name}, 'label', {ax.label});
V.kin = sideBySide(ax(1).metrics, ax(2).metrics, struct(), struct());
V.kin = rmfield(V.kin, {'frontOld', 'rearOld'});
V.act = sideBySide(ax(1).actuation, ax(2).actuation, struct(), struct());
V.act = rmfield(V.act, {'frontOld', 'rearOld'});
V.clear = sideBySide(ax(1).clear, ax(2).clear, ax(1).clearOld, ax(2).clearOld);
V.linkGaps = sideBySide(ax(1).links, ax(2).links, struct(), struct());
V.linkGaps = rmfield(V.linkGaps, {'frontOld', 'rearOld'});
V.moved = out.moved; V.movedCols = out.movedCols; V.axes = out.axes;
V.num = struct('motionRatio', [num(ax(1).actuation, 'motionRatio'), num(ax(2).actuation, 'motionRatio')], ...
    'progression', [num(ax(1).actuation, 'progression'), num(ax(2).actuation, 'progression')], ...
    'usableTravel', [num(ax(1).actuation, 'usableTravel'), num(ax(2).actuation, 'usableTravel')], ...
    'pivotLoadRatio', [num(ax(1).actuation, 'pivotLoadRatio'), num(ax(2).actuation, 'pivotLoadRatio')]);
V.cv = out.cv; V.recheck = safeTable(out.recheck); V.recheckSource = out.recheckSource;
V.docs = out.docs;

rows = {};
for a = 1:numel(ax)
    r = ax(a).run; c = ax(a).clear; nm = sprintf('%s %s', ax(a).name, ax(a).label);
    rows(end + 1, :) = {[nm ': corner run'], r.runId, '', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': run status (the gate line is the whole car''s, see the next row)'], r.status, '', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': gate message of the run'], r.gateMessage, '', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': solver feasible / worst row'], sprintf('%g / %.2g', r.solveFeasible, r.solveGMax), '', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': independent check, rows / violated / worst'], sprintf('%d / %d / %.2g (%s)', c.nRows, c.nViolated, c.gMax, c.worstRow), '', out.files.hp}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': direct score of the run, uncapped'], r.directUncapped, 'points', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': direct score of the run, capped'], r.directCapped, 'points', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': score before (layout pick), uncapped / capped'], sprintf('%.2f / %.2f', r.beforeUncapped, r.beforeCapped), 'points', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': scoring context of the run'], r.directCtx, '', out.files.verify}; %#ok<AGROW>
    rows(end + 1, :) = {[nm ': solve time'], r.time_s, 's', out.files.verify}; %#ok<AGROW>
end
f = fieldnames(out.runs);
for k = 1:numel(f)
    v = out.runs.(f{k}); if ~(ischar(v) || isstring(v)), continue, end
    rows(end + 1, :) = {sprintf('record note: %s', f{k}), char(v), '', out.files.hp}; %#ok<AGROW>
end
for k = 1:numel(out.crossCheck)
    x = out.crossCheck(k);
    rows(end + 1, :) = {['import cross-check: ' x.check], x.value, x.unit, 'this import'}; %#ok<AGROW>
end
V.summary = cell2struct(rows, {'quantity', 'value', 'unit', 'source'}, 2);
end

% ------------------------------------------------------------------------------------------------- helpers
function R = sideBySide(f, r, fo, ro)
% one row per field of the two axle structs (union, front order first); values as text
names = [fieldnames(f); setdiff(fieldnames(r), fieldnames(f), 'stable')];
R = struct('item', {}, 'front', {}, 'rear', {}, 'frontOld', {}, 'rearOld', {});
for k = 1:numel(names)
    n = names{k};
    v = {val(f, n), val(r, n), val(fo, n), val(ro, n)};
    if isstruct(v{1}) || isstruct(v{2}), continue, end          % nested records (host descriptions) are not table rows
    R(end + 1) = struct('item', n, 'front', txt(v{1}), 'rear', txt(v{2}), 'frontOld', txt(v{3}), 'rearOld', txt(v{4})); %#ok<AGROW>
end
end

function T = safeTable(T)
% a stored table made safe for a uitable: numeric / logical columns and cellstr columns stay, anything else becomes text
if ~istable(T) || isempty(T), T = table(); return, end
vn = T.Properties.VariableNames;
for k = 1:numel(vn)
    c = T.(vn{k});
    if ((isnumeric(c) || islogical(c)) && iscolumn(c)) || iscellstr(c), continue, end
    if isstring(c) && iscolumn(c), T.(vn{k}) = cellstr(c); continue, end
    if ~iscell(c), c = num2cell(c, 2); end
    T.(vn{k}) = cellfun(@txt, c(:, 1), 'UniformOutput', false);
end
end

function v = val(s, n)
if isstruct(s) && isfield(s, n), v = s.(n); else, v = []; end
end

function v = num(s, n)
if isstruct(s) && isfield(s, n) && isnumeric(s.(n)) && isscalar(s.(n)), v = double(s.(n)); else, v = NaN; end
end

function s = txt(v)
if isempty(v), s = '';
elseif ischar(v), s = v;
elseif isstring(v), s = char(strjoin(v, '; '));
elseif iscellstr(v), s = strjoin(v, '; ');
elseif islogical(v) && isscalar(v), if v, s = 'yes'; else, s = 'no'; end
elseif isnumeric(v) && isscalar(v)
    if isnan(v), s = 'NaN'; elseif isinf(v), s = tern(v > 0, 'Inf', '-Inf');
    elseif abs(v - round(v)) < 1e-9 && abs(v) < 1e9, s = sprintf('%d', round(v));
    elseif abs(v) < 1e-3, s = sprintf('%.2g', v); else, s = sprintf('%.4g', v); end
elseif isnumeric(v) || islogical(v), s = mat2str(double(v), 4);
else, s = sprintf('<%s>', class(v));
end
end

function p = pointOf(P, names, nm)
k = find(strcmp(names, nm), 1);
if isempty(k), p = [NaN NaN NaN]; else, p = P(k).xyz; end
end

function a = axleOf(names)
% front / rear from the hardpoint naming of the skeleton (F... / R... / T... steering = front)
a = cell(numel(names), 1);
for k = 1:numel(names)
    c = upper(names{k}(1));
    if c == 'R', a{k} = 'rear'; else, a{k} = 'front'; end
end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
