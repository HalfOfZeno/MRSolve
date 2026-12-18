function out = stageFrameStructure(spec, in, rc)
%STAGEFRAMESTRUCTURE Stage 'Frame structure record' (20 Nov 2026): IMPORTS a finished frame sizing record and its CAD
% pack into a run record for the dashboard page pageStructure. It never sizes, solves or scores: every number is read
% from the files below (the sizing job that made them is named in the record, e.g. runs/_dev/mrq/done/c046.m).
%
%   def = stageFrameStructure()               stage definition
%   out = stageFrameStructure(spec, in, rc)   run it
%
% READS (stage options; defaults are the frame r6.2 shadow locations until the frame is promoted to data/car/MR003)
%   .frameFile        r6p2_final.mat: ONE struct (r62) with .Ms (analysis model) .o.Q (strength result: 14 load cases,
%                     util / butil / utilEnd / utilTip per element and case, table, gtable) .R / .Rn (torsion, engine in
%                     / out) and, when present, .Me (export model) .tubeKg .hot .name
%   .skeletonFile     the skeleton export CSV (META, PARAM, POINT, LINK, HOOP, MEMBER, TAB, GUSSET rows)
%   .membersFile      member list CSV written from the export model (cross-check only; '' = skip)
%   .tabsFile         tabs.csv (one row per pickup tab and side); .pickupLoadsFile pickup_loads_by_case.csv;
%                     .tabsDocFile tabs.md                                            ('' = skip, each)
%   .mountPointsFile  engine_diff_points.csv; .mountDocFile engine_diff_mounts.md     ('' = skip, each)
%   .scoreFile        the score run's text record (shown word for word; '' = skip)
%   .consoleFile      console record of the sizing job (lines with 'FINAL' or 'clearance' are kept word for word; the
%                     frame-to-engine clearance of this frame exists nowhere else; '' = skip)
% DERIVED here (algebra on stored values, each tagged in out): the element list of the export model (bfeBuild of the
%   stored model: geometry only, no solve), the tube density (stored tube mass / sum of A L of that model) and with it
%   the mass per element, per tube size and per class; the element masses add up to the stored tube mass exactly.
% OUTPUT out: .specId .specHash .frame .files .exportModel .allow .cases .el .caseUtil .caseTip .caseBuck .context
%   .nodes .mass .K .triangulation .skeleton .tabs .pickupLoads .mounts .docs .score .console .crossCheck .record
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the frame record');
L = load(in.files.frame); fn = fieldnames(L);
if numel(fn) ~= 1 || ~isstruct(L.(fn{1}))
    error('MRSolve:frameStructure:record', 'Frame record %s must hold one struct (found: %s).', in.files.frame, strjoin(fn, ', '));
end
r = L.(fn{1});
for f = {'Ms', 'o', 'R', 'Rn'}
    if ~isfield(r, f{1}), error('MRSolve:frameStructure:record', 'Frame record %s.%s is missing.', fn{1}, f{1}); end
end
Q = r.o.Q; gt = Q.gtable; qt = Q.table;
if isfield(r, 'Me')
    Me = r.Me; exportModel = sprintf('%s.Me (the record''s export model)', fn{1});
else
    Me = r.Ms; Me.members = Me.members(~ismember(Me.members.cls, {'plate', 'engine'}), :);
    exportModel = sprintf('%s.Ms without its plate / engine rows (the record has no export model)', fn{1});
end
Fe = bfeBuild(Me);                                   % geometry and sections of the stored model: no solve
lab = Fe.lab(:); n = numel(lab);
[tf, iq] = ismember(lab, Q.lab(:));
if ~all(tf), error('MRSolve:frameStructure:labels', '%d export elements have no strength row (first: %s).', nnz(~tf), lab{find(~tf, 1)}); end
[~, it] = ismember(lab, qt.member);
if any(it == 0), error('MRSolve:frameStructure:labels', 'Q.table has no row for %s.', lab{find(it == 0, 1)}); end
if ~isequal(gt.member(:), Q.lab(:)), error('MRSolve:frameStructure:labels', 'Q.gtable and Q.lab are not in the same order.'); end
rc.progress(0.3, sprintf('%d elements, %d load cases', n, numel(Q.cases)));

% ------------------------------------------------------------------------------------------------- elements
el = struct();
el.label = lab; el.cls = Fe.cls(:); el.tube = Fe.tube(:);
el.D = Fe.D(:); el.t = Fe.t(:); el.L = Fe.L(:); el.area = Fe.A(:);
el.A = Q.X(Q.E(iq, 1), :); el.B = Q.X(Q.E(iq, 2), :);
el.nodeA = reshape(Fe.names(Fe.E(:, 1)), [], 1); el.nodeB = reshape(Fe.names(Fe.E(:, 2)), [], 1);
el.util = gt.util(iq); el.utilG = gt.utilG(iq); el.hotEnds = gt.hotEnds(iq); el.status = gt.status(iq);
el.utilCase = qt.utilCase(it); el.buckling = qt.buckling(it); el.bucklingCase = qt.bucklingCase(it);
el.Nmax_N = qt.Nmax_N(it); el.Mmax_Nm = qt.Mmax_Nm(it);
el.utilEnd = max(Q.utilEnd(iq, :, :), [], 3);
[el.kShare, el.kAxial, el.kBending, el.kTorsion] = shareOf(r.R.members, lab);
el.kShareEngineOut = shareOf(r.Rn.members, lab);
dA = max(abs(Fe.X(Fe.E(:, 1), :) - el.A), [], 'all'); dB = max(abs(Fe.X(Fe.E(:, 2), :) - el.B), [], 'all');
cc = struct('check', sprintf('node coordinates: export model against the strength result, %d elements', n), ...
    'value', max(dA, dB), 'unit', 'mm', 'ok', max(dA, dB) < 1e-6);

% the elements of the strength model that are not frame tubes (engine tie, plate / link stand-ins): drawing context
io = find(~ismember(Q.lab(:), lab));
if isfield(Q, 'role'), ro = reshape(Q.role(io), [], 1); else, ro = repmat({''}, numel(io), 1); end
context = struct('label', {Q.lab(io)}, 'role', {ro}, 'A', Q.X(Q.E(io, 1), :), 'B', Q.X(Q.E(io, 2), :));

% ------------------------------------------------------------------------------------------------- mass
mass = struct('tube_kg', NaN, 'density_kgPerMm3', NaN, 'source', '', 'bySize', [], 'byClass', [], ...
    'analysisByTube', tabStruct(r.Rn, 'massByTube'), 'analysisWithEngine', tabStruct(r.R, 'massByTube'));
el.mass_kg = nan(n, 1);
if isfield(r, 'tubeKg')
    mass.tube_kg = r.tubeKg; mass.density_kgPerMm3 = r.tubeKg / sum(Fe.A(:) .* Fe.L(:));
    mass.source = sprintf('%s.tubeKg; density DERIVED = tubeKg / sum(A L) of the export model', fn{1});
    el.mass_kg = mass.density_kgPerMm3 * Fe.A(:) .* Fe.L(:);
end
mass.bySize = groupRows(el.tube, el, r.Ms.tubes);
mass.byClass = groupRows(el.cls, el, []);
if isfield(r, 'hot'), mass.hotEnds = r.hot; else, mass.hotEnds = NaN; end

% ------------------------------------------------------------------------------------------------- stiffness, checks
% r6.2 records come from bfeSolveTorsion (split, warn, views, pickupTest); r6.3b (r63b) from mhbTorsion (no split / views /
% pickupTest): what a record does not hold stays empty / NaN here and on the page
K = struct('engineIn_NmPerDeg', r.R.K, 'engineOut_NmPerDeg', r.Rn.K, 'splitIn', reshape(fieldOr(r.R, 'split', NaN), 1, []), 'splitOut', reshape(fieldOr(r.Rn, 'split', NaN), 1, []), ...
    'zeroModesIn', fieldOr(r.R, 'zeroModes', NaN), 'zeroModesOut', fieldOr(r.Rn, 'zeroModes', NaN), 'source', sprintf('%s.R.K / %s.Rn.K (torsion solve of the sizing record, energy definition)', fn{1}, fn{1}));
tri = struct('views', struct('name', {}, 'mechanisms', {}, 'free', {}), 'pickupTest', [], 'warn', {reshape(cellstr(fieldOr(r.R, 'warn', {})), 1, [])});
if isfield(r.R, 'views')
    vn = fieldnames(r.R.views);
    for k = 1:numel(vn)
        fr = ''; if isfield(r.R, 'viewFree') && isfield(r.R.viewFree, vn{k}), fr = r.R.viewFree.(vn{k}); end
        tri.views(end + 1) = struct('name', vn{k}, 'mechanisms', r.R.views.(vn{k}), 'free', fr);
    end
end
if isfield(r.R, 'pickupTest'), tri.pickupTest = table2struct(r.R.pickupTest); end

% ------------------------------------------------------------------------------------------------- the CAD pack
rc.progress(0.5, 'reading the skeleton, tabs and mounts');
S = slSkeletonRead(in.files.skeleton);
if ~isempty(in.files.members)
    Tm = readtable(in.files.members, 'TextType', 'char', 'Delimiter', ',');
    [tfm, im] = ismember(lab, Tm.member);
    ok = all(tfm) && height(Tm) == n;
    dL = NaN; if all(tfm), dL = max(abs(Tm.L_mm(im) - round(el.L, 1))); ok = ok && isequal(Tm.tube(im), el.tube) && dL < 0.051; end
    cc(end + 1) = struct('check', sprintf('export model rebuilt here against the member list file (%d rows): largest length difference', height(Tm)), ...
        'value', dL, 'unit', 'mm', 'ok', ok);
end
tabs = table(); pick = table(); mp = table(); docs = struct('doc', {}, 'section', {}, 'sub', {}, 'columns', {}, 'rows', {});
if ~isempty(in.files.tabs), tabs = readtable(in.files.tabs, 'TextType', 'char', 'Delimiter', ',', 'VariableNamingRule', 'preserve'); end
if ~isempty(in.files.pickupLoads), pick = readtable(in.files.pickupLoads, 'TextType', 'char', 'Delimiter', ',', 'VariableNamingRule', 'preserve'); end
if ~isempty(in.files.mountPoints), mp = readtable(in.files.mountPoints, 'TextType', 'char', 'Delimiter', ',', 'VariableNamingRule', 'preserve'); end
for d = {'tabsDoc', 'mountDoc'}
    f = in.files.(d{1}); if isempty(f), continue, end
    M = slMdRead(f); [~, nm, ex] = fileparts(f);
    for k = 1:numel(M.tables)
        docs(end + 1) = struct('doc', [nm ex], 'section', M.tables(k).section, 'sub', M.tables(k).sub, ...
            'columns', {M.tables(k).columns}, 'rows', {M.tables(k).rows}); %#ok<AGROW>
    end
end
score = {}; if ~isempty(in.files.score), score = nonEmptyLines(in.files.score); end
console = {};
if ~isempty(in.files.console)
    c = nonEmptyLines(in.files.console); console = c(contains(c, {'FINAL', 'clearance'}));
end
if isfield(r, 'tubeKg')
    v = leadingNumber(metaText(S, 'tube_kg'));
    cc(end + 1) = struct('check', 'tube mass: frame record against the skeleton META row tube_kg (2 decimals)', ...
        'value', r.tubeKg - v, 'unit', 'kg', 'ok', abs(r.tubeKg - v) < 0.0051);
end

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.frame = metaText(S, 'frame'); if isempty(out.frame) && isfield(r, 'name'), out.frame = r.name; end
out.recordVar = fn{1};
out.files = structfun(@(f) relName(f, rc.codeRoot), in.files, 'UniformOutput', false);
out.exportModel = exportModel;
out.allow = Q.allow;
out.cases = struct('name', reshape(Q.cases, 1, []), 'kind', reshape(Q.kind, 1, []), 'residualRel', num2cell(Q.residualRel(:)'));
out.el = el;
out.caseUtil = Q.util(iq, :); out.caseTip = Q.utilTip(iq, :); out.caseBuck = Q.butil(iq, :);
out.context = context;
out.nodes = struct('name', {reshape(Fe.names, [], 1)}, 'X', Fe.X);
out.tubes = r.Ms.tubes;
out.mass = mass; out.K = K; out.triangulation = tri;
out.skeleton = S;
out.tabs = tabs; out.pickupLoads = pick; out.mounts = mp; out.docs = docs;
out.score = score; out.console = console;
out.crossCheck = cc;
% the sizing record's own verdict; a record without these fields (r63b) gets them counted here from its strength table
failN = fieldOr(r.o, 'fail', NaN); if isnan(failN), failN = nnz(strcmp(el.status, 'FAIL')); end
worst = fieldOr(r.o, 'worst', NaN); if isnan(worst), worst = max(el.utilG); end
out.record = struct('fail', failN, 'worstUtilG', worst, 'passes', fieldOr(r.o, 'passes', NaN), 'chain_N', fieldOr(Q, 'chain_N', NaN), ...
    'sizerTube_kg', fieldOr(r.o, 'tube_kg', NaN), 'topology', char(fieldOr(r.Ms, 'topology', '')), 'gussetEnds', fieldOr(r.o, 'nGusset', NaN));
rc.progress(1, 'done');
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'frameStructure';
def.deps = {'fn:bfeBuild', 'fn:slSkeletonRead', 'fn:slMdRead'};
def.needs = {};
def.options = {'frameFile', 'skeletonFile', 'membersFile', 'tabsFile', 'pickupLoadsFile', 'tabsDocFile', 'mountPointsFile', ...
    'mountDocFile', 'scoreFile', 'consoleFile'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
d = fullfile(rc.codeRoot, 'runs', '_dev'); c = fullfile(d, 'cadpack');
f = struct('frame', opt(sopts, 'frameFile', fullfile(d, 'frame2', 'r6p2_final.mat')), ...
    'skeleton', opt(sopts, 'skeletonFile', fullfile(c, 'frame', 'MR003_frame_r6p2_skeleton.csv')), ...
    'members', opt(sopts, 'membersFile', fullfile(c, 'frame', 'MR003_frame_r6p2_members.csv')), ...
    'tabs', opt(sopts, 'tabsFile', fullfile(c, 'tabs_r6p2', 'tabs.csv')), ...
    'pickupLoads', opt(sopts, 'pickupLoadsFile', fullfile(c, 'tabs_r6p2', 'pickup_loads_by_case.csv')), ...
    'tabsDoc', opt(sopts, 'tabsDocFile', fullfile(c, 'tabs_r6p2', 'tabs.md')), ...
    'mountPoints', opt(sopts, 'mountPointsFile', fullfile(c, 'engine_diff', 'engine_diff_points.csv')), ...
    'mountDoc', opt(sopts, 'mountDocFile', fullfile(c, 'engine_diff', 'engine_diff_mounts.md')), ...
    'score', opt(sopts, 'scoreFile', fullfile(c, 'score_MR003A_r6p2_both.txt')), ...
    'console', opt(sopts, 'consoleFile', fullfile(d, 'mrq', 'out', 'c047.txt')));
need = struct2cell(f)'; need = need(~cellfun(@isempty, need));
for k = 1:numel(need)
    if ~isfile(need{k}), error('MRSolve:frameStructure:file', 'Input file not found: %s', need{k}); end
end
in = struct('files', f);
key = struct('files', slHashFiles(need, rc.codeRoot));
end

function g = gate(out)
% an import: the gate says whether the record was read whole and agrees with its own files; the frame's verdict is
% the sizing record's and is quoted in the message
ok = all([out.crossCheck.ok]);
bad = out.crossCheck(~[out.crossCheck.ok]);
w = arrayfun(@(c) sprintf('cross-check failed: %s (%g %s)', c.check, c.value, c.unit), bad, 'UniformOutput', false);
msg = sprintf('frame %s imported: %d elements, %d load cases; sizing record: %d failing members, worst utilG %.3f, K %.0f / %.0f N m/deg (engine in / out)', ...
    out.frame, numel(out.el.label), numel(out.cases), out.record.fail, out.record.worstUtilG, out.K.engineIn_NmPerDeg, out.K.engineOut_NmPerDeg);
g = struct('pass', ok, 'message', msg, 'metrics', struct('nElements', numel(out.el.label), 'crossChecks', numel(out.crossCheck)), ...
    'warnings', {reshape(w, 1, [])});
end

function s = summary(out)
s = struct('specId', out.specId, 'frame', out.frame, 'nElements', numel(out.el.label), 'tube_kg', out.mass.tube_kg, ...
    'K_NmPerDeg', out.K.engineIn_NmPerDeg, 'K_engineOut_NmPerDeg', out.K.engineOut_NmPerDeg, ...
    'failingMembers', out.record.fail, 'worstUtilG', out.record.worstUtilG, 'nGussetRows', numel(out.skeleton.gusset), ...
    'nTabRows', height(out.tabs));
end

% ------------------------------------------------------------------------------------------------- helpers
function [share, ax, be, to] = shareOf(T, lab)
% strain-energy share per member (bfeSolveTorsion / mhbTorsion members table); a column the table lacks stays NaN
n = numel(lab); share = nan(n, 1); ax = share; be = share; to = share;
if ~istable(T) || ~ismember('member', T.Properties.VariableNames), return, end
[tf, i] = ismember(lab, T.member); v = T.Properties.VariableNames;
if ismember('share', v), share(tf) = T.share(i(tf)); end
if ismember('axial', v), ax(tf) = T.axial(i(tf)); end
if ismember('bending', v), be(tf) = T.bending(i(tf)); end
if ismember('torsion', v), to(tf) = T.torsion(i(tf)); end
end

function s = tabStruct(R, f)
if isfield(R, f) && istable(R.(f)), s = table2struct(R.(f)); else, s = struct([]); end
end

function v = fieldOr(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end

function G = groupRows(key, el, tubes)
[u, ~, j] = unique(key, 'stable');
G = struct('name', {}, 'OD_mm', {}, 'wall_mm', {}, 'nElements', {}, 'length_m', {}, 'mass_kg', {});
for k = 1:numel(u)
    q = j == k; od = NaN; wl = NaN;
    if isstruct(tubes) && isfield(tubes, u{k}), od = tubes.(u{k})(1); wl = tubes.(u{k})(2); end
    G(end + 1) = struct('name', u{k}, 'OD_mm', od, 'wall_mm', wl, 'nElements', nnz(q), 'length_m', sum(el.L(q)) / 1000, ...
        'mass_kg', sum(el.mass_kg(q))); %#ok<AGROW>
end
end

function t = metaText(S, key)
k = find(strcmp({S.meta.key}, key), 1);
if isempty(k), t = ''; else, t = S.meta(k).text; end
end

function v = leadingNumber(t)
t = regexprep(char(t), '^[\s"'']+', '');   % META text keeps the CSV quote when the value holds a comma (22 Nov 2026)
v = sscanf(t, '%f', 1); if isempty(v), v = NaN; end
end

function c = nonEmptyLines(f)
c = cellstr(readlines(f, 'Encoding', 'UTF-8')); c = c(~cellfun(@(s) isempty(strtrim(s)), c)); c = reshape(c, 1, []);
end

function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
