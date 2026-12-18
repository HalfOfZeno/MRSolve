function V = viewFrameStructure(out)
%VIEWFRAMESTRUCTURE View payload of stage 'frameStructure' (stageFrameStructure), schema 1 (20 Nov 2026): what the
% Structure page draws.
%
%   V = viewFrameStructure(out)
% V (mm, N, kg; car frame: X rearward from the front axle, Y left, Z up)
%   .schema 1 .stage .specId .specHash .frame .files .exportModel .allow
%   .el        columns of the frame elements (n x 1 unless noted): label cls tube D t L A B (n x 3 end points) nodeA
%              nodeB mass_kg util (no gusset credit) utilG (the record's gusset-credit column) hotEnds status utilCase
%              buckling bucklingCase Nmax_N Mmax_Nm utilEnd (n x 2) kShare kShareEngineOut kAxial kBending kTorsion
%   .caseUtil / .caseTip / .caseBuck   n x nCases: static utilisation without gussets / at the gusset tips / buckling
%   .cases     struct array: name kind residualRel maxUtil maxUtilMember maxTip maxTipMember maxBuck maxBuckMember
%              nGoverned (elements whose worst static case this is)
%   .context   label role A B: the strength model's other elements (engine tie, plate and link stand-ins)
%   .sizes / .classes   struct arrays: name OD_mm wall_mm nElements length_m mass_kg
%   .mass      tube_kg gusset_kg total_kg (META rows of the skeleton, leading number) density_kgPerMm3 hotEnds
%   .K         engineIn_NmPerDeg engineOut_NmPerDeg splitIn splitOut zeroModesIn zeroModesOut
%   .gussets   struct array node memberA memberB leg_mm t_mm xyz
%   .points / .links   skeleton POINT rows (name group xyz) and LINK rows with end points (name group A B)
%   .tabRows   skeleton TAB rows with the pickup position (pickup node axis kind linkTo load_N xyz)
%   .flags     struct array: kind item value ok source (triangulation, pickup test, model warnings, record notes,
%              console record, tab status)
%   .tabs .pickupLoads .mounts (tables as read) .loadMatrix (pickups, cases, F_N, F_design_N) .docs .score
%   .summary   struct array: quantity value unit source  (the headline rows; every one names its file)
%   .counts    rows per record tag of the skeleton
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'frameStructure', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'frame', char(out.frame), 'files', out.files, 'exportModel', out.exportModel, 'allow', out.allow);
e = out.el; V.el = e;
V.caseUtil = out.caseUtil; V.caseTip = out.caseTip; V.caseBuck = out.caseBuck;
c = out.cases; nC = numel(c);
[~, kGov] = max(out.caseUtil, [], 2);
C = struct('name', {}, 'kind', {}, 'residualRel', {}, 'maxUtil', {}, 'maxUtilMember', {}, 'maxTip', {}, 'maxTipMember', {}, ...
    'maxBuck', {}, 'maxBuckMember', {}, 'nGoverned', {});
for k = 1:nC
    [u, iu] = max(out.caseUtil(:, k)); [t, it] = max(out.caseTip(:, k)); [b, ib] = max(out.caseBuck(:, k));
    C(k) = struct('name', c(k).name, 'kind', c(k).kind, 'residualRel', c(k).residualRel, 'maxUtil', u, 'maxUtilMember', e.label{iu}, ...
        'maxTip', t, 'maxTipMember', e.label{it}, 'maxBuck', b, 'maxBuckMember', e.label{ib}, 'nGoverned', nnz(kGov == k));
end
V.cases = C;
V.context = out.context;
V.sizes = out.mass.bySize; V.classes = out.mass.byClass;
S = out.skeleton;
V.mass = struct('tube_kg', out.mass.tube_kg, 'gusset_kg', lead(metaText(S, 'gusset_kg')), 'total_kg', lead(metaText(S, 'total_kg')), ...
    'density_kgPerMm3', out.mass.density_kgPerMm3, 'hotEnds', out.mass.hotEnds, 'source', out.mass.source);
V.K = out.K;

% skeleton geometry: points, links, gussets, tab rows
P = S.point; pn = {P.name};
V.points = struct('name', {pn(:)}, 'group', {reshape({P.group}, [], 1)}, 'xyz', vertcat(P.xyz));
xyzOf = @(nm) pointOf(P, pn, nm);
Lk = S.link; nL = numel(Lk); A = nan(nL, 3); B = nan(nL, 3);
for k = 1:nL, A(k, :) = xyzOf(Lk(k).a); B(k, :) = xyzOf(Lk(k).b); end
V.links = struct('name', {reshape({Lk.name}, [], 1)}, 'group', {reshape({Lk.group}, [], 1)}, 'A', A, 'B', B);
G = S.gusset;
for k = 1:numel(G), G(k).xyz = xyzOf(G(k).node); end
if isempty(G), G = struct('node', {}, 'memberA', {}, 'memberB', {}, 'leg_mm', {}, 't_mm', {}, 'xyz', {}); end
V.gussets = G;
Tb = S.tab;
for k = 1:numel(Tb), Tb(k).xyz = xyzOf(Tb(k).pickup); end
if isempty(Tb), Tb = struct('pickup', {}, 'node', {}, 'axis', {}, 'kind', {}, 'linkTo', {}, 'load_N', {}, 'xyz', {}); end
V.tabRows = Tb;
V.counts = S.counts;
V.meta = S.meta; V.param = S.param;

% tables as read
V.tabs = out.tabs; V.pickupLoads = out.pickupLoads; V.mounts = out.mounts; V.docs = out.docs; V.score = out.score;
V.loadMatrix = struct('pickups', {{}}, 'cases', {{c.name}}, 'F_N', [], 'F_design_N', []);
T = out.pickupLoads;
if ~isempty(T)
    pk = unique(T.pickup, 'stable'); F = nan(numel(pk), nC); Fd = F;
    [~, ip] = ismember(T.pickup, pk); [tf, ic] = ismember(T.('case'), {c.name});
    for k = find(tf)', F(ip(k), ic(k)) = T.F_N(k); Fd(ip(k), ic(k)) = T.F_design_N(k); end
    V.loadMatrix = struct('pickups', {pk(:)}, 'cases', {{c.name}}, 'F_N', F, 'F_design_N', Fd);
end

% flags, each with its source
fl = struct('kind', {}, 'item', {}, 'value', {}, 'ok', {}, 'source', {});
src = out.files.frame;
for v = out.triangulation.views
    fl(end + 1) = struct('kind', 'triangulation view', 'item', sprintf('%s: mechanisms (free nodes: %s)', v.name, tern(isempty(v.free), 'none', v.free)), ...
        'value', num2str(v.mechanisms), 'ok', v.mechanisms == 0, 'source', src); %#ok<AGROW>
end
pt = out.triangulation.pickupTest;
for k = 1:numel(pt)
    fl(end + 1) = struct('kind', 'pickup plan-angle test', 'item', sprintf('%s on node %s: %d members, side view triangulated %d, largest plan angle', ...
        pt(k).pickup, pt(k).node, pt(k).nMembers, pt(k).sideTriangulated), 'value', sprintf('%.1f deg', pt(k).planAngleMax), 'ok', logical(pt(k).pass), 'source', src); %#ok<AGROW>
end
for k = 1:numel(out.triangulation.warn)
    fl(end + 1) = struct('kind', 'model warning', 'item', out.triangulation.warn{k}, 'value', '', 'ok', false, 'source', src); %#ok<AGROW>
end
for key = {'flags', 'bulkhead', 'new_tube_size', 'criterion', 'engine_bosses', 'plates_not_tubes', 'wing_loads', 'chain_pull_N', 'tabs'}
    t = metaText(S, key{1}); if isempty(t), continue, end
    fl(end + 1) = struct('kind', 'record note', 'item', sprintf('%s: %s', key{1}, t), 'value', '', 'ok', ~strcmp(key{1}, 'flags'), 'source', out.files.skeleton); %#ok<AGROW>
end
for k = 1:numel(out.console)
    fl(end + 1) = struct('kind', 'console record', 'item', strtrim(out.console{k}), 'value', '', 'ok', true, 'source', out.files.console); %#ok<AGROW>
end
if ~isempty(out.tabs) && ismember('status', out.tabs.Properties.VariableNames)
    for k = 1:height(out.tabs)
        st = out.tabs.status{k}; if startsWith(st, 'OK'), continue, end
        fl(end + 1) = struct('kind', 'tab', 'item', sprintf('%s %s on %s (%s)', out.tabs.pickup{k}, out.tabs.side{k}, out.tabs.host_tube{k}, out.tabs.kind{k}), ...
            'value', st, 'ok', false, 'source', out.files.tabs); %#ok<AGROW>
    end
end
for k = 1:numel(out.crossCheck)
    x = out.crossCheck(k);
    fl(end + 1) = struct('kind', 'import cross-check', 'item', x.check, 'value', sprintf('%.3g %s', x.value, x.unit), 'ok', logical(x.ok), 'source', 'this import'); %#ok<AGROW>
end
V.flags = fl;

% headline rows
rows = {};
rows(end + 1, :) = {'frame', out.frame, '', out.files.skeleton};
rows(end + 1, :) = {'member set', metaText(S, 'set'), '', out.files.skeleton};
rows(end + 1, :) = {'frame elements (export model)', numel(e.label), '', out.exportModel};
rows(end + 1, :) = {'tube mass', out.mass.tube_kg, 'kg', out.files.frame};
rows(end + 1, :) = {'gussets as sized and scored (META gusset_kg)', V.mass.gusset_kg, 'kg', out.files.skeleton};
rows(end + 1, :) = {'frame total (META total_kg)', V.mass.total_kg, 'kg', out.files.skeleton};
rows(end + 1, :) = {'overstressed member ends that get a gusset', out.mass.hotEnds, 'ends', out.files.frame};
rows(end + 1, :) = {'gusset location rows in the skeleton', numel(S.gusset), 'rows', out.files.skeleton};
rows(end + 1, :) = {'torsional stiffness, engine in', out.K.engineIn_NmPerDeg, 'N m/deg', out.files.frame};
rows(end + 1, :) = {'torsional stiffness, engine out', out.K.engineOut_NmPerDeg, 'N m/deg', out.files.frame};
rows(end + 1, :) = {'failing members (sizing record)', out.record.fail, '', out.files.frame};
rows(end + 1, :) = {'worst static utilisation, gusset-credit column utilG (sizing record)', out.record.worstUtilG, '', out.files.frame};
[m, i] = max(e.utilG);
rows(end + 1, :) = {sprintf('largest utilG of the frame elements: %s', e.label{i}), m, '', out.files.frame};
ng = ~strcmp(e.status, 'gusset');
if any(ng)
    j = find(ng); [m, i] = max(e.util(ng));
    rows(end + 1, :) = {sprintf('largest utilisation WITHOUT gusset credit among the elements that get no gusset: %s', e.label{j(i)}), m, '', out.files.frame};
end
[m, i] = max(e.buckling);
rows(end + 1, :) = {sprintf('largest buckling utilisation: %s', e.label{i}), m, '', out.files.frame};
rows(end + 1, :) = {'yield strength used', out.allow.Sy, 'MPa', out.files.frame};
rows(end + 1, :) = {'safety factor, recurring lap-sim cases (ggv)', out.allow.SFr, '', out.files.frame};
rows(end + 1, :) = {'safety factor, rare design cases', out.allow.SFd, '', out.files.frame};
rows(end + 1, :) = {'chain pull in the load cases', out.record.chain_N, 'N', out.files.frame};
rows(end + 1, :) = {'load cases', nC, '', out.files.frame};
if ~isempty(out.tabs), rows(end + 1, :) = {'pickup tab rows (both sides)', height(out.tabs), 'rows', out.files.tabs}; end
if ~isempty(out.mounts), rows(end + 1, :) = {'engine / diff mount points', height(out.mounts), 'points', out.files.mountPoints}; end
V.summary = cell2struct(rows, {'quantity', 'value', 'unit', 'source'}, 2);
end

function p = pointOf(P, names, nm)
k = find(strcmp(names, nm), 1);
if isempty(k), p = [NaN NaN NaN]; else, p = P(k).xyz; end
end

function t = metaText(S, key)
k = find(strcmp({S.meta.key}, key), 1);
if isempty(k), t = ''; else, t = S.meta(k).text; end
end

function v = lead(t)
v = sscanf(t, '%f', 1); if isempty(v), v = NaN; end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
