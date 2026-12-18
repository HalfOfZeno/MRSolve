function out = stageIntakeExhaust(spec, in, rc)
%STAGEINTAKEEXHAUST Stage 'Intake + exhaust intent' (18 Nov 2026, SHADOW runs/_dev/dash; merge to solveline/stages):
% the intake / exhaust keep-out capsules against the frame skeleton and the FS 2027 intake rules, for pageIntakeExhaust.
%
%   def = stageIntakeExhaust()               stage definition
%   out = stageIntakeExhaust(spec, in, rc)   run it
%
% READS (stage options; defaults under <codeRoot>/runs/_dev/frame2 until frame r6 is promoted to data/car/MR003):
%   .ieFile        r6_inputs.mat: ko5.ie (capsules: name kind P r clr rides status), ko5.cloud (engine), I5.S (stations)
%   .plenumFile    ie_revG_plenum.mat: PG (rev G plenum hull cloud, replaces the plenum item's P), ur / vr (box axes)
%   .skeletonFile  MR003_frame_r6_skeleton.csv (POINT / MEMBER / HOOP / PARAM / META rows)
%   .clearFile     r6_final_clear.mat (Rc.clear: the frame workstream's own margins; cross-check only; '' = skip)
% METHOD (the frame workstream's, runs/_dev/frame/bfeR3Solve.m lines 56-58):
%   margin = min distance (capsule axis / hull points -> tube centre-line) - capsule radius - tube OD / 2 - clr - tol,
%   clr = the capsule's own clearance (15 mm), tol = 3.2 mm intake, 4.0 mm exhaust (build tolerance).
%   Hoops are followed along their bent centre-line (HOOP control points with their bend radii).
% RULES: FS 2027 T 1.1.18 / CV 1.3.1 - every intake part inside the surface envelope; behind the main hoop the governing
%   face is the plane main-hoop top -> top of the rear post. Depth = distance of the capsule surface inside that plane.
%   CV 1.3.2 - lowest intake part (capsule surface) against 350 mm.
% OUTPUT out: .specId .specHash .files .tol .items (struct array) .frame .engineCloud .stations .params .meta .plenum
%   .crossCheck
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the capsules, the plenum and the skeleton');
L = load(in.files.ie, 'ko5', 'I5'); ie = L.ko5.ie; S = L.I5.S;
G = load(in.files.plenum, 'PG', 'ur', 'vr');
kp = find(contains({ie.name}, 'plenum', 'IgnoreCase', true), 1);
if isempty(kp), error('MRSolve:intakeExhaust:plenum', 'No plenum item among the capsules.'); end
ie(kp).P = G.PG;
F = readSkeleton(in.files.skeleton);
tol = struct('intake_mm', 3.2, 'exhaust_mm', 4.0, 'source', 'runs/_dev/frame/bfeR3Solve.m lines 56-58');

% the surface-envelope plane behind the main hoop (a line in the side view; the plane spans Y)
kPost = find(strcmp(F.label, 'PM_L-PT_L'), 1); rPost = 12.7; if ~isempty(kPost), rPost = F.od(kPost) / 2; end
pA = [S.mh.topSurf(1), S.mh.topSurf(2)]; pB = [S.post.x, S.post.zTop + rPost];
nrm = [pB(2) - pA(2), -(pB(1) - pA(1))]; nrm = nrm / norm(nrm); if nrm(2) < 0, nrm = -nrm; end   % up / outward

n = numel(ie);
items = struct('name', {}, 'kind', {}, 'variant', {}, 'rides', {}, 'status', {}, 'r', {}, 'clr', {}, 'P', {}, ...
    'margin_mm', {}, 'member', {}, 'envDepth_mm', {}, 'zMin_mm', {});
allM = inf(numel(F.label), n);
for k = 1:n
    rc.checkCancel();
    e = ie(k); P = double(e.P);
    t = tol.intake_mm; if strcmpi(e.kind, 'exhaust'), t = tol.exhaust_mm; end
    for j = 1:numel(F.label)
        allM(j, k) = min(segPts(F.seg(j, 1:3), F.seg(j, 4:6), P)) - e.r - F.od(j) / 2 - e.clr - t;
    end
    [m, j] = min(allM(:, k));
    v = ''; tk = regexp(e.name, '\(runner (\d+)\)', 'tokens', 'once'); if ~isempty(tk), v = tk{1}; end
    dep = NaN; if strcmpi(e.kind, 'intake'), dep = min(-((P(:, [1 3]) - pA) * nrm')) - e.r; end
    items(k) = struct('name', e.name, 'kind', lower(e.kind), 'variant', v, 'rides', e.rides, 'status', e.status, ...
        'r', e.r, 'clr', e.clr, 'P', single(P), 'margin_mm', m, 'member', F.label{j}, 'envDepth_mm', dep, ...
        'zMin_mm', min(P(:, 3)) - e.r);
    rc.progress(0.9 * k / n, e.name);
end

% cross-check against the frame workstream's stored table (min over ALL capsules per member, same method)
cc = struct('file', '', 'nCompared', 0, 'maxAbsDiff_mm', NaN, 'worstMember', '');
if ~isempty(in.files.clear)
    Q = load(in.files.clear, 'Rc'); T = Q.Rc.clear;
    lab = regexprep(regexprep(F.label, '_L(?=-|$)', ''), '_R(?=-|$)', '_');
    mine = min(allM, [], 2); d = []; w = {};
    for j = 1:numel(lab)
        if F.isHoop(j), continue, end
        i = find(strcmp(T.member, lab{j}), 1);
        if isempty(i), continue, end
        d(end + 1) = round(mine(j), 1) - T.ieMargin_mm(i); w{end + 1} = F.label{j}; %#ok<AGROW>
    end
    if ~isempty(d)
        [mx, i] = max(abs(d));
        cc = struct('file', relName(in.files.clear, rc.codeRoot), 'nCompared', numel(d), 'maxAbsDiff_mm', mx, 'worstMember', w{i});
    end
end

% plenum box (rev G): extents along its own axes, gross volume of the hull
PG = double(G.PG); ur = G.ur(:)' / norm(G.ur); vr = G.vr(:)' / norm(G.vr);
[~, vol] = convhull(PG);
plenum = struct('alongU_mm', range1(PG * ur'), 'alongV_mm', range1(PG * vr'), 'alongY_mm', range1(PG(:, 2)), ...
    'grossVolume_L', vol / 1e6, 'source', relName(in.files.plenum, rc.codeRoot));

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.files = struct('ie', relName(in.files.ie, rc.codeRoot), 'plenum', relName(in.files.plenum, rc.codeRoot), ...
    'skeleton', relName(in.files.skeleton, rc.codeRoot), 'clear', cc.file);
out.tol = tol;
out.items = items;
out.frame = F;
out.engineCloud = single(L.ko5.cloud);
out.stations = struct('mhTop', pA, 'postTop', pB, 'postTubeR_mm', rPost);
out.params = F.param; out.meta = F.meta;
out.plenum = plenum;
out.crossCheck = cc;
rc.progress(1, 'done');
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'intakeExhaust';
def.deps = {};
def.needs = {};
def.options = {'ieFile', 'plenumFile', 'skeletonFile', 'clearFile'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
d = fullfile(rc.codeRoot, 'runs', '_dev', 'frame2');
f = struct('ie', opt(sopts, 'ieFile', fullfile(d, 'r6_inputs.mat')), 'plenum', opt(sopts, 'plenumFile', fullfile(d, 'ie_revG_plenum.mat')), ...
    'skeleton', opt(sopts, 'skeletonFile', fullfile(d, 'MR003_frame_r6_skeleton.csv')), 'clear', opt(sopts, 'clearFile', fullfile(d, 'r6_final_clear.mat')));
need = {f.ie, f.plenum, f.skeleton}; if ~isempty(f.clear), need{end + 1} = f.clear; end
for k = 1:numel(need)
    if ~isfile(need{k}), error('MRSolve:intakeExhaust:file', 'Input file not found: %s', need{k}); end
end
in = struct('files', f);
key = struct('files', slHashFiles(need, rc.codeRoot));
end

function g = gate(out)
it = out.items(~strcmp({out.items.variant}, '230'));
bad = it([it.margin_mm] < 0);
inx = it(strcmp({it.kind}, 'intake'));
envOk = all([inx.envDepth_mm] >= 0); zOk = min([inx.zMin_mm]) >= 350;
pass = isempty(bad) && envOk && zOk;
[m, i] = min([it.margin_mm]);
msg = sprintf('tightest frame margin %+.1f mm (%s to %s); intake inside the surface envelope: %d; lowest intake part Z %.0f mm', ...
    m, it(i).name, it(i).member, envOk, min([inx.zMin_mm]));
w = cell(1, numel(bad));
for k = 1:numel(bad), w{k} = sprintf('%s: %+.1f mm to %s', bad(k).name, bad(k).margin_mm, bad(k).member); end
g = struct('pass', pass, 'message', msg, 'metrics', struct('minMargin_mm', m, 'envelopeOk', envOk, ...
    'lowestIntakeZ_mm', min([inx.zMin_mm])), 'warnings', {w});
end

function s = summary(out)
it = out.items(~strcmp({out.items.variant}, '230'));
s = struct('specId', out.specId, 'nItems', numel(out.items), 'minMargin_mm', min([it.margin_mm]), ...
    'plenumGross_L', out.plenum.grossVolume_L, 'crossCheckMaxDiff_mm', out.crossCheck.maxAbsDiff_mm);
end

% ------------------------------------------------------------------------------------------------- helpers
function F = readSkeleton(file)
% tube centre-line segments of the skeleton export: MEMBER rows as they are, HOOP rows along the bent centre-line
tx = splitlines(string(fileread(file)));
P = struct(); param = struct(); meta = struct();
seg = zeros(0, 6); od = []; label = {}; cls = {}; isHoop = [];
rows = cell(0, 1);
for i = 1:numel(tx)
    c = strsplit(char(tx(i)), ',', 'CollapseDelimiters', false);
    switch c{1}
        case 'POINT', P.(vn(c{2})) = [str2double(c{4}), str2double(c{5}), str2double(c{6})];
        case 'PARAM', param.(vn(c{2})) = str2double(c{3});
        case 'META', meta.(vn(c{2})) = strjoin(c(3:end), ',');
        case {'MEMBER', 'HOOP'}, rows{end + 1, 1} = c; %#ok<AGROW>
    end
end
for i = 1:numel(rows)
    c = rows{i};
    if strcmp(c{1}, 'MEMBER')
        seg(end + 1, :) = [P.(vn(c{3})), P.(vn(c{4}))]; od(end + 1) = str2double(c{7}); %#ok<AGROW>
        label{end + 1} = c{2}; cls{end + 1} = c{5}; isHoop(end + 1) = false; %#ok<AGROW>
    else
        cp = strsplit(c{7}, ';'); X = zeros(numel(cp), 3); r = zeros(numel(cp), 1);
        for j = 1:numel(cp), q = strsplit(cp{j}, ':'); X(j, :) = P.(vn(q{1})); r(j) = str2double(q{2}); end
        Q = fillet(X, r, 7);
        for j = 1:size(Q, 1) - 1
            seg(end + 1, :) = [Q(j, :), Q(j + 1, :)]; od(end + 1) = str2double(c{5}); %#ok<AGROW>
            label{end + 1} = c{2}; cls{end + 1} = c{3}; isHoop(end + 1) = true; %#ok<AGROW>
        end
    end
end
F = struct('seg', seg, 'od', od(:), 'label', {label(:)}, 'cls', {cls(:)}, 'isHoop', logical(isHoop(:)), 'param', param, 'meta', meta, 'points', P);
end

function Q = fillet(P, r, n)
Q = P(1, :);
for i = 2:size(P, 1) - 1
    u = P(i - 1, :) - P(i, :); u = u / norm(u); v = P(i + 1, :) - P(i, :); v = v / norm(v);
    phi = acos(max(-1, min(1, u * v')));
    if r(i) <= 0 || phi > pi - 1e-6, Q(end + 1, :) = P(i, :); continue, end %#ok<AGROW>
    t = r(i) / tan(phi / 2); b = (u + v) / norm(u + v); c = P(i, :) + b * r(i) / sin(phi / 2);
    w0 = P(i, :) + u * t - c; w1 = P(i, :) + v * t - c; th = acos(max(-1, min(1, (w0 * w1') / r(i)^2)));
    for s = linspace(0, 1, n), Q(end + 1, :) = c + (sin((1 - s) * th) * w0 + sin(s * th) * w1) / sin(th); end %#ok<AGROW>
end
Q(end + 1, :) = P(end, :);
end

function d = segPts(a, b, P)
u = b - a; L2 = u * u'; t = max(0, min(1, ((P - a) * u') / L2)); d = vecnorm(P - (a + t .* u), 2, 2);
end

function v = range1(x), v = max(x) - min(x); end
function s = vn(s), s = matlab.lang.makeValidName(strtrim(s)); end
function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
