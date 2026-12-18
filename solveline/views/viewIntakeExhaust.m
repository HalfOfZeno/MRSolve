function V = viewIntakeExhaust(out)
%VIEWINTAKEEXHAUST View payload of stage 'intakeExhaust' (stageIntakeExhaust), schema 1 (18 Nov 2026, SHADOW; merge to
% solveline/views): what the Intake & exhaust page draws.
%
%   V = viewIntakeExhaust(out)
% V (mm, car frame: X rearward from the front axle, Y left, Z up)
%   .schema 1 .stage 'intakeExhaust' .specId .specHash .tol .files
%   .items    per capsule: name kind variant ('' | '200' | '230') rides r clr margin_mm member envDepth_mm zMin_mm
%             side / top (n x 2 outline of the capsule in the X-Z / X-Y view, NaN between regions) cSide cTop (label points)
%   .frame    X Y Z (NaN-separated tube centre-lines)
%   .engine   side / top (outline of the engine cloud)
%   .env      line [x1 z1; x2 z2] (surface-envelope plane behind the main hoop) .rule ; .zMinRule_mm 350
%   .tyre     xc zc R yc (rear tyre)
%   .checks   struct array: check value unit limit pass source
%   .crossCheck
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'intakeExhaust', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'tol', out.tol, 'files', out.files);
it = out.items;
I = struct('name', {}, 'kind', {}, 'variant', {}, 'rides', {}, 'r', {}, 'clr', {}, 'margin_mm', {}, 'member', {}, ...
    'envDepth_mm', {}, 'zMin_mm', {}, 'side', {}, 'top', {}, 'cSide', {}, 'cTop', {});
for k = 1:numel(it)
    P = double(it(k).P);
    s = outline(P(:, [1 3]), it(k).r); t = outline(P(:, [1 2]), it(k).r);
    I(k) = struct('name', it(k).name, 'kind', it(k).kind, 'variant', it(k).variant, 'rides', it(k).rides, 'r', it(k).r, ...
        'clr', it(k).clr, 'margin_mm', it(k).margin_mm, 'member', it(k).member, 'envDepth_mm', it(k).envDepth_mm, ...
        'zMin_mm', it(k).zMin_mm, 'side', s, 'top', t, 'cSide', mean(P(:, [1 3]), 1), 'cTop', mean(P(:, [1 2]), 1));
end
V.items = I;
sg = out.frame.seg; n = size(sg, 1);
X = [sg(:, [1 4]), NaN(n, 1)]'; Y = [sg(:, [2 5]), NaN(n, 1)]'; Z = [sg(:, [3 6]), NaN(n, 1)]';
V.frame = struct('X', X(:)', 'Y', Y(:)', 'Z', Z(:)');
C = double(out.engineCloud(1:3:end, :));
V.engine = struct('side', hullOf(C(:, [1 3])), 'top', hullOf(C(:, [1 2])));
V.env = struct('line', [out.stations.mhTop; out.stations.postTop], 'rule', 'FS 2027 T 1.1.18 / CV 1.3.1');
V.zMinRule_mm = 350;
p = out.params;
V.tyre = struct('xc', p.WHEELBASE, 'zc', p.TYRE_RL, 'R', p.TYRE_OD / 2, 'yc', p.TRACK_R / 2);
V.plenum = out.plenum; V.crossCheck = out.crossCheck;

% checks and facts, each with its source file
use = I(~strcmp({I.variant}, '230'));
src = out.files.ie; rows = {};
for kind = {'intake', 'exhaust'}
    u = use(strcmp({use.kind}, kind{1})); [m, i] = min([u.margin_mm]);
    rows(end + 1, :) = {sprintf('tightest %s margin to a frame tube: %s to %s', kind{1}, shortName(u(i).name), u(i).member), m, 'mm', ...
        sprintf('>= 0 after 15 + %.1f', out.tol.([kind{1} '_mm'])), m >= 0, [src ' + ' out.files.skeleton]}; %#ok<AGROW>
end
u = use(strcmp({use.kind}, 'intake'));
for k = find(contains({u.name}, {'plenum', 'throttle body', 'spigot', 'filter F1'}))
    rows(end + 1, :) = {sprintf('perpendicular depth inside the surface-envelope plane: %s', shortName(u(k).name)), u(k).envDepth_mm, 'mm', ...
        '>= 0 (T 1.1.18 / CV 1.3.1)', u(k).envDepth_mm >= 0, src}; %#ok<AGROW>
end
[zm, i] = min([u.zMin_mm]);
rows(end + 1, :) = {sprintf('lowest intake part: %s', shortName(u(i).name)), zm, 'mm', '>= 350 (CV 1.3.2)', zm >= 350, src};
pl = out.plenum;
rows(end + 1, :) = {sprintf('plenum hull rev G, box %.0f x %.0f x %.0f mm, gross volume', pl.alongV_mm, pl.alongY_mm, pl.alongU_mm), ...
    pl.grossVolume_L, 'L', '-', true, pl.source};
nm = {I.name};
tk = regexp(strjoin(nm, ' | '), 'INT ([\d.]+) mm throat', 'tokens', 'once');
if ~isempty(tk), rows(end + 1, :) = {'restrictor throat (capsule name)', str2double(tk{1}), 'mm', '-', true, src}; end
tk = regexp(strjoin(nm, ' | '), 'throat \+ nozzle \(runner (\d+)\)', 'tokens');
if ~isempty(tk)
    L = sort(cellfun(@(c) str2double(c{1}), tk));
    rows(end + 1, :) = {sprintf('runner length, nominal (maximum %g; capsule names)', L(end)), L(1), 'mm', '-', true, src};
end
tk = regexp(strjoin(nm, ' | '), 'EXH primary 1 \((\d+) mm\)', 'tokens', 'once');
if ~isempty(tk), rows(end + 1, :) = {'exhaust primary length (capsule name)', str2double(tk{1}), 'mm', '-', true, src}; end
if out.crossCheck.nCompared > 0
    rows(end + 1, :) = {sprintf('cross-check: largest difference to the frame check over %d members (%s)', out.crossCheck.nCompared, ...
        out.crossCheck.worstMember), out.crossCheck.maxAbsDiff_mm, 'mm', '-', out.crossCheck.maxAbsDiff_mm <= 0.15, out.crossCheck.file};
end
V.checks = cell2struct(rows, {'check', 'value', 'unit', 'limit', 'pass', 'source'}, 2);
end

function v = outline(P2, r)
% outline of a capsule (polyline swept by a disc of radius r) or, for r = 0, of a hull cloud
P2 = P2(all(isfinite(P2), 2), :);
if r <= 0, v = hullOf(P2); return, end
keep = [true; vecnorm(diff(P2, 1, 1), 2, 2) > 1e-6]; Q = P2(keep, :);
if size(Q, 1) < 2 || max(vecnorm(Q - Q(1, :), 2, 2)) < 1
    a = linspace(0, 2 * pi, 41)'; v = Q(1, :) + r * [cos(a), sin(a)]; return
end
pg = rmholes(polybuffer(Q, 'lines', r));
v = pg.Vertices;
end

function v = hullOf(P2)
k = convhull(P2(:, 1), P2(:, 2)); v = P2(k, :);
end

function s = shortName(s)
s = regexprep(s, '^(INT|EXH) ', '');
end
