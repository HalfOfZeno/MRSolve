function V = viewScore(out)
%VIEWSCORE View payload of the derive stage 'score' (stageScore -> fsScoreCar), schema 2 (15 Nov 2026).
%
%   V = viewScore(out)          out = stageScore output (.specId .specHash .carHash .ctx .fidelity .S .timing)
%
% V (units: points, s, N m/deg)
%   .schema 2  .stage 'score'  .specId .specHash .carHash .fidelity .ctx {name hash}  .TminSource .scoringMode
%   .events    table-ready struct, one entry per event (Acceleration Skidpad Autocross Endurance):
%              .name .time_s .Tmin_s (NaN for per-course events: see .courses) .pointsUncapped .pointsCapped .Pmax
%              .stretchPointsUncapped .stretchPointsCapped
%   .totals    .uncapped .capped .cappedWithEfficiency .stretchUncapped .stretchCapped .PmaxDynamic
%   .efficiency .scored (logical) .pointsUncapped .pointsCapped .Pmax .note
%   .courses   .autocross / .endurance: 1 x n structs .slug .kind ('real' | 'generated') .weight .t_s .Tmin_s
%              .pointsUncapped .pointsCapped .stretchTmin_s .stretchPointsUncapped (fsScoreCar S.courses)
%   .courseSpread  per event (autocross, endurance): weighted mean and weighted sd of the uncapped course points,
%              and the min / max course - how much the result depends on which layout the event uses
%   .setup     .bars .barBox .barsBoundActive .ayScale
%   .warnings  cellstr (scorer warnings)
%   .timing    .buildCar_s .fsScoreCar_s
% Pure reshaping of out: no solver or scorer call (tests/app/test_viz_readonly.m checks views/ too).
S = out.S;
V = struct('schema', 2, 'stage', 'score', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'carHash', char(out.carHash), 'fidelity', char(out.fidelity), 'ctx', out.ctx, ...
    'TminSource', char(fieldOr(S, 'TminSource', '')), 'scoringMode', char(fieldOr(S, 'scoringMode', '')));
names = cellstr(S.eventNames);
pu = S.pointsUncapped.perEvent; pc = S.pointsCapped.perEvent; Pmax = S.pointsCapped.Pmax;
if isstruct(Pmax), PmaxDyn = Pmax.dynamic; PmaxEff = fieldOr(Pmax, 'efficiency', NaN); else, PmaxDyn = Pmax; PmaxEff = NaN; end
stU = S.stretch.pointsUncapped.perEvent; stC = S.stretch.pointsCapped.perEvent;
ev = struct('name', {}, 'time_s', {}, 'Tmin_s', {}, 'pointsUncapped', {}, 'pointsCapped', {}, 'Pmax', {}, ...
    'stretchPointsUncapped', {}, 'stretchPointsCapped', {});
for k = 1:numel(names)
    ev(k) = struct('name', names{k}, 'time_s', S.times(k), 'Tmin_s', S.Tmin(k), 'pointsUncapped', pu(k), ...
        'pointsCapped', pc(k), 'Pmax', at(PmaxDyn, k), 'stretchPointsUncapped', stU(k), 'stretchPointsCapped', stC(k));
end
V.events = ev;
V.totals = struct('uncapped', S.pointsUncapped.total, 'capped', S.pointsCapped.total, ...
    'cappedWithEfficiency', fieldOr(S.pointsCapped, 'totalWithEfficiency', NaN), ...
    'stretchUncapped', S.stretch.pointsUncapped.total, 'stretchCapped', S.stretch.pointsCapped.total, ...
    'PmaxDynamic', sum(PmaxDyn));
effU = fieldOr(S.pointsUncapped, 'efficiency', NaN); effC = fieldOr(S.pointsCapped, 'efficiency', NaN);
V.efficiency = struct('scored', isfinite(effU), 'pointsUncapped', effU, 'pointsCapped', effC, 'Pmax', PmaxEff, ...
    'note', char(fieldOr(S.pointsCapped, 'efficiencyNote', '')));
V.courses = struct('autocross', courseRows(S, 'autocross'), 'endurance', courseRows(S, 'endurance'));
V.courseSpread = struct('autocross', spread(V.courses.autocross), 'endurance', spread(V.courses.endurance));
V.setup = struct('bars', S.bars, 'barBox', S.barBox, 'barsBoundActive', S.barsBoundActive, 'ayScale', S.ayScale);
V.warnings = cellstr(fieldOr(S, 'warnings', {}));
V.timing = out.timing;
end

function C = courseRows(S, ev)
C = struct('slug', {}, 'kind', {}, 'weight', {}, 't_s', {}, 'Tmin_s', {}, 'pointsUncapped', {}, 'pointsCapped', {}, ...
    'stretchTmin_s', {}, 'stretchPointsUncapped', {});
if ~isfield(S, 'courses') || ~isfield(S.courses, ev), return, end
c = S.courses.(ev);
% fsScoreTimes>courseOut returns ONE struct of parallel per-course fields (slug / kind: 1 x n cellstr; numbers: 1 x n),
% verified on the real MR002F run of 15 Nov 2026; an n-element struct array (one course per element) is accepted too
if isscalar(c) && iscell(c.slug), n = numel(c.slug); one = true; else, n = numel(c); one = false; end
for k = 1:n
    if one, e = c; sl = c.slug{k}; kd = c.kind{k}; else, e = c(k); sl = char(fieldOr(e, 'slug', '')); kd = char(fieldOr(e, 'kind', '')); end
    C(k) = struct('slug', char(sl), 'kind', char(kd), ...
        'weight', pick(e, 'weight', k, n), 't_s', pick(e, 't_s', k, n), 'Tmin_s', pick(e, 'Tmin_s', k, n), ...
        'pointsUncapped', pick(e, 'pointsUncapped', k, n), 'pointsCapped', pick(e, 'pointsCapped', k, n), ...
        'stretchTmin_s', pick(e, 'stretchTmin_s', k, n), 'stretchPointsUncapped', pick(e, 'stretchPointsUncapped', k, n));
end
end

function v = pick(s, f, k, n)
v = fieldOr(s, f, NaN);
if numel(v) == n && n > 1, v = v(k); elseif numel(v) ~= 1, v = NaN; end
v = double(v);
end

function s = spread(C)
% weighted mean / sd of the uncapped course points (weights normalised); min / max course
s = struct('mean', NaN, 'sd', NaN, 'min', NaN, 'max', NaN, 'minSlug', '', 'maxSlug', '', 'n', numel(C));
if isempty(C), return, end
p = [C.pointsUncapped]; w = [C.weight];
ok = isfinite(p) & isfinite(w) & w > 0;
if ~any(ok), return, end
w = w(ok) / sum(w(ok)); p = p(ok); slugs = {C(ok).slug};
s.mean = sum(w .* p); s.sd = sqrt(sum(w .* (p - s.mean).^2));
[s.min, i] = min(p); s.minSlug = slugs{i}; [s.max, j] = max(p); s.maxSlug = slugs{j};
end

function v = at(x, k)
if numel(x) >= k, v = x(k); else, v = NaN; end
end

function v = fieldOr(s, f, d)
if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end
end
