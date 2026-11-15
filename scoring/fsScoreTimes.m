function R = fsScoreTimes(times, ctx, efficiency)
%FSSCORETIMES FS 2027 points of a set of event times against a scoring context: the points half of fsScoreCar, usable
% on its own (dashboards, hand-entered times, tests). Pure function: reads no file, runs no simulation, keeps no state.
%
%   R = fsScoreTimes(times, ctx)
%   R = fsScoreTimes(times, ctx, efficiency)      efficiency 'auto' (default) | true | false
%
% It does NOT check the context seal (fsScoreCar does, before it calls this). A context edited by hand scores as edited.
%
% INPUTS
%   times  struct, s:
%            .accel_s      scalar, Acceleration run (D 4)
%            .skidpad_s    scalar, Skidpad timed circle (D 5)
%            .autocross_s  1 x nA, one run per course of ctx.tracks.autocross (same order)
%            .endurance_s  1 x nE, one LAP per course of ctx.tracks.endurance (same order)
%            for Efficiency only (D 9.4, needed when it is scored):
%            .enduranceFuel_kg       1 x nE kg fuel per lap (fuelModelSI), per course
%            .enduranceLapLength_m   1 x nE m lap length the fuel model used, per course
%   ctx    scoring context (buildScoringContext, version FS2027_ctx_v2)
%
% SCORING (ctx.scoringMode; Pmax = ctx.Pmax.dynamic, the event handbook's maxima; factors ctx.rules, D 9.1.1)
%   'meanLap'   (legacy context) per-event points of [accel, skidpad, mean AX run, mean END lap] against ctx.Tmin (1 x 4),
%               exactly the MR003..MR005-F chain (bit-identical to fsScore2027(T, ctx.Tmin, Pmax)).
%   'perCourse' (FSAA26-CV context) Acceleration / Skidpad against ctx.Tmin(1:2); Autocross / Endurance: points P_k of
%               each course against its own Tmin ctx.courseTmin.<event>(k), combined with the course weights
%               w_k = ctx.courses.<event>.weight (real courses realWeight x pool weight, generated (1 - realWeight) / n):
%                   per(event) = sum_k w_k P_k               (uncapped)
%                   capped(event) = sum_k w_k min(P_k, Pmax) (each course scenario capped by A 1.2.8, then weighted)
%   Uncapped points continue above Pmax below Tmin (an optimiser still sees the gain); capped = competition prediction.
%   Efficiency (D 9.4, Pmax = ctx.Pmax.efficiency): EF = (lap x nL)^2 x (fuel per lap x nL x fuelCorrection),
%   nL = round(raceDistance / lap length); meanLap: on the mean lap and mean fuel (Step 1 chain); perCourse: per course
%   against the one ctx.efficiency.EFmin, then weighted like the other events. Scored only when EFmin is finite.
%   The stretch benchmark ctx.stretch is scored the same way with its own Tmin, courseTmin and Pmax.
%
% OUTPUT R (points, s)
%   .scoringMode, .timesSummary 1 x 4 s ([accel skid, mean AX, mean END] for meanLap; course-WEIGHTED means for
%   perCourse - informational, the points come from the courses)
%   .perEventUncapped, .totalUncapped, .perEventCapped, .totalCapped, .Pmax (1 x 4)
%   .courses.autocross / .endurance: .slug, .kind, .weight, .t_s, .Tmin_s, .pointsUncapped, .pointsCapped (per course;
%       NaN points in meanLap mode), .stretchTmin_s, .stretchPointsUncapped
%   .stretch: .name, .Tmin, .Pmax, .perEventUncapped, .totalUncapped, .perEventCapped, .totalCapped
%   .efficiency: .uncapped, .capped (NaN when not scored), .Pmax, .note, .info ([] or .EF_s2kg, .EFmin_s2kg, .fuel_kg,
%       .laps, .enduranceTotal_s - per course in perCourse mode)
if nargin < 3 || isempty(efficiency), efficiency = 'auto'; end
if ~(isequal(efficiency, 'auto') || isequal(efficiency, true) || isequal(efficiency, false))
    error('fsScoreTimes:efficiency', 'efficiency must be ''auto'', true or false.');
end
if ~isstruct(ctx) || ~isfield(ctx, 'version') || ~strcmp(ctx.version, 'FS2027_ctx_v2')
    error('fsScoreTimes:ctx', 'ctx must be a FS2027_ctx_v2 scoring context (buildScoringContext).');
end
nA = numel(ctx.tracks.autocross); nE = numel(ctx.tracks.endurance);
t = checkTimes(times, nA, nE);
wA = ctx.courses.autocross.weight; wE = ctx.courses.endurance.weight;

M = against(t, ctx.scoringMode, ctx.Tmin, ctx.courseTmin, ctx.Pmax.dynamic, ctx.rules, wA, wE);
St = against(t, ctx.stretch.scoringMode, ctx.stretch.Tmin, ctx.stretch.courseTmin, ctx.stretch.Pmax, ctx.rules, wA, wE);

R = struct();
R.scoringMode = ctx.scoringMode;
R.timesSummary = M.timesSummary;
R.perEventUncapped = M.per; R.totalUncapped = M.P;
R.perEventCapped = M.capped; R.totalCapped = sum(M.capped);
R.Pmax = ctx.Pmax.dynamic;
R.courses = struct('autocross', courseOut(ctx.courses.autocross, t.ax, ctx.courseTmin.autocross, M.pA, M.pAc, ctx.stretch.courseTmin.autocross, St.pA), ...
    'endurance', courseOut(ctx.courses.endurance, t.en, ctx.courseTmin.endurance, M.pE, M.pEc, ctx.stretch.courseTmin.endurance, St.pE));
R.stretch = struct('name', ctx.stretch.name, 'Tmin', ctx.stretch.Tmin, 'Pmax', ctx.stretch.Pmax, ...
    'perEventUncapped', St.per, 'totalUncapped', St.P, 'perEventCapped', St.capped, 'totalCapped', sum(St.capped));
R.efficiency = efficiencyPoints(times, t, ctx, efficiency, wE);
end

% =====================================================================================================================
function t = checkTimes(times, nA, nE)
if ~isstruct(times) || ~isscalar(times) || ~all(isfield(times, {'accel_s', 'skidpad_s', 'autocross_s', 'endurance_s'}))
    error('fsScoreTimes:times', 'times must be a struct with .accel_s, .skidpad_s, .autocross_s (1 x %d), .endurance_s (1 x %d), s.', nA, nE);
end
t = struct('a', times.accel_s, 's', times.skidpad_s, 'ax', reshape(times.autocross_s, 1, []), 'en', reshape(times.endurance_s, 1, []));
if ~isscalar(t.a) || ~isscalar(t.s) || numel(t.ax) ~= nA || numel(t.en) ~= nE
    error('fsScoreTimes:times', 'times: accel_s / skidpad_s must be scalars, autocross_s 1 x %d and endurance_s 1 x %d (one per ctx course); got %d and %d.', ...
        nA, nE, numel(t.ax), numel(t.en));
end
all4 = [t.a, t.s, t.ax, t.en];
if ~isnumeric(all4) || any(~isfinite(all4)) || any(all4 <= 0)
    error('fsScoreTimes:times', 'every time must be positive and finite (s): a car that does not finish is an error, not Pmin.');
end
end

function M = against(t, mode, Tmin, cT, Pmax, rules, wA, wE)
% points of the times against one benchmark (Tmin set + Pmax)
f = rules.TmaxFactor; pf = rules.PminFraction;
switch mode
    case 'meanLap'
        T = [t.a, t.s, mean(t.ax), mean(t.en)];
        [P, per] = fsDynamicPoints(T, Tmin, Pmax, rules);
        capped = min(per, Pmax);
        M = struct('timesSummary', T, 'P', P, 'per', per, 'capped', capped, ...
            'pA', nan(size(t.ax)), 'pAc', nan(size(t.ax)), 'pE', nan(size(t.en)), 'pEc', nan(size(t.en)));
    case 'perCourse'
        p12 = coursePoints([t.a, t.s], Tmin(1:2), Pmax(1:2), f(1:2), pf(1:2));
        pA = coursePoints(t.ax, cT.autocross, Pmax(3), f(3), pf(3));
        pE = coursePoints(t.en, cT.endurance, Pmax(4), f(4), pf(4));
        pAc = min(pA, Pmax(3)); pEc = min(pE, Pmax(4));
        per = [p12, sum(wA .* pA), sum(wE .* pE)];
        capped = [min(p12, Pmax(1:2)), sum(wA .* pAc), sum(wE .* pEc)];
        M = struct('timesSummary', [t.a, t.s, sum(wA .* t.ax), sum(wE .* t.en)], 'P', sum(per), 'per', per, 'capped', capped, ...
            'pA', pA, 'pAc', pAc, 'pE', pE, 'pEc', pEc);
    otherwise
        error('fsScoreTimes:ctx', 'Unknown scoringMode ''%s'' (meanLap | perCourse).', mode);
end
end

function p = coursePoints(T, Tmin, Pmax, f, pf)
% D 9.1.1 per course (same expression as fsDynamicPoints), T / Tmin row vectors of equal length or scalar Pmax / f / pf
if any(~isfinite(Tmin)) || any(Tmin <= 0)
    error('fsScoreTimes:ctx', 'a course Tmin is not a positive finite time: the context is incomplete for perCourse scoring.');
end
Tmax = f .* Tmin; pmin = pf .* Pmax;
Tc = min(T, Tmax);
p = (Pmax - pmin) .* ((Tmax - Tc) ./ (Tmax - Tmin)).^2 + pmin;
end

function C = courseOut(info, t, Tmin, p, pc, sTmin, sp)
C = struct('slug', {info.slug}, 'kind', {info.kind}, 'weight', info.weight, 't_s', t, 'Tmin_s', Tmin, ...
    'pointsUncapped', p, 'pointsCapped', pc, 'stretchTmin_s', sTmin, 'stretchPointsUncapped', sp);
end

function E = efficiencyPoints(times, t, ctx, want, wE)
% FS 2027 D 9.4 (tests/baseline/legacy_chain/mr003FsDirectEff.m lines 21-27 with ctx constants; Pmax from ctx.Pmax.efficiency)
X = ctx.efficiency; Pe = ctx.Pmax.efficiency;
E = struct('uncapped', NaN, 'capped', NaN, 'Pmax', Pe, 'note', '', 'info', []);
if isequal(want, false), E.note = 'not requested (efficiency = false)'; return, end
if ~isfinite(X.EFmin)
    if isequal(want, true), error('fsScoreCar:efficiency', 'Efficiency requested but ctx.efficiency.EFmin is not set: %s', X.note); end
    E.note = X.note; return
end
if ~all(isfield(times, {'enduranceFuel_kg', 'enduranceLapLength_m'}))
    error('fsScoreTimes:efficiency', 'Efficiency is scored (EFmin set): times.enduranceFuel_kg and times.enduranceLapLength_m (1 x nE) are required.');
end
fk = reshape(times.enduranceFuel_kg, 1, []); Lm = reshape(times.enduranceLapLength_m, 1, []);
if numel(fk) ~= numel(t.en) || numel(Lm) ~= numel(t.en) || any(~isfinite([fk Lm])) || any([fk Lm] <= 0)
    error('fsScoreTimes:efficiency', 'enduranceFuel_kg / enduranceLapLength_m must be %d positive finite values.', numel(t.en));
end
EFmax = X.EFmaxFactor * X.EFmin;
switch ctx.scoringMode
    case 'meanLap'
        nL = round(X.raceDistance_m / mean(Lm));
        fuel = mean(fk) * nL * X.fuelCorrection; Ttot = mean(t.en) * nL;
        EF = Ttot^2 * fuel;
        eff = Pe * ((EFmax - min(EF, EFmax)) / (EFmax - X.EFmin))^2;
        E.uncapped = eff; E.capped = min(eff, Pe);
        E.note = sprintf('D 9.4 on the mean Endurance lap (uncalibrated fuelModelSI): %s', X.note);
    case 'perCourse'
        nL = round(X.raceDistance_m ./ Lm);
        fuel = fk .* nL * X.fuelCorrection; Ttot = t.en .* nL;
        EF = Ttot.^2 .* fuel;
        eff = Pe * ((EFmax - min(EF, EFmax)) ./ (EFmax - X.EFmin)).^2;
        E.uncapped = sum(wE .* eff); E.capped = sum(wE .* min(eff, Pe));
        E.note = sprintf(['D 9.4 per Endurance course against ONE EFmin (course-independent - EF scales with T^2, so a ' ...
            'course-specific EFmin is an open item), weighted like Endurance (uncalibrated fuelModelSI): %s'], X.note);
end
E.info = struct('EF_s2kg', EF, 'EFmin_s2kg', X.EFmin, 'fuel_kg', fuel, 'laps', nL, 'enduranceTotal_s', Ttot);
end
