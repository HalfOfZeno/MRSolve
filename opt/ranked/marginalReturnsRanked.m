function T = marginalReturnsRanked(car, corner, opts)
%MARGINALRETURNSRANKED How tightly each ranked-optimizer stage target is
% worth holding (24 Oct 2026). The ranking study (opt/rankingStudy.m ->
% reports/ranking/ranking.mat) sweeps every priced geometry quantity and
% records Points(Value); near its optimum the curve is flat, so being a
% little off costs nothing, and only further out does the marginal cost of
% being off-target grow. The recommended tolerance is the distance from the
% optimum inside which the marginal points per unit of distance stay below
% opts.kneeFrac x the peak marginal cost seen anywhere on the sweep - the
% band where the lexicographic optimizer should stop fighting for the
% target and leave the freedom to the later stages.
%
%   T = marginalReturnsRanked(car, 'front' | 'rear')
%   T = marginalReturnsRanked(car, corner, opts)
%     opts.kneeFrac     (default 0.10)
%     opts.rankingFile  (default reports/ranking/ranking.mat; '' = none)
%   T: one row per corner stage of rankedTargets(car).(corner).corner:
%      metric, type, target (as text), currentTol, recommendedTol, units,
%      optimum, pointsAtStake, peakMarginal (points per unit), pointsWithinTol
%      (points lost at the edge of the recommended band), note. Stages the
%      ranking does not price (bump steer, anti, steering) keep their
%      kinematicTargets band and currentTol with recommendedTol = NaN; with
%      no ranking study on disk every row says so.
if nargin < 3 || isempty(opts), opts = struct(); end
corner = validatestring(corner, {'front', 'rear'});
kneeFrac = getfield_or(opts, 'kneeFrac', 0.10);
if isfield(opts, 'rankingFile')
    [Tg, source] = rankedTargets(car, opts.rankingFile);
    rankingFile = opts.rankingFile;
else
    [Tg, source] = rankedTargets(car);
    rankingFile = fullfile(suiteRoot(), 'reports', 'ranking', 'ranking.mat');
end
S = [];
if ~isempty(rankingFile) && isfile(rankingFile)
    L = load(rankingFile);
    if isfield(L, 'ranking'), S = L.ranking; end
end
% the ranking's field and unit for each stage metric
map = struct('rollCamber', {{['roll_camber_coeff_' corner], 1, 'deg/deg'}}, ...
             'rcHeight',   {{['roll_center_height_' corner '_m'], 1000, 'mm'}});
stages = Tg.(corner).corner;
nS = numel(stages);
rows = cell(nS, 11);
for q = 1:nS
    st = stages(q);
    tgt = st.target; if numel(tgt) == 2, tgtText = sprintf('[%.4g %.4g]', tgt(1), tgt(2)); else, tgtText = sprintf('%.4g', tgt(1)); end
    units = stageUnits(st.metric);
    row = {st.metric, st.type, tgtText, st.tol, NaN, units, NaN, NaN, NaN, NaN, ''};
    if isempty(S)
        row{11} = 'no ranking study on disk (kinematicTargets band)';
    elseif isfield(map, st.metric)
        m = map.(st.metric);
        i = find(strcmp(S.LTSField, m{1}), 1);
        if isempty(i) || ~ismember('Sweep', S.Properties.VariableNames) || isempty(S.Sweep{i})
            row{11} = 'ranked quantity without a sweep in the ranking study';
        else
            sw = S.Sweep{i};
            A = toleranceFromSweep(sw.Value(:)' * m{2}, sw.Points(:)', kneeFrac);
            row{5} = A.tol; row{6} = m{3}; row{7} = A.optimum; row{8} = S.PointsAtStake(i);
            row{9} = A.peakMarginal; row{10} = A.pointsWithinTol;
            row{11} = A.note;
        end
    else
        row{11} = 'not priced by the ranking study (QSS lap sim cannot see it): keep the kinematicTargets band';
    end
    rows(q, :) = row;
end
T = cell2table(rows, 'VariableNames', {'metric', 'type', 'target', 'currentTol', 'recommendedTol', 'units', ...
    'optimum', 'pointsAtStake', 'peakMarginal', 'pointsWithinTol', 'note'});
T.metric = string(T.metric); T.type = string(T.type); T.target = string(T.target); T.units = string(T.units); T.note = string(T.note);
T.Properties.UserData = struct('corner', corner, 'source', source, 'kneeFrac', kneeFrac);
end

function A = toleranceFromSweep(v, P, kneeFrac)
% v ascending sweep values (stage units), P the points at them. Fine pchip
% grid; the optimum is the points peak; on each side walk away from it and
% stop where |dP/dv| first exceeds kneeFrac x the peak |dP/dv| of the whole
% sweep; the tolerance is the smaller of the two distances (a side with no
% room - the optimum on the range edge - does not count).
A = struct('tol', NaN, 'optimum', NaN, 'peakMarginal', NaN, 'pointsWithinTol', NaN, 'note', '');
ok = isfinite(v) & isfinite(P);
v = v(ok); P = P(ok);
if numel(v) < 3, A.note = 'sweep too short'; return, end
[v, o] = sort(v); P = P(o);
nF = max(401, 40 * numel(v));
vf = linspace(v(1), v(end), nF);
Pf = interp1(v, P, vf, 'pchip');
dP = abs(gradient(Pf, vf));
A.peakMarginal = max(dP);
[Pmax, ipk] = max(Pf);
A.optimum = vf(ipk);
if A.peakMarginal <= 1e-12 || (max(P) - min(P)) < 1e-9
    A.tol = abs(v(end) - v(1)); A.pointsWithinTol = 0;
    A.note = 'flat: the whole swept range is within the band';
    return
end
thr = kneeFrac * A.peakMarginal;
dist = nan(1, 2);
% to the right of the optimum
if ipk < nF
    j = find(dP(ipk+1:end) > thr, 1);
    if isempty(j), dist(1) = vf(end) - vf(ipk); else, dist(1) = vf(ipk + j - 1) - vf(ipk); end
end
% to the left
if ipk > 1
    j = find(fliplr(dP(1:ipk-1)) > thr, 1);
    if isempty(j), dist(2) = vf(ipk) - vf(1); else, dist(2) = vf(ipk) - vf(ipk - j + 1); end
end
d = dist(isfinite(dist));
if isempty(d), A.note = 'optimum on the range edge'; return, end
A.tol = min(d);
edges = [A.optimum + A.tol, A.optimum - A.tol];
edges = edges(edges >= vf(1) & edges <= vf(end));
if isempty(edges), A.pointsWithinTol = 0; else, A.pointsWithinTol = Pmax - min(interp1(vf, Pf, edges)); end
A.note = sprintf('marginal cost of being off-target stays under %.0f %% of its peak inside +-%.3g (%.2f points at the band edge)', 100 * kneeFrac, A.tol, A.pointsWithinTol);
end

function u = stageUnits(metric)
switch metric
    case 'rollCamber', u = 'deg/deg';
    case {'rcHeight', 'rcMigration', 'scrub', 'trail'}, u = 'mm';
    case 'bumpSteer', u = 'deg/mm';
    case {'kpi', 'caster'}, u = 'deg';
    case {'anti', 'ackermann'}, u = '%';
    otherwise, u = '-';
end
end

function r = suiteRoot()
r = fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
