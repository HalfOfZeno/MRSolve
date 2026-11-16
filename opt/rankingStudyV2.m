function ranking = rankingStudyV2(car, ctx, opts)
%RANKINGSTUDYV2 Price the corner geometry quantities on the MRSolve scorer (fsScoreCar 'qss', a sealed context) - the
% re-pricing of the ranked corner targets (user, 16 Nov 2026: "Re-price + F/R polish"). opt/rankingStudy.m priced them
% with the LEGACY lap sim (build_ggv + lap_sim + scoring/points_*) on an older car; this sweeps the same quantities
% through fsScoreCar, which re-optimises the anti-roll bars at every point (the balance retune rankingStudy did with
% its LLTD scalar), so PointsAtStake is what the geometry itself is worth to THIS scorer.
%
%   ranking = rankingStudyV2(car, ctx)          ranking = rankingStudyV2(car, ctx, opts)
%   opts.quantities  cellstr (default: rollCamberFront/Rear, rcHeightFront/Rear, antiDive, antiSquat)
%   opts.nSweep      points per quantity (default 5)
%   opts.ranges      struct of [lo hi] per quantity (defaults below: the realistic FS ranges of rankingStudy)
%   opts.outFile     '' (default: none) or a .mat path (rankedTargets(car, outFile) reads it)
%   opts.progress    @(fraction, message)
% Overrides travel through car.kinOverride (lapsim/transient/transientBuildModel): rollCamberCoeff [F R] (camber to
% ground per degree of body roll, 1 = rigid; set by scaling the travel camber gain about static), rcHeight_m [F R]
% (static roll-centre height; the roll migration shape is kept), antiDive / antiSquat (fractions). One quantity moves
% at a time; the rest stay at the car's own values.
% ranking: table Quantity, LTSField, Optimum, PointsAtStake, Skidpad, Autocross, Endurance, Efficiency, Sweep (table
% Value / Points / Capped / PerEvent), sorted by PointsAtStake - the columns rankedTargets reads (LTSField, Sweep).
if nargin < 3 || isempty(opts), opts = struct(); end
nS = getfield_or(opts, 'nSweep', 5); prog = getfield_or(opts, 'progress', @(f, m) []);
def = {
 % name               LTSField                       label                                range        field (kinOverride)  idx
 'rollCamberFront',  'roll_camber_coeff_front',     'Roll camber coefficient, front',     [0.30 0.90], 'rollCamberCoeff',   1
 'rollCamberRear',   'roll_camber_coeff_rear',      'Roll camber coefficient, rear',      [0.30 0.90], 'rollCamberCoeff',   2
 'rcHeightFront',    'roll_center_height_front_m',  'Roll centre height, front (m)',      [0.00 0.10], 'rcHeight_m',        1
 'rcHeightRear',     'roll_center_height_rear_m',   'Roll centre height, rear (m)',       [0.01 0.12], 'rcHeight_m',        2
 'antiDive',         'anti_dive_front',             'Anti-dive, front (fraction)',        [0.00 0.50], 'antiDive',          1
 'antiSquat',        'anti_squat_rear',             'Anti-squat, rear (fraction)',        [0.00 0.50], 'antiSquat',         1};
q = getfield_or(opts, 'quantities', def(:, 1)');
rg = getfield_or(opts, 'ranges', struct());
rows = def(ismember(def(:, 1), q), :);
d0 = carDerive(rmfieldIf(car, 'derived'));
base = baseValues(car, d0);
names = {}; fields = {}; optimum = []; atStake = []; perEvent = zeros(0, 4); sweeps = {};
nTot = size(rows, 1) * nS; done = 0;
for i = 1:size(rows, 1)
    r = getfield_or(rg, rows{i, 1}, rows{i, 4});
    vals = linspace(r(1), r(2), nS)';
    P = nan(nS, 1); Pc = P; PE = nan(nS, 4);
    for k = 1:nS
        c = car; ko = getfield_or(c, 'kinOverride', struct());
        v = getfield_or(ko, rows{i, 5}, base.(rows{i, 5})); v(rows{i, 6}) = vals(k); ko.(rows{i, 5}) = v; c.kinOverride = ko;
        try
            S = fsScoreCar(c, ctx, 'qss');
            P(k) = S.pointsUncapped.total; Pc(k) = S.pointsCapped.total;
            pe = S.pointsUncapped.perEvent(:)'; PE(k, 1:min(4, numel(pe))) = pe(1:min(4, numel(pe)));
        catch err
            warning('rankingStudyV2:point', '%s = %g failed: %s', rows{i, 1}, vals(k), err.message);
        end
        done = done + 1; prog(done / nTot, sprintf('%s = %.3g: %.2f pts', rows{i, 1}, vals(k), P(k)));
    end
    [pm, im] = max(P); names{end + 1, 1} = rows{i, 3}; fields{end + 1, 1} = rows{i, 2}; %#ok<AGROW>
    optimum(end + 1, 1) = vals(im); atStake(end + 1, 1) = pm - min(P); %#ok<AGROW>
    perEvent(end + 1, :) = max(PE, [], 1) - min(PE, [], 1); %#ok<AGROW>
    sweeps{end + 1, 1} = table(vals, P, Pc, PE, 'VariableNames', {'Value', 'Points', 'Capped', 'PerEvent'}); %#ok<AGROW>
end
ranking = table(names, fields, optimum, atStake, perEvent(:, 2), perEvent(:, 3), perEvent(:, 4), perEvent(:, 1), sweeps, ...
    'VariableNames', {'Quantity', 'LTSField', 'Optimum', 'PointsAtStake', 'Skidpad', 'Autocross', 'Endurance', 'Accel', 'Sweep'});
ranking = sortrows(ranking, 'PointsAtStake', 'descend');
ranking.Properties.UserData = struct('ctx', ctx.name, 'ctxHash', ctx.hash, 'car', getfield_or(getfield_or(car, 'meta', struct()), 'name', ''), ...
    'base', base, 'nSweep', nS, 'date', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), ...
    'note', 'fsScoreCar qss, bars re-optimised at every point; kinOverride one quantity at a time');
of = getfield_or(opts, 'outFile', '');
if ~isempty(of), save(of, 'ranking'); end
end

function b = baseValues(car, d)
% the car's own values of every override quantity (so a sweep moves only its own)
t = 1000 * [car.geometry.trackFront_m, car.geometry.trackRear_m] / 2;                % half tracks, mm
gF = slopeAt0(d.travelCurves.front.travel_mm, d.travelCurves.front.camber_deg);     % deg / mm of bump
gR = slopeAt0(d.travelCurves.rear.travel_mm, d.travelCurves.rear.camber_deg);
b.rollCamberCoeff = 1 + [gF gR] .* t * pi / 180;
b.rcHeight_m = [interp1(d.rollCurves.rollF, d.rollCurves.rcHeightF_mm, 0, 'linear', 'extrap'), ...
                interp1(d.rollCurves.rollR, d.rollCurves.rcHeightR_mm, 0, 'linear', 'extrap')] / 1000;
b.antiDive = d.antiDiveFront_pct / 100; b.antiSquat = d.antiSquatRear_pct / 100;
end

function g = slopeAt0(z, y)
z = z(:); y = y(:); ok = isfinite(z) & isfinite(y);
g = interp1(z(ok), gradient(y(ok), z(ok)), 0, 'linear', 'extrap');
end

function s = rmfieldIf(s, f)
if isfield(s, f), s = rmfield(s, f); end
end
