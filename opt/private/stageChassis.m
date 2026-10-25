function [carOut, S] = stageChassis(car, ctx, opts)
%STAGECHASSIS The chassis torsional-stiffness stage of optimizeEverything
% (24 Oct 2026): how stiff should the frame be? Each N m/deg costs tube mass
% (car.chassis.massPerStiffness_kgPerNmDeg) and buys balance authority - a
% soft frame pulls the elastic lateral-load-transfer split toward the
% sprung-mass split and lets the softer end roll more (vd/
% chassisComplianceLLTD.m, the per-axle roll factors in carDerive), so the
% bars stop controlling the balance. The stage sweeps the stiffness on the
% robust points WITH the mass penalty, picks the best, and reports the knee
% (sweep/marginalReturns.m) so the team sees where extra stiffness stops
% paying: the textbook result is ~3-5x the total roll stiffness
% (Milliken ch. 18; Deakin et al. SAE 2000-01-3554), beyond that it is
% weight, not points.
%
%   [carOut, S] = stageChassis(car, ctx, opts)
%     opts.chassisGrid        N m/deg values (default [600 900 1200 1600 2200 3000 4000 inf])
%     opts.massPerStiffness   kg per N m/deg (default car.chassis.massPerStiffness_kgPerNmDeg)
%     opts.reference_NmPerDeg the stiffness the mass table was weighed at
%                             (default: the car's own finite value, else 1200)
%     opts.chassisMinRatio    FLOOR: the stiffness may not be chosen below this
%                             multiple of the total axle roll stiffness
%                             (default 3; 0 = no floor). Points cannot see
%                             what a soft frame costs - the 24 Oct run on the
%                             fresh car picked the SOFTEST frame because the
%                             only priced effect was its mass - so the handling
%                             criterion is enforced as a constraint: the bars
%                             must move the balance as calculated (Milliken ch.
%                             18 / Deakin 2000: Kc >= 3-5 x (Kf + Kr)). Above
%                             the floor, points + mass decide.
%   S.grid, S.points, S.mass_kg, S.best, S.knee (marginalReturns), S.lines, S.accepted,
%   S.floor_NmPerDeg, S.bestUnconstrained
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
grid = getfield_or(opts, 'chassisGrid', ternary(getfield_or(opts, 'quick', false), [800 1600 3000 inf], [600 900 1200 1600 2200 3000 4000 inf]));
kgPer = getfield_or(opts, 'massPerStiffness', getfield_or(car.chassis, 'massPerStiffness_kgPerNmDeg', 0.004));
Kc0 = car.chassis.torsionalStiffness_NmPerDeg;
ref = getfield_or(opts, 'reference_NmPerDeg', ternary(isfinite(Kc0), Kc0, 1200));
Kphi = car.derived.KphiFront_NmPerDeg + car.derived.KphiRear_NmPerDeg;
pts = nan(size(grid)); mass = nan(size(grid));
for k = 1:numel(grid)
    prog((k - 1) / numel(grid), sprintf('chassis %s N m/deg', num2str(grid(k))));
    c = applyStiffness(car, grid(k), ref, kgPer);
    pts(k) = robustPoints(c, ctx);
    mass(k) = c.mass.total_kg;
end
minRatio = getfield_or(opts, 'chassisMinRatio', 3);
floorK = minRatio * Kphi;
ok = grid >= floorK;
if ~any(ok), ok(end) = true; end                       % the grid never reaches the floor: keep the stiffest
[~, iUnc] = max(pts);
pOk = pts; pOk(~ok) = -inf;
[pBest, iBest] = max(pOk);
carOut = applyStiffness(car, grid(iBest), ref, kgPer);
S = struct('grid', grid, 'points', pts, 'mass_kg', mass, 'best', grid(iBest), 'pointsBest', pBest, ...
    'Kc0', Kc0, 'KphiTotal_NmPerDeg', Kphi, 'massPerStiffness', kgPer, 'accepted', true, 'lines', {{}}, ...
    'floor_NmPerDeg', floorK, 'bestUnconstrained', grid(iUnc));
% the knee on the finite part of the grid (marginalReturns on the same objective)
fin = isfinite(grid);
if nnz(fin) >= 4 && exist('marginalReturns', 'file')
    try
        Rm = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', grid(fin), struct('n', nnz(fin), ...
            'metric', @(c, eo) robustPoints(applyStiffness(c, c.chassis.torsionalStiffness_NmPerDeg, ref, kgPer), ctx), ...
            'costPerUnit', kgPer, 'costName', 'kg'));
        S.knee = Rm.knee; S.plateau = Rm.plateau; S.marginal = Rm;
    catch ME
        S.knee = NaN; S.plateau = NaN; S.kneeError = ME.message;
    end
else
    S.knee = NaN; S.plateau = NaN;
end
S.note = sprintf('best %s N m/deg (%.1f pts, %.1f kg) above the handling floor %.0f (%gx the axle roll stiffness %.0f N m/deg); knee %.0f, plateau %.0f N m/deg', ...
    num2str(S.best), pBest, mass(iBest), floorK, minRatio, Kphi, S.knee, S.plateau);
if iUnc ~= iBest
    S.note = sprintf('%s; points alone would pick %s N m/deg (%.1f pts) - below the floor, i.e. the QSS cannot see what a soft frame costs', ...
        S.note, num2str(grid(iUnc)), pts(iUnc));
end
S.lines = {['chassis: ' S.note]};
for k = 1:numel(grid), S.lines{end+1} = sprintf('  Kc %6s N m/deg  mass %6.1f kg  points %7.2f', num2str(grid(k)), mass(k), pts(k)); end %#ok<AGROW>
end

function c = applyStiffness(car, Kc, ref, kgPer)
% set the stiffness and charge its mass to the chassis-frame row of the
% component table (or the scalar car_kg when the table is off)
c = car;
c.chassis.torsionalStiffness_NmPerDeg = Kc;
dm = (ternary(isfinite(Kc), Kc, 2 * ref) - ref) * kgPer;        % inf is priced as 2x the reference (a rigid frame still weighs something)
if getfield_or(c.mass, 'useComponents', false)
    r = find(strncmpi({c.mass.components.name}, 'Chassis frame', 13), 1);
    if ~isempty(r), c.mass.components(r).mass_kg = car.mass.components(r).mass_kg + dm; end
    if isfield(c.mass, 'fromComponents'), c.mass = rmfield(c.mass, 'fromComponents'); end
else
    c.mass.car_kg = car.mass.car_kg + dm;
end
c = carRederiveTotals(c);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c = carDerive(c);
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
