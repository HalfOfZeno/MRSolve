function [carOut, S] = stageDimensions(car, ctx, opts)
%STAGEDIMENSIONS Wheelbase and track as design variables (25 Oct 2026, MR001).
%
%   [carOut, S] = stageDimensions(car, ctx, opts)
%     opts.wheelbaseGrid    m   (default [1.525 1.55 1.60 1.65]; V.1.2 floor 1.525)
%     opts.trackFrontGrid   m   (default [1.15 1.20 1.25])
%     opts.rearTrackRatio   rear / front track (default: the car's own; V.1.3.2 >= 0.75)
%     opts.massPerWheelbase_kgPerM   frame mass per metre of wheelbase
%                           (default car.chassis.massPerWheelbase_kgPerM, else 12)
%     opts.slalom           true (default unless quick): run the transient
%                           slalom at the rules spacing on the best 3 and
%                           report their max slalom speed - the yaw-inertia
%                           cost of a long wheelbase the QSS cannot see
%     opts.quick            3 x 2 grid, no slalom
%   S.grid (table: wheelbase, trackFront, trackRear, mass, rulesOk, points,
%          slalomVmax), S.best, S.lines, S.accepted
%
% WHAT THE POINTS SEE. The QSS point mass feels the wheelbase only through
% the longitudinal load transfer (h / L) and the mass it costs, and the
% track through the lateral load transfer (h / t) and the load sensitivity
% of the tyre - both push toward "longer and wider" (Smith ch. 2; Guiggiani
% 3.4). What they do NOT see: the yaw inertia and the slalom / hairpin
% agility a long wheelbase costs (transient only), the overall-width
% envelope (the courses' 3 m lane minus the car - the racing line margin
% grows with the track), the packaging. Hence the slalom check on the
% finalists and the rule gates; the team chooses from the table.
%
% HOW THE CAR IS RESIZED. The geometry inputs change; the sprung component
% positions stretch with the wheelbase (the layout keeps its proportions, so
% the weight bias is held and the yaw inertia grows as it physically
% would); the wheel rows follow the wheel centres (mr001PlaceWheels); the
% frame row gains massPerWheelbase per metre. The hardpoints: an MR001 car
% re-seeds from the inputs (mr001Seed); any other car has its rear corner
% translated in X and both corners' outboard points moved in Y by half the
% track change (the kinematics are kept, the geometry is re-optimised after
% this stage anyway).
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
quick = getfield_or(opts, 'quick', false);
wbG = getfield_or(opts, 'wheelbaseGrid', ternary(quick, [1.525 1.60], [1.525 1.55 1.60 1.65]));
tfG = getfield_or(opts, 'trackFrontGrid', ternary(quick, [1.15 1.25], [1.15 1.20 1.25]));
rr  = getfield_or(opts, 'rearTrackRatio', car.geometry.trackRear_m / car.geometry.trackFront_m);
kgPerM = getfield_or(opts, 'massPerWheelbase_kgPerM', getfield_or(car.chassis, 'massPerWheelbase_kgPerM', 12));
doSlalom = getfield_or(opts, 'slalom', ~quick);
[WB, TF] = ndgrid(wbG, tfG); WB = WB(:); TF = TF(:); n = numel(WB);
pts = -inf(n, 1); mass = nan(n, 1); ok = false(n, 1); vmax = nan(n, 1);
cars = cell(n, 1);
for k = 1:n
    prog((k - 1) / n, sprintf('dimensions: wheelbase %.3f m, track %.3f / %.3f m', WB(k), TF(k), TF(k) * rr));
    try
        c = applyDims(car, WB(k), TF(k), TF(k) * rr, kgPerM);
        r = checkRules(c); ok(k) = r.allPass;
        mass(k) = c.mass.total_kg;
        if ok(k), pts(k) = robustPoints(c, ctx); end
        cars{k} = c;
    catch ME
        warning('stageDimensions:combo', 'wheelbase %.3f / track %.3f failed: %s', WB(k), TF(k), ME.message);
    end
end
[pBest, iBest] = max(pts);
if ~isfinite(pBest), carOut = car; S = struct('accepted', false, 'note', 'no feasible wheelbase / track in the grid', 'lines', {{}}); return; end
% the transient slalom on the finalists (yaw agility the QSS cannot see)
if doSlalom
    [~, order] = sort(pts, 'descend'); fin = order(1:min(3, nnz(isfinite(pts))));
    for k = fin(:)'
        prog(0.9, sprintf('dimensions: slalom check %.3f / %.3f m', WB(k), TF(k)));
        try
            sl = maneuverSlalom(cars{k}, 12, 9.14, struct('findMaxSpeed', true));
            vmax(k) = sl.maxSpeed_mps;
        catch
            vmax(k) = NaN;
        end
    end
end
carOut = cars{iBest};
S = struct('accepted', true, 'best', struct('wheelbase_m', WB(iBest), 'trackFront_m', TF(iBest), 'trackRear_m', TF(iBest) * rr), ...
    'pointsBest', pBest, 'lines', {{}});
S.grid = table(WB, TF, TF * rr, mass, ok, pts, vmax, 'VariableNames', {'wheelbase_m', 'trackFront_m', 'trackRear_m', 'mass_kg', 'rulesOk', 'points', 'slalomVmax_mps'});
S.note = sprintf('best wheelbase %.3f m, track %.3f / %.3f m (%.1f pts, %.1f kg); frame charged %g kg per m of wheelbase', ...
    WB(iBest), TF(iBest), TF(iBest) * rr, pBest, mass(iBest), kgPerM);
if doSlalom && any(isfinite(vmax))
    [vBest, iv] = max(vmax);
    S.note = sprintf('%s; slalom Vmax %.1f m/s at the best vs %.1f m/s best-of-finalists (wheelbase %.3f)', S.note, vmax(iBest), vBest, WB(iv));
end
S.lines = {['dimensions: ' S.note]};
for k = 1:n
    S.lines{end+1} = sprintf('  L %.3f  t %.3f/%.3f  mass %6.1f kg  rules %d  points %7.2f  slalom %5.1f m/s', WB(k), TF(k), TF(k)*rr, mass(k), ok(k), pts(k), vmax(k)); %#ok<AGROW>
end
end

function c = applyDims(car, wb, tf, tr, kgPerM)
c = car;
wb0 = car.geometry.wheelbase_m;
c.geometry.wheelbase_m = wb; c.geometry.trackFront_m = tf; c.geometry.trackRear_m = tr;
c.geometry.overallWidth_m = max(tf, tr) + c.geometry.overallWidthAllowance_m;
if isfield(c.sim, 'racingLine'), c.sim.racingLine.margin_m = 0.3 + c.geometry.overallWidth_m / 2; end
% sprung layout stretches with the wheelbase; the frame pays for the length
C = c.mass.components;
for k = 1:numel(C)
    if C(k).sprung, C(k).x_mm = C(k).x_mm * wb / wb0; end
end
r = find(strncmpi({C.name}, 'Chassis frame', 13), 1);
if ~isempty(r), C(r).mass_kg = C(r).mass_kg + (wb - wb0) * kgPerM; end
c.mass.components = C;
if isfield(c.mass, 'fromComponents'), c.mass = rmfield(c.mass, 'fromComponents'); end
c.mass.useComponents = true;
% hardpoints
if strcmp(getfield_or(c.meta, 'iteration', ''), 'MR001')
    [c.geometry.hpFront, c.geometry.hpRear] = mr001Seed(c);
else
    dx = (wb - wb0) * 1000; dyF = (tf - car.geometry.trackFront_m) * 500; dyR = (tr - car.geometry.trackRear_m) * 500;
    c.geometry.hpFront = moveCorner(c.geometry.hpFront, 0, dyF);
    c.geometry.hpRear  = moveCorner(c.geometry.hpRear, dx, dyR);
end
c.geometry.wheelbaseBallJoint_mm = c.geometry.hpRear.lower.ballJoint0(1) - c.geometry.hpFront.lower.ballJoint0(1);
c = mr001PlaceWheels(c);                                   % wheel rows on the (moved) hardpoint wheel centres
c = carRederiveTotals(c);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c = carDerive(c);
end

function hp = moveCorner(hp, dx, dy)
% every point moves dx in X; only the OUTBOARD points move dy (the frame
% side stays where it is)
out = {'wheel', 'center0'; 'upper', 'ballJoint0'; 'lower', 'ballJoint0'; 'tie', 'outer0'; 'pushrod', 'inboardOnArm'};
inb = {'upper', 'axisPoint'; 'lower', 'axisPoint'; 'tie', 'inner0'; 'bellcrank', 'pivot'; 'bellcrank', 'pushrodArmPoint0'; ...
       'bellcrank', 'damperArmPoint0'; 'damper', 'chassisPoint'; 'driveshaft', 'inboardPoint'};
for k = 1:size(out, 1)
    if isfield(hp, out{k, 1}) && isfield(hp.(out{k, 1}), out{k, 2}), hp.(out{k, 1}).(out{k, 2}) = hp.(out{k, 1}).(out{k, 2}) + [dx dy 0]; end
end
for k = 1:size(inb, 1)
    if isfield(hp, inb{k, 1}) && isfield(hp.(inb{k, 1}), inb{k, 2}), hp.(inb{k, 1}).(inb{k, 2}) = hp.(inb{k, 1}).(inb{k, 2}) + [dx 0 0]; end
end
for w = {'upper', 'lower'}
    if isfield(hp.(w{1}), 'legPoints'), hp.(w{1}).legPoints = hp.(w{1}).legPoints + [dx 0 0]; end
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
