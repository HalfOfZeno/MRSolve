function [carOut, R] = optimizeFrameLayout(carRef, RS, opts)
%OPTIMIZEFRAMELAYOUT MR003 step 1 (2 Nov 2026): the frame STATIONS (Front
% Hoop / cockpit X, Main Hoop X and lean, engine gap, wheelbase, diff X) and
% the free component positions, chosen for event points across the aero
% configurations, with the SES / regulation layer as a hard constraint.
%
%   [carOut, R] = optimizeFrameLayout(carRef, RS)
%   [carOut, R] = optimizeFrameLayout(carRef, RS, opts)
%   carRef   the MR002E CAD car (car/carMR002Eref.m) - masses are INPUTS
%   RS       responseSurface of points over [frontFraction cgHeight_m
%            totalMass_kg wheelbase_m K_NmPerDeg], one column per aero config
%            (opts.configs order)
%   opts.configs      {'none','front','full'};  opts.weights (default equal)
%   opts.wIzz         points per kg m^2 of yaw inertia (default 0.15, as
%                     optimizeMassLayout: the QSS cannot see Izz)
%   opts.lb / opts.ub bounds on [dxD dMH lean gE L dd] (mm, deg)
%   opts.free         components the optimizer places inside layoutEnvelope
%   opts.fixedVars    struct of station values to hold (e.g. struct('lean', 8.5))
%   opts.nStarts      multistart count (default 8)
%   opts.x0           seed stations (struct of names; start 1 starts there), opts.maxEvals per start (default 6000)
%   opts.rules        options for checkFrameRules (margins, half-shaft limit)
%   opts.cv           CV joint limits (chassis/halfShaftSweep: .articulationMax_deg .plungeMax_mm .travel_mm): the rear
%                     half shafts over the wheel travel become HARD constraints (15 Nov 2026, user); [] = none
%   opts.cvCar        car whose rear wheel centre the sweep uses (default carRef)
%   opts.refSetupX    the reference car's values of the surface's extra dimensions (default its ARB pair, MR005-F)
%   R.v (stations), R.S, R.rules (table), R.pred (per config, points),
%   R.ref (same for carRef), R.moves, R.lines
%
% The objective is ALGEBRA on the response surface (milliseconds), so the
% search can afford many starts; the expensive physics was spent once on the
% surface. Every result must be re-checked with the full lap sim (the dev
% script does) - the surface is only trusted inside its sampled box, which is
% why the box is a constraint here.
if nargin < 3 || isempty(opts), opts = struct(); end
B = getfield_or(opts, 'base', frameBaseMR002E());
cfg = getfield_or(opts, 'configs', {'none', 'front', 'full'});
w = getfield_or(opts, 'weights', ones(1, numel(cfg)) / numel(cfg));
wIzz = getfield_or(opts, 'wIzz', 0.15);
names = {'dxD', 'dzH', 'dFH', 'dMH', 'lean', 'gE', 'L', 'dd', 'dzE', 'thE', 'dzd'};   % 16 Nov 2026: + engine height / pitch, diff height
lb = getfield_or(opts, 'lb', [-300 -150 -250 -60 0 0 1525 -100 -60 -10 -60]);   % search box only: the rules layer and the surface box decide (2 Nov 2026: no hand bound on the cockpit)
ub = getfield_or(opts, 'ub', [ 100   50   60 200 9.99 250 1700 200 60 10 60]);
fx = getfield_or(opts, 'fixedVars', struct());
for k = 1:numel(names)
    if isfield(fx, names{k}), lb(k) = fx.(names{k}); ub(k) = fx.(names{k}); end
end
free = getfield_or(opts, 'free', {'Fuel + tank', 'Radiator + cooling', 'Electrics + battery', 'Exhaust', 'Misc'});
rOpts = getfield_or(opts, 'rules', struct());
cvOpt = getfield_or(opts, 'cv', []); cvCar = getfield_or(opts, 'cvCar', carRef);
nStarts = getfield_or(opts, 'nStarts', 8);
% free-component coordinates: normalised 0..1 inside each (moving) envelope
L0 = layoutEnvelope(carRef); fvars = struct('name', {}, 'coord', {});
for k = 1:numel(free)
    e = L0(strncmpi({L0.name}, free{k}, numel(free{k})));
    for cc = {'x', 'y', 'z'}
        if numel(e.(cc{1})) == 2, fvars(end+1) = struct('name', free{k}, 'coord', cc{1}); end %#ok<AGROW>
    end
end
nS = numel(names); nF = numel(fvars);
nA = max(numel(RS.lo) - 5, 0);                     % setup dimensions in the surface (ARB front / rear): optimised with the layout

LB = [lb, zeros(1, nF), RS.lo(6:5+nA)]; UB = [ub, ones(1, nF), RS.hi(6:5+nA)];
span = UB - LB;                                   % a held variable has span 0: it stays at its value whatever u is
toX = @(u) LB + u .* span; toU = @(x) (x - LB) ./ max(span, eps);
    function [J, g, info] = evalX(x)
        v = cell2struct(num2cell(x(1:nS)), names, 2);
        S = frameStations(B, v);
        Rr = checkFrameRules(S, rOpts);
        fo = struct('fast', true); if ~isempty(Kfit), fo.frameMass_kg = Kfit.m0 * ([1 x(1:nS)] * Kfit.bm); end
        car = frameLayoutApply(carRef, B, S, fo);
        if ~isempty(Kfit), car.chassis.torsionalStiffness_NmPerDeg = Kfit.K0 * [1 x(1:nS)] * Kfit.b; end
        car = placeFree(car, fvars, x(nS+1:nS+nF)); setupX = x(nS+nF+1:end);
        [p, ins, P] = predictAll(car, setupX);
        J = -w * p(:) + wIzz * P.Izz_kgm2;
        gr = Rr.g(isfinite(Rr.g));
        g = [gr; ins(:)];
        if ~isempty(cvOpt), hsx = halfShaftSweep(cvCar, B, S, cvOpt); g = [g; hsx.g]; end
        info = struct('S', S, 'rules', Rr, 'car', car, 'points', p, 'P', P);
    end
    function [p, ins, Pfull] = predictAll(car, setupX)
        if nargin < 2, setupX = []; end
        p = nan(1, numel(cfg)); ins = [];
        for qq = 1:numel(cfg)
            c = wingMass(car, cfg{qq}); P = massProperties(c);
            xin = [P.frontFraction, P.cgHeight_m, P.total_kg, car.geometry.wheelbase_m, car.chassis.torsionalStiffness_NmPerDeg, setupX];
            if numel(xin) < numel(RS.lo), xin = [xin, (RS.lo(numel(xin)+1:end) + RS.hi(numel(xin)+1:end)) / 2]; end
            xin = xin(1:numel(RS.lo));                     % surface without setup dims (ARB solved inside the samples): drop them
            p(qq) = RS.predict(xin) * ((1:numel(cfg))' == qq);
            ins = [ins; RS.lo(:) - xin(:); xin(:) - RS.hi(:)]; %#ok<AGROW>   % stay inside the sampled box
            if strcmp(cfg{qq}, 'full'), Pfull = P; end
        end
        if ~exist('Pfull', 'var'), Pfull = P; end
    end
pen = getfield_or(opts, 'penalty', 50);       % points per (constraint unit)^2: a 1 mm / 1 deg violation costs more than any layout gain
    function J = objP(u)
        [J, g] = evalX(toX(u)); v = max(g, 0); J = J + pen * sum(v.^2) + pen * sum(v);
    end
% frame torsional stiffness: beam-FE response over the stations (frameTorsionFE,
% ~0.6 s per frame -> a linear fit on 30 LHS frames), scaled so the MR002E
% stations give the reference K (ratio use of the FE, see its header)
Kfit = [];
if strcmpi(getfield_or(opts, 'Kmodel', 'fe'), 'fe')
    nFE = 40; U = lhsdesign(nFE, nS); Xs = lb + U .* (ub - lb); kk = zeros(nFE, 1); mm = kk;
    for q = 1:nFE, T = frameTorsionFE(frameStations(B, cell2struct(num2cell(Xs(q, :)), names, 2))); kk(q) = T.K_NmPerDeg; mm(q) = T.mass_kg; end
    T0 = frameTorsionFE(frameStations(B, struct('dd', B.diff.x - B.L0))); kRef = T0.K_NmPerDeg;
    % 16 Nov 2026: the frame-mass reference is the AS-BUILT MR002E geometry the 32.8 kg CAD row belongs to - without the
    % pedal-box bulkhead push (B.pedalBox), so the push's extra front-bay tube counts against the candidate
    Bm = B; if isfield(Bm, 'pedalBox'), Bm = rmfield(Bm, 'pedalBox'); end
    T0m = frameTorsionFE(frameStations(Bm, struct('dd', B.diff.x - B.L0)));
    A = [ones(nFE, 1) Xs];
    Kfit = struct('b', A \ (kk / kRef), 'K0', carRef.chassis.torsionalStiffness_NmPerDeg, 'kRefFE', kRef, 'Xs', Xs, 'kk', kk, ...
        'bm', A \ (mm / T0m.mass_kg), 'm0', B.frame.mass, 'mRefFE', T0m.mass_kg);
    Kfit.r2 = 1 - sum((kk / kRef - A * Kfit.b).^2) / sum((kk / kRef - mean(kk / kRef)).^2);
end
x0 = [zeros(1, nS) 0.5 * ones(1, nF) (RS.lo(6:5+nA) + RS.hi(6:5+nA)) / 2];
x0(1:nS) = min(max([0 0 0 0 B.mh.lean 0 B.L0 B.diff.x - B.L0 0 0 0], lb), ub);
sx = getfield_or(opts, 'x0', []);                     % seed stations (struct, e.g. a previous solution) - 3 Nov 2026
if isstruct(sx), for k = 1:nS, if isfield(sx, names{k}), x0(k) = min(max(sx.(names{k}), lb(k)), ub(k)); end, end, end
u0 = toU(x0); u0(nS+1:nS+nF) = initFree(carRef, fvars);
po = optimoptions('patternsearch', 'Display', 'off', 'MaxFunctionEvaluations', getfield_or(opts, 'maxEvals', 6000), 'MeshTolerance', 1e-4, ...
    'InitialMeshSize', 0.25, 'UseCompletePoll', false);
rng(getfield_or(opts, 'seed', 3));
best = struct('J', inf, 'u', u0, 'feas', false);
starts = [u0; rand(nStarts - 1, nS + nF + nA)];
for s = 1:size(starts, 1)
    try
        [u, J] = patternsearch(@objP, starts(s, :), [], [], [], [], zeros(1, nS + nF + nA), ones(1, nS + nF + nA), [], po);
        [~, g] = evalX(toX(u)); feas = all(g <= 1e-3);
        if (feas && ~best.feas) || (feas == best.feas && J < best.J), best = struct('J', J, 'u', u, 'feas', feas); end
    catch ME
        warning('optimizeFrameLayout:start', 'start %d failed: %s', s, ME.message);
    end
end
% 16 Nov 2026: the search runs the FAST rule layer (no CAD-surface rows: engine / component clearances to the tubes);
% when the full layer rejects its pick, polish from there with the full layer (a short patternsearch), so the result
% is feasible under the same rules the stage gate checks (surface 3 picked an engine-to-harness-bar clearance of
% 9.3 mm < 15 that only the full layer sees)
if getfield_or(rOpts, 'fast', false) && getfield_or(opts, 'repairFull', true)
    rFull = rOpts; rFull.fast = false; rSave = rOpts; rOpts = rFull;
    [~, gF] = evalX(toX(best.u));
    if any(gF > 1e-3)
        poR = optimoptions(po, 'MaxFunctionEvaluations', getfield_or(opts, 'repairEvals', 800), 'InitialMeshSize', 0.05);
        try
            [uR, JR] = patternsearch(@objP, best.u, [], [], [], [], zeros(1, nS + nF + nA), ones(1, nS + nF + nA), [], poR);
            [~, gR] = evalX(toX(uR));
            if all(gR <= 1e-3) || JR < best.J, best = struct('J', JR, 'u', uR, 'feas', all(gR <= 1e-3)); end
        catch ME
            warning('optimizeFrameLayout:repair', 'full-rules repair failed: %s', ME.message);
        end
    end
    rOpts = rSave;
end
xb = toX(best.u);
if getfield_or(rOpts, 'fast', false)                    % MR005: the search ran the fast rule layer - the pick gets the full one
    % 16 Nov 2026: the pick is judged by the FULL layer ALONE (plus the surface box and the CV rows). The fast layer's
    % stand-in rows are conservative proxies of full-layer rows (engine box top vs the harness bar, 11.9 mm slack), so
    % adding them to the final check flagged legal picks infeasible (run 20261115T231502_dd83d9: R.feasible 0, gate pass)
    rSave = rOpts; rOpts.fast = false; [Jb, gb, info] = evalX(xb); rOpts = rSave;
else
    [Jb, gb, info] = evalX(xb);
end
R.setupX = xb(nS+nF+1:end);   % the surface's extra free variables (MR005-F: track front / rear) at the optimum
carOut = frameLayoutApply(carRef, B, info.S); carOut = placeFree(carOut, fvars, xb(nS+1:nS+nF));
if ~isempty(Kfit)
    kFE = frameTorsionFE(info.S); carOut.chassis.torsionalStiffness_NmPerDeg = Kfit.K0 * kFE.K_NmPerDeg / Kfit.kRefFE;
    carOut = frameLayoutApply(carRef, B, info.S, struct('frameMass_kg', Kfit.m0 * kFE.mass_kg / Kfit.mRefFE));
    carOut = placeFree(carOut, fvars, xb(nS+1:nS+nF)); carOut.chassis.torsionalStiffness_NmPerDeg = Kfit.K0 * kFE.K_NmPerDeg / Kfit.kRefFE;
    R.frameFE = kFE; R.Kfit = Kfit;
end
if nA >= 2, carOut.setup.arbFront_NmPerDeg = xb(nS+nF+1); carOut.setup.arbRear_NmPerDeg = xb(nS+nF+2); R.setup = xb(nS+nF+1:end); end
carOut = carRederiveTotals(carOut);
R.v = cell2struct(num2cell(xb(1:nS)), names, 2); R.S = info.S; R.rules = info.rules.table; R.feasible = all(gb <= 1e-3);
% 16 Nov 2026 (user: the chassis is defined by the pickups): the station WINDOW for the corner stage - each station
% variable swept alone across its box with the others at the pick, FULL rules; the window is the contiguous run around
% the pick that stays feasible and within opts.windowPts of its predicted points (surface points; the curves are kept so
% Step 7 can apply any threshold). One-variable slices: the true feasible set is larger where variables trade.
if getfield_or(opts, 'window', false)
    rSaveW = rOpts; rOpts.fast = false; dPts = getfield_or(opts, 'windowPts', 1); nW = getfield_or(opts, 'windowN', 13);
    p0 = info.points(end); W = struct('variable', {}, 'best', {}, 'lo', {}, 'hi', {}, 'grid', {}, 'pts', {}, 'feasible', {});
    for k = 1:nS
        if span(k) == 0, continue, end
        gk = unique([linspace(LB(k), UB(k), nW), xb(k)]); pk = nan(size(gk)); fk = false(size(gk));
        for q = 1:numel(gk)
            xq = xb; xq(k) = gk(q);
            try, [~, gq, iq] = evalX(xq); pk(q) = iq.points(end); fk(q) = all(gq <= 1e-3); catch, end
        end
        ok = fk & pk >= p0 - dPts; i0 = find(gk == xb(k), 1); okR = ok; okR(i0) = true;
        a = i0; while a > 1 && okR(a - 1), a = a - 1; end
        b = i0; while b < numel(gk) && okR(b + 1), b = b + 1; end
        W(end + 1) = struct('variable', names{k}, 'best', xb(k), 'lo', gk(a), 'hi', gk(b), 'grid', gk, 'pts', pk, 'feasible', fk); %#ok<AGROW>
    end
    R.window = W; R.windowPts = dPts; rOpts = rSaveW;
end
if ~isempty(cvOpt), R.halfShaft = halfShaftSweep(cvCar, B, info.S, cvOpt); end
R.pred = array2table(info.points, 'VariableNames', cfg); R.J = Jb; R.P = info.P;
% reference (MR002E stations) through the same surrogate
[pRef, ~, Pref] = predictAll(carRef, getfield_or(opts, 'refSetupX', [carRef.setup.arbFront_NmPerDeg carRef.setup.arbRear_NmPerDeg]));
R.ref = struct('pred', array2table(pRef, 'VariableNames', cfg), 'P', Pref);
C0 = carRef.mass.components; C1 = carOut.mass.components; mv = {};
for k = 1:numel(C1)
    d = [C1(k).x_mm - C0(k).x_mm, C1(k).y_mm - C0(k).y_mm, C1(k).z_mm - C0(k).z_mm];
    if any(abs(d) > 1) || abs(C1(k).mass_kg - C0(k).mass_kg) > 0.05
        mv(end+1, :) = {C1(k).name, C1(k).mass_kg, C0(k).x_mm, C1(k).x_mm, C1(k).y_mm, C0(k).z_mm, C1(k).z_mm}; %#ok<AGROW>
    end
end
R.moves = cell2table(mv, 'VariableNames', {'component', 'kg', 'x_from', 'x_to', 'y_to', 'z_from', 'z_to'});
R.lines = {sprintf('stations: dxD %+.1f  dzH %+.1f  dFH %+.1f  dMH %+.1f  lean %.2f deg  gE %.1f  L %.1f  dd %+.1f (mm); engine dz %+.1f pitch %+.2f deg, diff dz %+.1f -> FH X %.1f, MH base X %.1f, post X %.1f', xb(1:nS), info.S.fh.x, info.S.mh.x, info.S.post.x), ...
    sprintf('front %.1f %% -> %.1f %%, CG %.0f -> %.0f mm, mass %.1f -> %.1f kg, Izz %.1f -> %.1f, K %.0f -> %.0f N m/deg', ...
        100 * Pref.frontFraction, 100 * info.P.frontFraction, 1000 * Pref.cgHeight_m, 1000 * info.P.cgHeight_m, Pref.total_kg, info.P.total_kg, ...
        Pref.Izz_kgm2, info.P.Izz_kgm2, carRef.chassis.torsionalStiffness_NmPerDeg, carOut.chassis.torsionalStiffness_NmPerDeg), ...
    sprintf('predicted points (%s): %s -> %s', strjoin(cfg, '/'), mat2str(pRef, 5), mat2str(info.points, 5)), ...
    sprintf('feasible %d, rules failing %d', R.feasible, info.rules.nFailed)};
end

function c = wingMass(c, cfg)
C = c.mass.components;
iF = find(strncmpi({C.name}, 'Front wing', 10), 1); iR = find(strncmpi({C.name}, 'Rear wing', 9), 1);
switch cfg
    case 'none', C(iF).mass_kg = 0; C(iR).mass_kg = 0;
    case 'front', C(iR).mass_kg = 0;
end
c.mass.components = C;
end

function car = placeFree(car, fvars, u)
L = layoutEnvelope(car); C = car.mass.components;
for k = 1:numel(fvars)
    e = L(strncmpi({L.name}, fvars(k).name, numel(fvars(k).name)));
    i = find(strncmpi({C.name}, fvars(k).name, numel(fvars(k).name)), 1);
    b = e.(fvars(k).coord); C(i).([fvars(k).coord '_mm']) = b(1) + u(k) * (b(2) - b(1));
end
car.mass.components = C;
end

function u = initFree(car, fvars)
L = layoutEnvelope(car); C = car.mass.components; u = zeros(1, numel(fvars));
for k = 1:numel(fvars)
    e = L(strncmpi({L.name}, fvars(k).name, numel(fvars(k).name)));
    i = find(strncmpi({C.name}, fvars(k).name, numel(fvars(k).name)), 1);
    b = e.(fvars(k).coord); u(k) = min(max((C(i).([fvars(k).coord '_mm']) - b(1)) / (b(2) - b(1)), 0), 1);
end
end
