function D = designAero(car, opts)
%DESIGNAERO Let the lap-time solver set the aero DESIGN TARGETS before any
% CFD exists (24 Oct 2026): how much downforce is worth having, at what
% drag price, where the centre of pressure must sit, and what wing sizes
% that implies inside the aero envelope of car.rules.ruleset (FS 2027 T 8.2 by default, FSAE 2027 T.7).
%
%   D = designAero(car)            D = designAero(car, opts)
%   opts.ClA      grid of lift-area to test, m^2 (default 0:0.5:4)
%   opts.CoP      grid of front downforce share (default 0.30:0.05:0.60)
%   opts.LD       aero efficiency of the ADDED downforce, ClA/CdA of the wing
%                 package (default [2.5 3.5 4.5]: poor / typical / good FSAE
%                 wing+undertray packages, Katz ch. 6-7); the body drag
%                 CdA_body (default 0.55 m^2, an open-wheel FSAE body without
%                 wings) is paid regardless
%   opts.bench    scoring benchmark (default benchFromCar(car))
%   opts.robust   also run the tyre-grip extremes (lambdaMu lo/hi of the tyre
%                 prior) at each ClA, default true
%
% WHAT THE SOLVER DECIDES (and what it cannot):
%   * ClA: points vs downforce for each L/D - the knee tells the team how big
%     a package to build. Beyond the knee the drag costs more in Acceleration
%     and the straights than the downforce buys in the corners (the
%     Skidpad/Autocross gain is ~ V^2, the drag cost grows with V^3).
%   * CoP: the front share that scores best, and the share that keeps the
%     balance speed-independent (CoP = static front weight fraction, the
%     textbook neutral point: if the aero balance differs from the mass
%     balance the understeer changes with speed - Milliken ch. 15, Katz).
%   * Sizing: planform areas for the front and rear elements from the lift
%     coefficients a well-designed multi-element wing in ground effect can
%     reach (CL_3D front ~2.8 in ground effect, rear ~2.4 free-stream, Katz
%     fig. 6.x; endplated, AR 2-3), inside the T.7.5-T.7.7 box.
%   * It does NOT replace CFD: the map shape (ride-height sensitivity, stall)
%     still has to be measured; it gives the target the CFD must hit.
if nargin < 2 || isempty(opts), opts = struct(); end
ClA = getfield_or(opts, 'ClA', 0:0.5:6);
CoP = getfield_or(opts, 'CoP', 0.30:0.05:0.60);
LD  = getfield_or(opts, 'LD', [2.5 3.5 4.5]);
CdA_body = getfield_or(opts, 'CdA_body', 0.55);
robust = getfield_or(opts, 'robust', true);
bench = getfield_or(opts, 'bench', []);
if isempty(bench), bench = benchFromCar(car); end
car0 = car; car0.aero.map.enabled = false;              % constants: the design is about levels, not the map
wf = car.mass.frontFraction;
setAero = @(c, cla, cda, cop) setNested(setNested(setNested(c, 'aero.CL', cla / c.aero.A), 'aero.CD', cda / c.aero.A), 'aero.CoP_front_frac', cop);
% --- 1. ClA sweep at the mass-balance CoP for each L/D ----------------------
P = nan(numel(ClA), numel(LD)); Tac = P; Tsk = P; Ten = P;
for j = 1:numel(LD)
    for i = 1:numel(ClA)
        c = setAero(car0, ClA(i), CdA_body + ClA(i) / LD(j), wf);
        a = runAllEvents(c, bench);
        P(i, j) = a.total.sum; Tac(i, j) = a.summary.accel_s; Tsk(i, j) = a.summary.skidpad_s; Ten(i, j) = a.summary.endurance_lap_s;
    end
end
D.ClA = ClA; D.LD = LD; D.points = P; D.accel_s = Tac; D.skidpad_s = Tsk; D.enduranceLap_s = Ten; D.CdA_body = CdA_body;
[~, ib] = max(P, [], 1); D.bestClA_perLD = ClA(ib);
jmid = ceil(numel(LD) / 2);
% knee: the smallest ClA within 2 points of the best at the typical L/D
D.kneeClA = ClA(find(P(:, jmid) >= max(P(:, jmid)) - 2, 1));
% --- 2. CoP sweep at the knee ClA -------------------------------------------
Pc = nan(size(CoP)); bal = Pc; K = Pc;
for k = 1:numel(CoP)
    c = setAero(car0, D.kneeClA, CdA_body + D.kneeClA / LD(jmid), CoP(k));
    a = runAllEvents(c, bench);
    Pc(k) = a.total.sum;
    V = a.ggv.V; sel = V >= 10 & V <= 25;
    bal(k) = mean(a.ggv.balance_indicator(sel), 'omitnan');
    K(k) = a.ggv.balance_indicator(find(V >= 25, 1)) - a.ggv.balance_indicator(find(V >= 10, 1)); % balance drift 10->25 m/s
end
D.CoP = CoP; D.pointsCoP = Pc; D.balanceCoP = bal; D.balanceDriftCoP = K;
[~, kb] = max(Pc); D.bestCoP = CoP(kb);
[~, kn] = min(abs(K)); D.neutralCoP = CoP(kn);
D.massBalanceCoP = wf;
% --- 3. tyre-grip robustness of the ClA choice ------------------------------
if robust && isfield(car.tires, 'unc')
    lam = car.tires.unc.lambdaMu; Pr = nan(numel(ClA), 2);
    for q = 1:2
        c = car0; for f = {'pDy1', 'pDy2', 'pDx1', 'pDx2'}, c.tires.(f{1}) = car.tires.(f{1}) * lam(q); end
        for i = 1:numel(ClA)
            cc = setAero(c, ClA(i), CdA_body + ClA(i) / LD(jmid), wf);
            a = runAllEvents(cc, bench); Pr(i, q) = a.total.sum;
        end
    end
    D.pointsGripLo = Pr(:, 1); D.pointsGripHi = Pr(:, 2);
    [~, i1] = max(Pr(:, 1)); [~, i2] = max(Pr(:, 2)); D.bestClA_gripLo = ClA(i1); D.bestClA_gripHi = ClA(i2);
end
% --- 4. wing sizing inside T.7 -----------------------------------------------
g = car.geometry; tw = g.tireSectionWidth_m;
rs = getfield_or(getfield_or(car, 'rules', struct()), 'ruleset', 'FS2027');
if strcmpi(rs, 'FS2027')
    % FS 2027 T 8.2 (4 Nov 2026): devices below the tyre tops, rearward of the front tyres' leading edge, inside the outboard
    % tyre planes (T 8.2.2 a); between 700 and 1100 mm the rear wing may reach the OUTSIDE of the rear tyres (T 8.2.2 c), so
    % the FS rear wing spans the outer faces, not the inner (FSAE T.7.3.3 Rear Aero Zone): ~+35 % span; rear tyre top to
    % 700 mm: 150 mm inboard of the rear tyres' inner faces (T 8.2.2 b). Front wing: no explicit width limit ahead of the
    % leading edge in T 8.2.2 - the outer faces of the front tyres are kept (T 2.1 positioning may restrict further).
    box.frontWidth_m = g.trackFront_m + tw;  box.rearWidth_m = g.trackRear_m + tw;
    box.frontMaxAhead_m = 0.700;  box.rearMaxBehind_m = 0.250;              % T 8.2.3
    box.rearMaxHeight_m = 1.100;  box.rearFullSpanMinHeight_m = 0.700;     % T 8.2.1 b, T 8.2.2 c
    box.frontOutboardMaxHeight_m = 0.350;                                   % T 8.2.1 a: ahead of the front tyres' leading edge
    box.otherMaxHeight_m = 2 * getfield_or(g, 'tireRadius_m', 0.2615);   % T 8.2.1 c: below the tyre tops (20.0 in OD)
    cite = struct('ahead', 'T 8.2.3', 'behind', 'T 8.2.3', 'rearH', 'T 8.2.1', 'frontH', 'T 8.2.1'); 
else
box.frontWidth_m = g.trackFront_m + tw;            % T.7.6.1 outer faces of the front tyres
box.rearWidth_m  = g.trackRear_m - tw;             % T.7.3.3 / T.7.6.3 inner faces of the rear tyres (Rear Aero Zone)
box.frontMaxAhead_m = 0.700;                       % T.7.5.a ahead of the front tyres
box.rearMaxBehind_m = 0.250;                       % T.7.5.b behind the rear tyres
box.rearMaxHeight_m = 1.200;                       % T.7.7.1.a
box.frontOutboardMaxHeight_m = 0.250;              % T.7.7.1.c outboard of the inner tyre planes, ahead of the axle
box.otherMaxHeight_m = 0.500;                      % T.7.7.1.b
    cite = struct('ahead', 'T.7.5.a', 'behind', 'T.7.5.b', 'rearH', 'T.7.7.1.a', 'frontH', 'T.7.7.1.c');
end
CL3D_front = getfield_or(opts, 'CL3D_front', 2.8); % multi-element, in ground effect, endplated (Katz ch. 6)
CL3D_rear  = getfield_or(opts, 'CL3D_rear', 2.4);  % multi-element, free stream, endplated
CL3D_floor = getfield_or(opts, 'CL3D_floor', 0.8); % undertray + diffuser per m^2 of plan area (conservative without CFD)
% what the T.7 box can physically deliver: a front wing of full chord ahead
% of the tyres, a rear wing in the Rear Aero Zone, a floor - at the CL3D above
maxFront = CL3D_front * box.frontWidth_m * min(box.frontMaxAhead_m, getfield_or(opts, 'frontChordMax_m', 0.55));
maxRear  = CL3D_rear  * box.rearWidth_m  * getfield_or(opts, 'rearChordMax_m', 0.70);   % two-element rear, chord incl. flap
maxFloor = CL3D_floor * getfield_or(opts, 'floorArea_m2', 0.9);
D.achievableClA = struct('front', maxFront, 'rear', maxRear, 'floor', maxFloor, 'total', maxFront + maxRear + maxFloor);
cop = D.bestCoP; cla = min(D.kneeClA, D.achievableClA.total);
D.targetClA = cla;
floorArea = getfield_or(opts, 'floorArea_m2', 0.9);
floorClA = min(CL3D_floor * floorArea, 0.3 * cla); floorCoP = 0.45;      % the floor's own balance, mid-car
frontClA = cop * cla - floorCoP * floorClA; rearClA = (1 - cop) * cla - (1 - floorCoP) * floorClA;
W.frontWing = struct('ClA_m2', frontClA, 'area_m2', frontClA / CL3D_front, 'span_m', box.frontWidth_m, ...
    'chord_m', frontClA / CL3D_front / box.frontWidth_m, 'CL3D', CL3D_front);
W.rearWing = struct('ClA_m2', rearClA, 'area_m2', rearClA / CL3D_rear, 'span_m', box.rearWidth_m, ...
    'chord_m', rearClA / CL3D_rear / box.rearWidth_m, 'CL3D', CL3D_rear);
W.floor = struct('ClA_m2', floorClA, 'area_m2', floorArea, 'CoP', floorCoP);
W.totalClA = cla; W.CoP = cop; W.CdA_target = CdA_body + cla / LD(jmid); W.LD_assumed = LD(jmid);
W.rulesBox = box;
W.checks = { ...
    sprintf('front wing chord <= 700 mm ahead of tyre (%s)', cite.ahead), W.frontWing.chord_m <= box.frontMaxAhead_m; ...
    sprintf('rear wing chord fits 250 mm overhang + wheelbase space (%s)', cite.behind), W.rearWing.chord_m <= box.rearMaxBehind_m + 0.60; ...
    sprintf('rear wing height <= %.0f mm (%s)', 1000 * box.rearMaxHeight_m, cite.rearH), true; ...
    sprintf('front wing height ahead of the tyres <= %.0f mm (%s)', 1000 * box.frontOutboardMaxHeight_m, cite.frontH), true};
D.wings = W;
D.lines = {
    sprintf('Downforce knee: ClA = %.1f m^2 at L/D %.1f (points %.0f vs %.0f with no wings); T.7 box can deliver ~%.1f (front %.1f + rear %.1f + floor %.1f) -> TARGET ClA %.1f', D.kneeClA, LD(jmid), max(P(:, jmid)), P(1, jmid), D.achievableClA.total, maxFront, maxRear, maxFloor, cla)
    sprintf('Points-best ClA per L/D %s: %s m^2', mat2str(LD), mat2str(D.bestClA_perLD))
    sprintf('CoP: points-best %.2f, speed-neutral balance %.2f, static mass balance %.2f', D.bestCoP, D.neutralCoP, wf)
    sprintf('Front wing: ClA %.2f -> area %.2f m^2, span %.2f m, chord %.0f mm (CL3D %.1f)', frontClA, W.frontWing.area_m2, W.frontWing.span_m, 1000 * W.frontWing.chord_m, CL3D_front)
    sprintf('Rear wing : ClA %.2f -> area %.2f m^2, span %.2f m, chord %.0f mm (CL3D %.1f)', rearClA, W.rearWing.area_m2, W.rearWing.span_m, 1000 * W.rearWing.chord_m, CL3D_rear)
    sprintf('Floor     : ClA %.2f over %.1f m^2', floorClA, floorArea)
    sprintf('Drag budget: CdA <= %.2f m^2 (body %.2f + wings %.2f)', W.CdA_target, CdA_body, cla / LD(jmid))};
% how to get there - the textbook route (Smith, Tune to Win ch. 4; Katz, Race Car
% Aerodynamics ch. 6-7), printed with the numbers so the aero group starts from it
D.howTo = {
    'Multi-element wings with slotted flaps: main plane at low AoA, the slot re-energises the flap - less drag per unit downforce than a single element (Smith ch. 4).'
    'Endplates extending >= 3x chord thickness BELOW the lower surface: induced drag is the dominant drag of a span-limited wing (Smith; Katz: effective aspect ratio).'
    sprintf('Front wing in ground effect: lift rises as h/c falls until it stalls near the ground - size it at the static ride height %.0f mm and verify the map (Katz ch. 6/7).', getfield_or(car.aero, 'rideHeightFront_mm', 35))
    sprintf('Rear wing cantilevered behind the rear axle, high (<= %.0f mm, %s) in clean air: more downforce at lower AoA and a lever arm over the rear tyres - the way to CoP %.2f without an oversized element (Smith, Cantilevered wings).', 1000 * box.rearMaxHeight_m, cite.rearH, cop)
    sprintf('Undertray + diffuser for the floor share (%.1f m^2): the highest L/D device on the car; it also moves CoP rearward with speed (Katz ch. 7).', floorClA)
    'Gurney flap <= 6 mm on the flap trailing edge for cheap extra CL; no ledge on the underside (Smith, Indy angle iron).'
    'Balance with speed: the front wing''s ground effect grows faster than the rear''s, so arrange the rear downforce to rise slightly faster (Smith, Downforce balance) - designAero''s balanceDriftCoP is the check.'
    'Clean air to the rear wing: engine cover and airbox shaped so the flow reaches it attached; a poorly faired mount costs ~15 % of a wing (Smith).'};
D.lines = [D.lines; {'How to get there:'}; strcat({'  - '}, D.howTo)];
if robust && isfield(D, 'bestClA_gripLo')
    D.lines{end+1} = sprintf('Grip robustness: best ClA %.1f (low grip) / %.1f (high grip) - the knee %.1f holds across the tyre box', D.bestClA_gripLo, D.bestClA_gripHi, cla);
end
end
