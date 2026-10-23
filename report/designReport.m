function out = designReport(car, opts)
%DESIGNREPORT Automatic design-review report for a car: one Markdown file
% plus PNG figures in a folder, covering the parameters and their source
% tags, the derived kinematics against the target bands, the four events
% and their points, the rules check, the transient stability suite with
% its findings, an OFAT sensitivity tornado and (when given) optimizer
% results. Everything in it is computed by the suite's own functions, so
% the report is reproducible from the car struct alone. Since 14 Oct 2026
% it also carries the mass model, the steering system, the suspension
% structure (load cases, member forces, tube schedule), the aero map, the
% driveline spec, the dimensioned corner drawings and the setup sheet.
%
%   out = designReport(car)                 -> reports/<timestamp>/report.md
%   out = designReport(car, opts)
%     opts.folder     output folder (default reports/<yyyymmdd_HHMM>)
%     opts.title      report title
%     opts.bench      benchmark Tmin struct for real points
%     opts.stability  true (default) run stabilitySuite (quick)
%     opts.sweep      true (default) run the OFAT tornado on Autocross for the
%                     ten headline parameters
%     opts.optimizer  optimizeCar / optimizeSetup result struct to include
%     opts.results    runAllEvents output to reuse
%     opts.structure  true (default) run the suspension structure (loads,
%                     member forces, tube schedule; ~10 s)
%     opts.progress   @(frac, msg)
%   out.file (the .md), out.folder, out.figures (cellstr), out.results,
%   out.stability, out.rules
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
folder = getfield_or(opts, 'folder', fullfile(suiteRoot(), 'reports', char(datetime('now', 'Format', 'yyyyMMdd_HHmm'))));
if ~isfolder(folder), mkdir(folder); end
ttl = getfield_or(opts, 'title', sprintf('FSAE SimSuite design report - %s', getfield_or(car.meta, 'name', 'car')));
figs = {};
car = carRederiveTotals(car); car.model = 'qss';
prog(0.02, 'Kinematics');
car = carDerive(car, 'standard'); d = car.derived;
L = {};
L{end+1} = ['# ' ttl];
L{end+1} = sprintf('Generated %s by FSAE_SimSuite (Formula SAE Rules 2027 V1.0). Every number below is computed from `car/carDefault.m` + edits; source tags: REAL / DERIVED / TARGET / PLACEHOLDER / FIXED.', char(datetime('now')));
L{end+1} = '';
% ---- 1. parameters ----
L{end+1} = '## 1. Vehicle parameters';
L{end+1} = '';
L{end+1} = '| Parameter | Value | Units | Source |'; L{end+1} = '|---|---|---|---|';
R = carRegistry();
for k = 1:height(R)
    v = getNested(car, char(R.path(k)), []);
    L{end+1} = sprintf('| %s | %s | %s | %s |', R.label(k), fmt(v), R.units(k), R.tag(k)); %#ok<AGROW>
end
nPlace = nnz(R.tag == "PLACEHOLDER");
L{end+1} = '';
L{end+1} = sprintf('%d of %d parameters are still PLACEHOLDER values - the numbers that depend on them are only as good as those guesses.', nPlace, height(R));
L{end+1} = '';
% ---- 2. kinematics vs targets ----
L{end+1} = '## 2. Derived suspension kinematics vs target bands';
L{end+1} = '';
L{end+1} = '| Quantity | Front | Rear | Target (front / rear) |'; L{end+1} = '|---|---|---|---|';
TF = kinematicTargets('front', carToVp(car)); TR = kinematicTargets('rear');
cF = d.travelCurves.front; cR = d.travelCurves.rear;
bsF = worstSlope(cF.travel_mm, cF.toe_deg, 25); bsR = worstSlope(cR.travel_mm, cR.toe_deg, 25);
cgF = worstSlope(cF.travel_mm, cF.camber_deg, 10); cgR = worstSlope(cR.travel_mm, cR.camber_deg, 10);
rows = {
    'Roll-centre height at ride [mm]', d.rcHeightFront_m * 1000, d.rcHeightRear_m * 1000, sprintf('%g-%g / %g-%g', TF.rcHeight_mm, TR.rcHeight_mm)
    'Camber gain near ride [deg/mm]', cgF, cgR, sprintf('%g +- %g', TF.camberGain_degPerMm, TF.camberGainTol_degPerMm)
    'Bump steer, worst over +-25 mm [deg/mm]', bsF, bsR, sprintf('|x| < %g', TF.bumpSteerMax_degPerMm)
    'Motion ratio at ride', d.motionRatioFront, d.motionRatioRear, sprintf('%g-%g', TF.motionRatioAbs)
    'Wheel rate [N/mm]', d.wheelRateFront_Npmm, d.wheelRateRear_Npmm, '-'
    'Ride frequency [Hz]', d.rideFreqFront_Hz, d.rideFreqRear_Hz, '-'
    'Usable travel [mm]', d.usableTravelFront_mm, d.usableTravelRear_mm, sprintf('>= %g (V.3.1.1)', TF.usableTravelMin_mm)
    'Anti-dive / anti-squat [%]', d.antiDiveFront_pct, d.antiSquatRear_pct, sprintf('%g-%g / %g-%g', TF.anti_pct, TR.anti_pct)
    'Front roll-stiffness share [%]', 100 * d.LLTD_front, NaN, sprintf('%g-%g', TF.rollShareFront_pct)
    'Roll gradient [deg/g]', d.rollGradient_degPerG, NaN, '-'
    'Outer-wheel steer at full lock [deg]', d.maxSteerOuter_deg, NaN, sprintf('>= %.1f (D.11.1.1.d hairpin; inner wheel reaches %.1f)', TF.maxSteerOuterMin_deg, getfield_or(d, 'maxSteerInner_deg', NaN))
    'Link-to-tyre clearance [mm]', d.packagingFront.minClearanceMm, d.packagingRear.minClearanceMm, '> 0'
    'Mechanical trail at ride [mm]', getfield_or(d, 'trailFront_mm', NaN), getfield_or(d, 'trailRear_mm', NaN), sprintf('front %g-%g (self-centring)', TF.trail_mm(1), TF.trail_mm(2))
    'Kingpin length [mm]', lkf(d, 'Front', 'kingpinLengthMm'), lkf(d, 'Rear', 'kingpinLengthMm'), '>= 150'
    'Wishbone apex angle upper / lower [deg]', lkf2(d, 'Front', 'apexDeg'), lkf2(d, 'Rear', 'apexDeg'), '50-65'
    'Pivot inclination upper / lower [deg]', lkf2(d, 'Front', 'pivotInclinationDeg'), lkf2(d, 'Rear', 'pivotInclinationDeg'), '|x| <= 15'
    'Camber change over 25 mm heave [deg]', lkf(d, 'Front', 'heaveCamberDeg'), lkf(d, 'Rear', 'heaveCamberDeg'), '<= 1.0'
    'Suspension ground clearance over travel [mm]', lkf(d, 'Front', 'groundClearanceMm'), lkf(d, 'Rear', 'groundClearanceMm'), '>= 25 (V.1.4.1)'
    };
for k = 1:size(rows, 1)
    L{end+1} = sprintf('| %s | %s | %s | %s |', rows{k, 1}, fmt(rows{k, 2}), fmt(rows{k, 3}), rows{k, 4}); %#ok<AGROW>
end
L{end+1} = '';
figs{end+1} = savePanel(folder, 'kinematics.png', @(p) vizKinematicsDashboard(p, d, struct()), [1400 800]);
L{end+1} = '![Kinematics dashboard](kinematics.png)'; L{end+1} = '';
figs{end+1} = savePanel(folder, 'kinematics_steering.png', @(p) vizKinematicsDashboard(p, d, struct('tiles', {{'trail', 'toe', 'caster', 'kpi'}})), [1400 420]);
L{end+1} = '![Trail, toe, caster, KPI vs travel](kinematics_steering.png)'; L{end+1} = '';
figs{end+1} = saveAxes(folder, 'steering.png', @(ax) vizSteerSweep(ax, car), [1000 600]);
L{end+1} = '![Steering: inner / outer steer vs rack, ideal Ackermann, hairpin need](steering.png)'; L{end+1} = '';
% the shaded design-review render (8 Oct 2026): all four corners at ride with the chassis envelope
prog(0.12, 'Render');
try
    rf = vizRenderViews(car, folder, struct('theme', 'light', 'resolution', 140));
    figs = [figs, rf];
    L{end+1} = '### Design render'; L{end+1} = '';
    L{end+1} = '![Isometric](design_iso.png)'; L{end+1} = '';
    L{end+1} = '| Front | Side | Top |'; L{end+1} = '|---|---|---|';
    L{end+1} = '| ![Front](design_front.png) | ![Side](design_side.png) | ![Top](design_top.png) |'; L{end+1} = '';
catch ME
    L{end+1} = sprintf('_Render skipped: %s_', ME.message); L{end+1} = '';
end
% ---- 3. events ----
prog(0.2, 'Events');
res = getfield_or(opts, 'results', []);
if isempty(res), res = runAllEvents(car, getfield_or(opts, 'bench', struct()), struct('progress', @(f, m) [])); end
L{end+1} = '## 3. Dynamic events (quasi-steady-state solver)';
L{end+1} = '';
L{end+1} = '| Event | Time [s] | Top speed [km/h] | Score |'; L{end+1} = '|---|---|---|---|';
evs = {'accel', 'Acceleration (D.9)'; 'skidpad', 'Skidpad (D.10)'; 'autocross', 'Autocross (D.11)'; 'endurance', 'Endurance lap (D.12)'};
for k = 1:4
    o = res.(evs{k, 1}); sc = o.pts.Score; if isempty(sc), scs = 'n/a (no benchmark Tmin)'; else, scs = sprintf('%.1f', sc); end
    L{end+1} = sprintf('| %s | %.3f | %.1f | %s |', evs{k, 2}, o.res.lap_time, o.res.top_speed * 3.6, scs); %#ok<AGROW>
end
L{end+1} = sprintf('| Endurance total | %.1f (%d laps) | | |', res.endurance.total_time_s, res.endurance.n_laps);
L{end+1} = sprintf('| Efficiency | %.3f L/lap | %.3f kg CO2/lap | %s |', res.endurance.eff.fuel_L_per_lap, res.endurance.eff.CO2_kg_per_lap, fmt(res.endurance.eff.Score));
L{end+1} = '';
figs{end+1} = saveAxes(folder, 'track_map.png', @(ax) vizTrackMap(ax, res.autocross.track, res.autocross.res, 'speed'), [1200 700]);
figs{end+1} = saveAxes(folder, 'gg.png', @(ax) vizGGOnEnvelope(ax, res.autocross.res, res.ggv), [800 700]);
L{end+1} = '![Autocross speed map](track_map.png)'; L{end+1} = ''; L{end+1} = '![G-G on the envelope](gg.png)'; L{end+1} = '';
% ---- 4. rules ----
prog(0.4, 'Rules');
rules = checkRules(car, struct('results', res));
L{end+1} = '## 4. Rules check (Formula SAE Rules 2027 V1.0)';
L{end+1} = '';
if rules.allPass, L{end+1} = sprintf('**All %d gated rules PASS.** %d design screens (CHECK rows) below are advisory.', nnz(rules.table.kind == "gate"), rules.nChecked);
else, L{end+1} = sprintf('**%d gated rule(s) FAIL.**', rules.nFailed); end
L{end+1} = '';
L{end+1} = '| Status | Rule | Check | Value | Limit | Note |'; L{end+1} = '|---|---|---|---|---|---|';
T = rules.table;
for k = 1:height(T)
    L{end+1} = sprintf('| %s | %s | %s | %s | %s | %s |', T.status(k), T.rule(k), T.check(k), fmt(T.value(k)), fmt(T.limit(k)), T.note(k)); %#ok<AGROW>
end
L{end+1} = '';
% ---- 5. stability ----
S = [];
if getfield_or(opts, 'stability', true)
    prog(0.5, 'Stability suite (transient model)');
    S = stabilitySuite(car, struct('veh', res.veh, 'ggv', res.ggv, 'quick', true, 'progress', @(f, m) prog(0.5 + 0.3 * f, m)));
    L{end+1} = '## 5. Transient stability (7-DOF two-track model)';
    L{end+1} = '';
    L{end+1} = '| Metric | Value | Unit | Verdict |'; L{end+1} = '|---|---|---|---|';
    TS = S.summary;
    for k = 1:height(TS), L{end+1} = sprintf('| %s | %s | %s | %s |', strtrim(TS.Metric{k}), fmt(TS.Value(k)), TS.Unit{k}, TS.Verdict{k}); end %#ok<AGROW>
    L{end+1} = '';
    L{end+1} = '**Findings**'; L{end+1} = '';
    for k = 1:numel(S.findings), L{end+1} = ['- ' S.findings{k}]; end %#ok<AGROW>
    L{end+1} = '';
    figs{end+1} = saveAxes(folder, 'yaw_moment_diagram.png', @(ax) vizYawMomentDiagram(ax, S.mmm(min(2, numel(S.mmm)))), [1000 700]);
    figs{end+1} = savePanel(folder, 'slalom.png', @(p) vizManeuver(p, S.slalom, 'slalom'), [1400 800]);
    figs{end+1} = savePanel(folder, 'trail_brake.png', @(p) vizManeuver(p, S.trailBrake, 'trail'), [1200 900]);
    L{end+1} = '![Yaw-moment diagram](yaw_moment_diagram.png)'; L{end+1} = '';
    L{end+1} = '![Slalom](slalom.png)'; L{end+1} = ''; L{end+1} = '![Trail-braking entry](trail_brake.png)'; L{end+1} = '';
end
% ---- 6. sensitivity ----
if getfield_or(opts, 'sweep', true)
    prog(0.82, 'Sensitivity tornado');
    vars = {'mass.car_kg', 'mass.cgHeight_m', 'mass.frontFraction', 'setup.springRateFront_Npmm', 'setup.arbFront_NmPerDeg', 'setup.brakeBiasFront', 'setup.staticCamberFront_deg', 'tires.pDy1', 'aero.CL', 'powertrain.driveline.final_drive'};
    [r, tb] = carSensitivity(car, vars, 'Autocross', struct('progress', @(f, m) []));
    L{end+1} = '## 6. Sensitivity (one factor at a time, +-10 %, Autocross)';
    L{end+1} = '';
    L{end+1} = '| Parameter | -10 % [s] | +10 % [s] | Impact [s] |'; L{end+1} = '|---|---|---|---|';
    for k = 1:numel(r), L{end+1} = sprintf('| %s | %+.3f | %+.3f | %.3f |', r(k).name, r(k).dt_low, r(k).dt_high, r(k).impact); end %#ok<AGROW>
    L{end+1} = '';
    figs{end+1} = saveAxes(folder, 'tornado.png', @(ax) vizTornado(ax, r, tb, 'Autocross sensitivity, +-10 %'), [1000 600]);
    L{end+1} = '![Tornado](tornado.png)'; L{end+1} = '';
end
% ---- 7. optimizer ----
O = getfield_or(opts, 'optimizer', []);
if ~isempty(O) && (isfield(O, 'report') || isfield(O, 'ranked'))
    L{end+1} = '## 7. Optimizer';
    L{end+1} = '';
    if isfield(O, 'report'), for k = 1:numel(O.report), L{end+1} = ['- ' O.report{k}]; end, end %#ok<AGROW>
    L{end+1} = '';
    % the ranked (lexicographic) corner optimizer: its stage report and convergence chart
    rk = {};
    if isfield(O, 'ranked'), rk = {{getfield_or(O, 'corner', 'corner'), O.ranked}}; end
    if isfield(O, 'stages')
        for f = {'geometry_front', 'geometry_rear'}
            if isfield(O.stages, f{1}) && isfield(O.stages.(f{1}), 'ranked'), rk{end+1} = {strrep(f{1}, 'geometry_', ''), O.stages.(f{1}).ranked}; end %#ok<AGROW>
        end
    end
    for q = 1:numel(rk)
        nm = rk{q}{1}; R = rk{q}{2};
        st = [reshape(R.cornerStages, 1, []), reshape(R.actuationStages, 1, [])];
        L{end+1} = sprintf('### Ranked optimizer, %s corner (%s, max constraint margin %.3g)', nm, ternary(R.feasible, 'all hard constraints met', 'INFEASIBLE'), R.gMax); %#ok<AGROW>
        L{end+1} = ''; L{end+1} = '| # | Target | Type | Target value | Result | Error | Tolerance |'; L{end+1} = '|---|---|---|---|---|---|---|';
        for k = 1:numel(st), L{end+1} = sprintf('| %d | %s | %s | %s | %s | %s | %g |', k, st(k).metric, st(k).type, fmt(st(k).target), fmt(st(k).value), fmt(st(k).error), st(k).tol); end %#ok<AGROW>
        L{end+1} = '';
        figs{end+1} = savePanel(folder, ['ranked_stages_' nm '.png'], @(p) vizStages(p, R), [1400 800]); %#ok<AGROW>
        L{end+1} = sprintf('![Ranked optimizer stages, %s](ranked_stages_%s.png)', nm, nm); L{end+1} = ''; %#ok<AGROW>
    end
end
% ---- 8. ranking study (what the geometry is worth), when one has been run ----
rkFile = getfield_or(opts, 'rankingFile', fullfile(suiteRoot(), 'reports', 'ranking', 'ranking.mat'));
if isfile(rkFile)
    S = load(rkFile);
    if isfield(S, 'ranking')
        L{end+1} = '## 8. Ranking study: event points at stake per geometry quantity';
        L{end+1} = '';
        ud = S.ranking.Properties.UserData;
        if isstruct(ud) && isfield(ud, 'date'), L{end+1} = sprintf('opt/rankingStudy.m run %s on car `%s`%s; the ranked optimizer orders its first stages by this table.', ud.date, getfield_or(getfield_or(ud, 'car', struct()), 'name', '?'), ternary(getfield_or(ud, 'quick', false), ' (quick settings)', '')); L{end+1} = ''; end
        L{end+1} = '| Quantity | Optimum | Points at stake | Skidpad | Autocross | Endurance | With LLTD fixed |'; L{end+1} = '|---|---|---|---|---|---|---|';
        for k = 1:height(S.ranking)
            L{end+1} = sprintf('| %s | %.4g | %.2f | %.2f | %.2f | %.2f | %.2f |', S.ranking.Quantity{k}, S.ranking.Optimum(k), S.ranking.PointsAtStake(k), S.ranking.Skidpad(k), S.ranking.Autocross(k), S.ranking.Endurance(k), S.ranking.PointsAtStakeFixedLLTD(k)); %#ok<AGROW>
        end
        L{end+1} = '';
        figs{end+1} = saveAxes(folder, 'ranking.png', @(ax) vizRanking(ax, S.ranking), [1200 600]);
        L{end+1} = '![Ranking](ranking.png)'; L{end+1} = '';
    end
end
% ---- 9. mass and inertia (14 Oct 2026) ----
prog(0.86, 'Mass model');
try
    P = massProperties(car);
    L{end+1} = '## 9. Mass and inertia (component model)'; L{end+1} = '';
    L{end+1} = sprintf('%.1f kg with driver (%.1f kg car + %.1f kg driver), %.1f %% front, CG at X %.0f / Y %.0f / Z %.0f mm; sprung %.1f kg at Z %.0f mm; unsprung %.1f kg per corner (front) / %.1f (rear). Yaw inertia %.1f kg m^2 about the CG; sprung roll / pitch inertia %.1f / %.1f kg m^2 about the sprung CG. %d of %d rows are still PLACEHOLDER. %s', ...
        P.total_kg, P.car_kg, P.driver_kg, 100 * P.frontFraction, P.cg_mm, P.sprung_kg, P.sprungCg_mm(3), P.unsprung_kg(1), P.unsprung_kg(3), P.Izz_kgm2, P.Ixx_kgm2, P.Iyy_kgm2, P.placeholderRows, height(P.table), ...
        ternary(getfield_or(car.mass, 'useComponents', false), 'The lap sim uses these totals (car.mass.useComponents = true).', 'The lap sim uses the scalar totals in car.mass (car.mass.useComponents = false).'));
    L{end+1} = '';
    L{end+1} = '| Component | kg | X | Y | Z | Sprung | Source |'; L{end+1} = '|---|---|---|---|---|---|---|';
    T = P.table;
    for k = 1:height(T)
        L{end+1} = sprintf('| %s | %.1f | %.0f | %.0f | %.0f | %s | %s |', char(T.name(k)), T.mass_kg(k), T.x_mm(k), T.y_mm(k), T.z_mm(k), ternary(T.sprung(k), 'yes', 'no'), char(T.tag(k))); %#ok<AGROW>
    end
    L{end+1} = '';
    figs{end+1} = saveAxes(folder, 'mass_layout.png', @(ax) vizMassLayout(ax, car), [1100 800]);
    L{end+1} = '![Mass layout](mass_layout.png)'; L{end+1} = '';
catch ME
    L{end+1} = sprintf('_Mass section skipped: %s_', ME.message); L{end+1} = '';
end
% ---- 10. steering system ----
prog(0.88, 'Steering');
try
    St = steeringSystem(car);
    L{end+1} = '## 10. Steering system'; L{end+1} = '';
    for k = 1:numel(St.lines), L{end+1} = St.lines{k}; L{end+1} = ''; end %#ok<AGROW>
    L{end+1} = '| Rule | Requirement | Value | Pass |'; L{end+1} = '|---|---|---|---|';
    for k = 1:height(St.rules)
        L{end+1} = sprintf('| %s | %s | %s | %s |', char(St.rules.Rule(k)), char(St.rules.Requirement(k)), char(St.rules.Value(k)), ternary(St.rules.Pass(k), 'PASS', 'FAIL')); %#ok<AGROW>
    end
    L{end+1} = '';
catch ME
    L{end+1} = sprintf('_Steering section skipped: %s_', ME.message); L{end+1} = '';
end
% ---- 11. suspension structure: load cases, member forces, tube schedule ----
SS = [];
if getfield_or(opts, 'structure', true)
    prog(0.9, 'Suspension loads and tubes');
    try
        so = struct();
        if isstruct(res) && isfield(res, 'veh') && isfield(res, 'ggv'), so.veh = res.veh; so.ggv = res.ggv; end
        SS = suspensionStructure(car, so);
        L{end+1} = '## 11. Suspension structure: load cases, member forces, tube schedule'; L{end+1} = '';
        L{end+1} = 'Load cases from the car''s own GGV (peak lateral, braking, traction, combined) and the design cases (bump, curb); every corner solved at the loaded pose as the inner and the outer wheel; 4130 tubes from the catalogue at the structure factors (structure/).'; L{end+1} = '';
        for k = 1:numel(SS.summary), L{end+1} = ['- ' SS.summary{k}]; end %#ok<AGROW>
        L{end+1} = '';
        L{end+1} = '| Case | Kind | V [km/h] | ax [g] | ay [g] | Fz FL | Fz FR | Fz RL | Fz RR [N] |'; L{end+1} = '|---|---|---|---|---|---|---|---|---|';
        for k = 1:numel(SS.cases)
            c = SS.cases(k);
            L{end+1} = sprintf('| %s | %s | %.0f | %.2f | %.2f | %.0f | %.0f | %.0f | %.0f |', c.name, c.kind, c.V_mps * 3.6, c.ax / 9.81, c.ay / 9.81, c.corners.FL(3), c.corners.FR(3), c.corners.RL(3), c.corners.RR(3)); %#ok<AGROW>
        end
        L{end+1} = '';
        for cn = {'front', 'rear'}
            T = SS.(cn{1}).tubes;
            L{end+1} = sprintf('### %s tube schedule', cn{1}); L{end+1} = ''; %#ok<AGROW>
            L{end+1} = '| Member | Length [mm] | Tension [N] | Compression [N] | Governing | OD x wall [mm] | kg/m | FoS yield | FoS buckling | OK |'; L{end+1} = '|---|---|---|---|---|---|---|---|---|---|'; %#ok<AGROW>
            for k = 1:height(T)
                L{end+1} = sprintf('| %s | %.0f | %.0f | %.0f | %s | %.1f x %.2f | %.3f | %.2f | %.2f | %s |', char(T.Member(k)), T.Length_mm(k), T.Tension_N(k), T.Compression_N(k), char(T.Governing(k)), T.OD_mm(k), T.Wall_mm(k), T.kg_per_m(k), T.FoS_yield(k), T.FoS_buckling(k), ternary(T.ok(k), 'yes', 'NO')); %#ok<AGROW>
            end
            L{end+1} = ''; %#ok<AGROW>
            Pk = SS.(cn{1}).pickups;
            L{end+1} = sprintf('%s chassis pickups, worst |force|: %s', cn{1}, strjoin(arrayfun(@(k) sprintf('%s %.0f N', char(Pk.Pickup(k)), Pk.Max_N(k)), 1:height(Pk), 'UniformOutput', false), ', ')); L{end+1} = ''; %#ok<AGROW>
            if ~isempty(SS.(cn{1}).note), L{end+1} = ['_' strjoin(SS.(cn{1}).note, '; ') '_']; L{end+1} = ''; end %#ok<AGROW>
        end
    catch ME
        L{end+1} = sprintf('_Structure section skipped: %s_', ME.message); L{end+1} = '';
    end
end
% ---- 12. aero ----
prog(0.93, 'Aero');
try
    ap = car.aero;
    [ClA, CdA, cop] = aeroMap(ap, getfield_or(ap, 'rideHeightFront_mm', 35), getfield_or(ap, 'rideHeightRear_mm', 45));
    L{end+1} = '## 12. Aero: ride-height map and balance'; L{end+1} = '';
    L{end+1} = sprintf('At the static ride heights (%.0f / %.0f mm) ClA %.3f m^2, CdA %.3f m^2, centre of pressure %.1f %% front; rear wing at %.1f deg. %s The lap sim converges the ride heights with the downforce at every speed (aero/aero_converged.m).', ...
        getfield_or(ap, 'rideHeightFront_mm', NaN), getfield_or(ap, 'rideHeightRear_mm', NaN), ClA, CdA, 100 * cop, getfield_or(getfield_or(ap, 'rearWing', struct()), 'angle_deg', NaN), ...
        ternary(isfield(ap, 'map') && isstruct(ap.map) && isfield(ap.map, 'ClA') && (max(ap.map.ClA(:)) - min(ap.map.ClA(:)) > 1e-9 || max(ap.map.CoP(:)) - min(ap.map.CoP(:)) > 1e-9), 'A ride-height map is loaded.', 'The map is flat (constant coefficients, PLACEHOLDER until wind-tunnel / CFD data).'));
    L{end+1} = '';
    figs{end+1} = savePanel(folder, 'aero_balance.png', @(p) vizAeroBalance(p, car), [1400 500]);
    L{end+1} = '![Aero balance](aero_balance.png)'; L{end+1} = '';
catch ME
    L{end+1} = sprintf('_Aero section skipped: %s_', ME.message); L{end+1} = '';
end
% ---- 13. driveline ----
prog(0.95, 'Driveline');
try
    Dv = drivelineSpec(car, struct('results', res));
    L{end+1} = '## 13. Driveline'; L{end+1} = '';
    for k = 1:numel(Dv.lines), L{end+1} = Dv.lines{k}; L{end+1} = ''; end %#ok<AGROW>
    L{end+1} = '| Gear | Ratio | Overall | V at redline [km/h] | V at min rpm [km/h] |'; L{end+1} = '|---|---|---|---|---|';
    for k = 1:height(Dv.gears), L{end+1} = sprintf('| %d | %.3f | %.2f | %.0f | %.0f |', Dv.gears.Gear(k), Dv.gears.Ratio(k), Dv.gears.Overall(k), Dv.gears.V_redline_kmh(k), Dv.gears.V_minRpm_kmh(k)); end %#ok<AGROW>
    L{end+1} = '';
    if ~isempty(Dv.events)
        L{end+1} = '| Event | Average speed [km/h] | Gear at that speed | rpm |'; L{end+1} = '|---|---|---|---|';
        for k = 1:height(Dv.events), L{end+1} = sprintf('| %s | %.0f | %d | %.0f |', char(Dv.events.Event(k)), Dv.events.Vavg_kmh(k), Dv.events.Gear(k), Dv.events.rpm(k)); end %#ok<AGROW>
        L{end+1} = '';
    end
catch ME
    L{end+1} = sprintf('_Driveline section skipped: %s_', ME.message); L{end+1} = '';
end
% ---- 14. manufacturing outputs: drawings + setup sheet ----
prog(0.97, 'Drawings and setup sheet');
try
    L{end+1} = '## 14. Manufacturing outputs'; L{end+1} = '';
    so = struct(); if ~isempty(SS), so.structure = SS; end
    df = exportDrawings(car, folder, so); figs = [figs, df];
    L{end+1} = 'Dimensioned corner drawings (three views, member lengths, tube sizes, hardpoint table; PDF copies beside the PNGs):'; L{end+1} = '';
    L{end+1} = '![Front corner drawing](drawing_front.png)'; L{end+1} = '';
    L{end+1} = '![Rear corner drawing](drawing_rear.png)'; L{end+1} = '';
    sh = setupSheet(car, fullfile(folder, 'setup_sheet.xlsx'));
    L{end+1} = sprintf('Setup sheet: [setup_sheet.xlsx](setup_sheet.xlsx) / [setup_sheet.md](setup_sheet.md) - springs (catalogue step, preload at ride), anti-roll bars (wheel stiffness and the solid bar that gives it), dampers, alignment and ride heights, brakes, driveline, aero, tyres.'); L{end+1} = '';
    Sp = sh.sheets.Springs; Ab = sh.sheets.AntiRollBars;
    L{end+1} = sprintf('Springs: front %.1f N/mm (%d lb/in), rear %.1f N/mm (%d lb/in), compressed %.1f / %.1f mm at ride. Anti-roll bars at the wheels: front %.0f N m/deg (solid bar %.1f mm), rear %.0f N m/deg%s.', ...
        Sp.Rate_Npmm(1), Sp.Catalogue_lbin(1), Sp.Rate_Npmm(2), Sp.Catalogue_lbin(2), Sp.CompressionAtRide_mm(1), Sp.CompressionAtRide_mm(2), Ab.K_at_wheels_NmPerDeg(1), Ab.SolidBarDiameter_mm(1), Ab.K_at_wheels_NmPerDeg(2), ternary(Ab.K_at_wheels_NmPerDeg(2) > 0, sprintf(' (solid bar %.1f mm)', Ab.SolidBarDiameter_mm(2)), ' (none)'));
    L{end+1} = '';
catch ME
    L{end+1} = sprintf('_Manufacturing outputs skipped: %s_', ME.message); L{end+1} = '';
end
% ---- write ----
file = fullfile(folder, 'report.md');
fid = fopen(file, 'w'); fprintf(fid, '%s\n', L{:}); fclose(fid);
out = struct('file', file, 'folder', folder, 'figures', {figs}, 'results', res, 'stability', S, 'rules', rules);
prog(1, ['Report written: ' file]);
end

function s = fmt(v)
if isempty(v), s = '-';
elseif ischar(v) || isstring(v), s = char(v);
elseif islogical(v), s = char(string(v));
elseif isnumeric(v) && numel(v) > 1, s = mat2str(v, 4);
elseif isnumeric(v) && isnan(v), s = '-';
elseif isnumeric(v) && abs(v) >= 1000, s = sprintf('%.0f', v);
elseif isnumeric(v) && abs(v) >= 10, s = sprintf('%.2f', v);
elseif isnumeric(v), s = sprintf('%.4g', v);
else, s = '?';
end
end

function bs = worstSlope(x, y, rangeMm)
ok = isfinite(x) & isfinite(y) & abs(x) <= rangeMm;
x = x(ok); y = y(ok);
if numel(x) < 3, bs = NaN; return, end
[x, o] = sort(x); y = y(o);
sl = (y(3:end) - y(1:end-2)) ./ (x(3:end) - x(1:end-2));
[~, i] = max(abs(sl)); bs = sl(i);
end

function f = saveAxes(folder, name, drawFcn, sz)
fig = figure('Visible', 'off', 'Position', [100 100 sz], 'Color', [0.1 0.1 0.12]);
c = onCleanup(@() close(fig));
ax = axes(fig); ax.Color = [0.12 0.12 0.14]; ax.XColor = 'w'; ax.YColor = 'w';
drawFcn(ax);
lightenText(fig);
f = fullfile(folder, name); exportgraphics(fig, f, 'Resolution', 110, 'BackgroundColor', [0.1 0.1 0.12]);
end

function lightenText(fig)
% the dashboards are drawn for the app's dark theme, where the uifigure sets
% the text colour; a plain figure leaves titles / labels / legends black on
% the dark export (2026-10-06)
set(findall(fig, 'Type', 'text'), 'Color', [0.92 0.92 0.92]);
for ax = findall(fig, 'Type', 'axes')'
    ax.XColor = [0.92 0.92 0.92]; ax.YColor = [0.92 0.92 0.92]; ax.GridColor = [0.5 0.5 0.5];
    if ~isempty(ax.Title), ax.Title.Color = [0.92 0.92 0.92]; end
end
for lg = findall(fig, 'Type', 'legend')', lg.TextColor = [0.92 0.92 0.92]; lg.Color = [0.15 0.15 0.17]; lg.EdgeColor = [0.4 0.4 0.4]; end
for cb = findall(fig, 'Type', 'colorbar')', cb.Color = [0.92 0.92 0.92]; end
end

function f = savePanel(folder, name, drawFcn, sz)
fig = figure('Visible', 'off', 'Position', [100 100 sz], 'Color', [0.1 0.1 0.12]);
c = onCleanup(@() close(fig));
drawFcn(fig);
lightenText(fig);
f = fullfile(folder, name); exportgraphics(fig, f, 'Resolution', 110, 'BackgroundColor', [0.1 0.1 0.12]);
end

function r = suiteRoot()
r = fileparts(fileparts(mfilename('fullpath')));
end

function v = lkf(d, axle, field)
L = getfield_or(d, ['linkage' axle], struct());
v = getfield_or(L, field, NaN);
end

function v = lkf2(d, axle, field)
L = getfield_or(d, ['linkage' axle], struct());
x = getfield_or(L, field, [NaN NaN]);
v = sprintf('%.1f / %.1f', x(1), x(2));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
