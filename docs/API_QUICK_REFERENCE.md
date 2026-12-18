# MRSolve API quick reference (the function-level README, kept from Nov 2026)

MRSolve is Midnight Racing's (RIT Dubai) Formula Student vehicle-simulation suite, refactored from FSAE_SimSuite in
Nov 2026 (branch refactor/mrsolve; status: docs/refactor/STATUS.md). The legacy app below keeps its name until the
dashboard migration (docs/refactor/dashboard_DESIGN.md, milestone M7).


One MATLAB suite for the whole car: suspension kinematics → vehicle dynamics → lap simulation → FSAE points → sensitivity sweeps → optimizer, all driven by **one car definition** (`car/carDefault.m`).

It merges the former `FSAE_Suspension_Sim` (double-wishbone kinematics, whole-car cornering, hardpoint optimizer) and `FSAE_LTS` (quasi-steady-state lap-time simulator with real CBR600RR dyno/restrictor physics, differential, brakes, scoring). Both old folders are untouched archives; nothing here writes to them.

## Quick start

```matlab
cd C:\Users\yoges\Documents\FSAE_SimSuite
setup                    % adds the suite to the path (everything except archive/)
MRSolve                  % the dashboard (reads run records); MRSolveLegacyApp = the old app until M7
```

Everything the app does is also a plain function:

```matlab
car = carDefault();                    % the single source of truth (v6 hardpoints, reconciled numbers)
car = carDerive(car);                  % solve the suspension kinematics -> car.derived (cached by content hash)
all = runAllEvents(car);               % vehicle -> GGV -> Acceleration / Skidpad / Autocross / Endurance -> points
one = runEvent(car, 'Skidpad');        % one event; opts.track for a procedural / GPS track
rep = checkRules(car); printRules(rep) % FSAE Rules 2027 V1.0 check, every row cites its rule
car.model = 'transient'; t = runEvent(car, 'Skidpad');   % 7-DOF two-track time-domain model (run transientCompile once for the MEX build)
S = stabilitySuite(car);               % yaw-moment diagrams, step steer, slalom, trail-braking entry -> S.summary, S.findings
mmd = yawMomentDiagram(car, 15);       % Milliken Moment Method diagram at 15 m/s
[r, t0] = carSensitivity(car, {'mass.cgHeight_m', 'setup.arbFront_NmPerDeg'}, 'Autocross');   % OFAT tornado data
[car2, res] = optimizeCorner(car, 'front', struct('swarmSize', 20, 'swarmIters', 15));         % hardpoint optimizer (bump steer + steer authority scored)
[car3, r3] = optimizeSetup(car);       % springs / bars / brake bias / camber on the event points, rules as constraint, stability re-check
[car4, r4] = tuneDampers(car);         % Ohlins LS / HS adjusters on the transient manoeuvres
[car5, r5] = optimizeCar(car, struct('quick', true));   % geometry -> setup -> dampers with the robustness gate
rep = designReport(car);               % Markdown + PNG design-review report in reports/<timestamp>/
out = carSweep2D(car, 'setup.arbFront_NmPerDeg', 0:100:400, 'setup.springRateRear_Npmm', [35 52.5 70], 'Autocross');
gs  = carGlobalSensitivity(car, {'mass.car_kg', 'tires.pDy1', 'geometry.hpFront.tie.inner0(3)'}, 'Skidpad');   % LHS / Sobol
car.tires.thermal.enabled = true; car.model = 'transient'; t = runEvent(car, 'Autocross');   % cold-start lap with the tyre thermal model (PLACEHOLDER numbers)
car.geometry.hpRear.compliance.toePerFy = 5e-4;        % elastokinematic toe per N of outboard force (transient solver; rig data needed)
hardpointsToXlsx(car, 'hardpoints.xlsx');              % CAD round trip: the team's Suspension Hardpoints.xlsx layout + SolidWorks global variables
car = hardpointsFromXlsx('hardpoints.xlsx', car);      % ...and back (also reads the team's hand-made sheet)
out = runEvent(car, 'Autocross', struct('racingLine', true));   % optimal driving (24 Oct 2026): the line inside the lane, not the centreline -> out.res.racingLine.gain_s
R = optimalDrivingReport(car, generateRuleTrack('endurance', struct('seed', 12)));   % centreline vs racing line, gain per feature, map + speed figure (R.fig, R.lines)
car.driver.skill = 0.95; t = runEvent(car, 'Endurance');        % a 95 % driver: uses 95 % of the lateral / braking envelope (car.driver also sets the transient preview driver)
```

Every parameter is listed in `car/carRegistry.m` with its units, bounds, source tag (REAL / DERIVED / TARGET / PLACEHOLDER / FIXED) and a one-line explanation; the app's tables, the sweeps and (Phase 3) the optimizer all read that registry.

## MR001 — the current iteration (25 Oct 2026)

`carMR001()` is the car being designed. It starts from scratch: no earlier hardpoint set survives, the geometry inputs
(wheelbase, tracks, wheel radius…) are inputs, the hardpoints are a generic seed built from them so that every solver runs,
and **every input parameter is confirmed with the team one by one** through the ledger `reports/MR001/ledger.json`:

```matlab
mr001Status                                                  % what is open, in walk order; progress per group
mr001Confirm('geometry.wheelbase_m', 1.535, 'team decision')  % record a value (source + date), rebuild the car
car = carMR001();  a = runAllEvents(car);                     % the current state of MR001, in any solver
```

`carDefault()` (the v6 car) stays as the regression fixture; `reports/MR001/README.md` has the workflow.

## Designing without the data (24 Oct 2026)

No TTC, no CFD, no chassis CAD yet - so the suite designs *around* the gaps instead of waiting for them:

```matlab
car = carDefault();                                   % tyres = tire_params_prior(): asphalt-anchored prior + uncertainty box car.tires.unc
R = tyreRobustness({'A', carA; 'B', carB});           % both designs through 23 tyre scenarios: R.summary, R.tornado, R.winRate
D = designAero(car); fprintf('%s\n', D.lines{:});    % ClA / CoP / drag targets and T.7 wing sizes the CFD must hit
[car2, R2] = optimizeMassLayout(car);                 % component masses in, positions out (boxes: mass/layoutEnvelope.m)
runInBackground('tests/dev/dev_ranked_fresh.m');     % both corners from the generic seed with the 1.2-turn rack
```

Everything at once, on the deforming car, with the diminishing-returns and the racing line inside:

```matlab
[car2, R] = optimizeEverything(car, struct('robust', struct('n', 6), 'compliance', 'derived'));   % mass -> geometry -> aero -> setup -> chassis -> steering -> brakes -> driveline -> dampers
R = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', [], struct('costPerUnit', 0.004, 'costName', 'kg'));   % where stiffness stops paying
car.sim.racingLine.enabled = true; out = runEvent(car, 'Autocross');                                 % optimal line inside the lane
animateEvent(car, 'slalom', struct('file', 'slalom.mp4'));                                            % the CAD car through the event, grip use per tyre
```

Rule of thumb the robustness study teaches: the tyre grip level moves the score by +-120 points and nothing else in the tyre
box moves it by more than 8, so never compare designs on absolute points - compare their *ranking* across the box (`R.winRate`).

## Solve for the most optimal corner (8 Oct 2026)

Besides simulating whatever car you give it, the suite can design a corner from scratch: `optimizeCorner(car, 'front', struct('method', 'ranked'))` runs the lexicographic optimizer (`opt/ranked/`, ported from the rebuilt FSAE_Suspension_Sim) from a generic seed, satisfying every design target in order of the points it is worth under hard buildability constraints (apex angles, pivot inclination, kingpin length, upright points inside the rim, heave camber, tyre and ground clearance, cockpit zone, V.3.1.1 travel, the D.11.1.1.d hairpin steer), then places the pushrod / rocker / damper for the lightest catalogue spring at the ride-frequency target. `rankingStudy(car)` (run it in the background: `runInBackground('tests/dev/dev_ranking_full.m')`) measures what each geometry quantity is worth in event points on your car and sets the stage order. In the app: Optimizer > Method `ranked`, Optimizer > mode `Ranking study`, Suspension > `Render` (shaded design review views, exportable) and `Steering` (inner / outer steer vs rack with ideal Ackermann and the hairpin line). The design report carries the render, the steering chart, the ranked stages and the ranking table.


## The three jobs: simulate, visualize, optimize with held parameters (16 Oct 2026)

1. **Simulate any given car.** Edit anything in `car` (Vehicle / Mass / Suspension / Tires / Powertrain / Aero / Track pages, the CAD importer, or `car.<path> = value`), then `carDerive` (kinematics), `runAllEvents` (the four events on the QSS solver), `car.model = 'transient'` (the 7-DOF lap), `stabilitySuite` (yaw-moment diagram, step steer, slalom, trail-braking), `suspensionStructure` (loads and tubes), `steeringSystem`, `massProperties`, `drivelineSpec`, `checkRules`.
2. **Visualize every output.** The app's dashboards (kinematics vs travel, whole-car pose, packaging maps, shaded render in four views, steer sweep with ideal Ackermann, load-case and tube tables, mass layout, aero balance, GG diagram, track map with speed, yaw-moment diagram, manoeuvre traces, sensitivity tornado, 2-D maps, ranking chart, stage convergence), `designReport` (Markdown + PNG, sections 1-14), the dimensioned corner drawings and the setup sheet.
3. **Optimize the rest, given what is fixed.** Every optimizer takes `opts.fixed` (app: the Optimizer page's **Hold** field): a list of registry paths and hardpoint names that keep the car's values while everything else is searched - `optimizeCorner` (hardpoints, axis tilts; PSO or ranked), `optimizeSetup` (springs, bars, bias, camber), `tuneDampers` (clicks / turns), `optimizeDriveline` (sprockets, chain), `optimizeCar` (all of them, one list, with the robustness gate). Wheelbase, tracks and everything tagged FIXED in the registry are never variables; `'FIXED'` in the list holds every FIXED-tagged parameter explicitly. Example: `optimizeCar(car, struct('stages', {{'geometry','setup','driveline'}}, 'fixed', {{'tie.inner0', 'setup.springRateFront_Npmm', 'powertrain.driveline.frontSprocketTeeth'}}))` keeps the rack where it is, the front spring the team already bought and the engine sprocket, and solves for the rest.

## Courses the team may meet (16 Oct 2026)

The Autocross and Endurance layouts are not published, only their features and bands (D.11.1.1, D.12.2.2). `generateRuleTrack('autocross', struct('seed', 7, 'veh', veh))` draws one from those features — straights with the hairpin / wide-turn limits, 23–45 m turns, 9 m hairpins, slaloms at the rule spacing, chicanes, decreasing-radius turns — calibrated so this car averages what the rule says a course should (40–48 km/h; 48–57 for Endurance), with every feature's rule check in `track.features`. `trackEnsemble` makes n of them; `monteCarloTracks(car, struct('compare', struct('name', 'optimized', 'car', car2)))` runs both cars on all of them and says where the time goes and on how many courses the change wins (app: Track › Monte Carlo); the optimizers' "robust" option scores on such an ensemble instead of the one example layout.

## From the optimized corner to CAD and the build (14 Oct 2026)

Everything between "the optimizer says these hardpoints" and "someone draws, sizes and buys it" is now computed from the same `car` struct (theory guide §11):

- **Mass and inertia** — `car.mass.components` (Mass page): every lump with its position and inertia; `massProperties` derives the totals, CG, Izz / Ixx / Iyy and the unsprung masses the lap sim and the transient model use. Replace the PLACEHOLDER rows with CAD mass properties.
- **Suspension structure** — Suspension > Loads: load cases from the car's own GGV + bump / curb, member forces at the loaded pose for every case as the inner and the outer wheel, chassis pickup loads, and the lightest 4130 catalogue tube for every member at the safety factor (`suspensionStructure`).
- **Steering** — Suspension > Steering: rack length and travel, ratios, lock-to-lock turns, the hairpin as a handwheel angle, handwheel effort at the limit, the column, and the V.3.2 / F.5.7.5 / D.11.1.1.d checks (`steeringSystem`).
- **Aero** — Aero page: coefficients as a ride-height map plus the rear-wing angle, converged with the ride heights at every speed (`aero_converged`); flat by default until the team has data.
- **Driveline** — Optimizer > Driveline: the final drive as sprocket teeth with a feasible chain, on the event points (`optimizeDriveline`); the Powertrain page shows the spec (`drivelineSpec`).
- **Manufacturing outputs** — Suspension toolbar: **Drawings** (dimensioned three-view corner drawings with the tube schedule, PNG + PDF) and **Setup sheet** (springs with preload, anti-roll bar hardware, dampers, alignment, brakes, driveline, aero, tyres; .xlsx + .md).

`designReport` carries all of it (sections 9-14). Headless: `S = suspensionStructure(car); St = steeringSystem(car); [car2, r] = optimizeDriveline(car); exportDrawings(car2, folder, struct('structure', S)); setupSheet(car2)`.

## Layout

| Folder | What lives there |
|---|---|
| `app/` | `MRSolve.m` - the dashboard; `MRSolveLegacyApp.m` (was FSAE_SimSuite.m) - the old app (programmatic uifigure, dark theme): Vehicle, Suspension, Tires, Powertrain, Aero, Track, Lap Sim (qss / transient), Stability, Sweeps, Optimizer, Rules |
| `car/` | `carDefault`, `carDerive` (kinematics → derived state, cached), `carRegistry`, `carToVp` / `carVehicleParams` / `build_vehicle` (views for the two solvers), `presets/` |
| `kinematics/` | `core/` (closed-loop corner solver, sweeps, roll, lateral-g), `metrics/` (camber/toe/RC/MR/anti/packaging/damper/hand-off), `config/` (v6 hardpoints), `reports/` (the old report scripts) |
| `vd/` | `four_corner_loads.m` - the ONE lateral/longitudinal load-transfer function (3-term Milliken) |
| `lapsim/` | QSS solver: `build_ggv`, `build_ggv_surface`, `lap_sim`, `runEvent`, `runAllEvents`, …; `lapsim/transient/` the 7-DOF two-track model (`transientDerivs`, `transientBuildModel`, `transientLapSim`, `transientCompile` → MEX), the yaw-moment diagram (`yawMomentDiagram`, `steadyStateTurn`, `trimSteer`), the manoeuvres (`maneuverStepSteer`, `maneuverSlalom`, `maneuverTrailBrake`, `stabilitySuite`) |
| `tires/` | MF 5.2 tyre model (`tire_params_mf52`, `tireForces`, `tireValidity`, `tireModelChecks`, `fitTireModel`) plus the older placeholder model |
| `aero/`, `powertrain/`, `brakes/`, `track/`, `scoring/` | the physics modules (unchanged math) |
| `rules/` | `checkRules.m` - the one rules checker, `printRules.m` |
| `sweep/` | `carSensitivity.m` (OFAT tornado), `carSweep2D.m` (two-parameter maps), `carGlobalSensitivity.m` (LHS / Sobol global sensitivity), `sweepMetric.m` (event time / points / stability / custom metric), the older `sensitivity_sweep.m` (veh-based) |
| `opt/` | `optimizeCorner.m` (corner geometry), `optimizeSetup.m` (setup on event points), `tuneDampers.m` (adjusters on the transient model), `optimizeCar.m` (all three with the robustness gate), `kinematicTargets.m` (the one place target bands live), `private/` implementations |
| `report/` | `designReport.m` - automatic Markdown + PNG design-review report |
| `cad/` | `hardpointsToXlsx` / `hardpointsFromXlsx` / `hardpointRows` - hardpoints <-> the team's CAD spreadsheet (also the Suspension page's Export / Import CAD buttons) |
| `viz/` | 3-D renderers; `viz/app/` the axes-based dashboards used by the app (`vizKinematicsDashboard`, `vizClearanceHeatmap`, `vizTrackMap`, `vizTelemetryStack`, `vizGGOnEnvelope`, `vizGGVSurface`, `vizBalance`, `vizPointsBar`, `vizTornado`, `vizPowertrain`, `vizTires`, `vizCornerScene`, `vizCarScene`) |
| `tests/` | `run_all_tests` / `runTestsInBackground` (runs the suite in a separate MATLAB so the session never blocks), `kinematics/`, `lapsim/`, `tires/`, `sweep/`, `opt/`, `cad/`, `app/` |
| `docs/` | theory guides: `kinematics_THEORY_AND_CODE_GUIDE.md`, `lapsim_THEORY_AND_DESIGN_GUIDE.md` (QSS), `transient_and_optimizers_THEORY_GUIDE.md` (7-DOF model, MMM, manoeuvres, thermal, compliance, sensitivity, optimizers, CAD); `CHANGELOG.md`, assumptions |
| `examples/` | `run_all_events.m` (all four events + points through `runAllEvents`, the app's own plot tiles), `run_kinematics_report.m` |
| `archive/` | retired code and results, OFF the path (`superseded_2026-10-16/` = everything no entry point reaches any more, restorable) |

## Where the numbers come from

Hardpoints are the `NewChassis_v6` set (28 Sep 2026) on the team-confirmed **1535 / 1220 / 1180 mm** chassis. Wheelbase, tracks, roll-centre heights, roll gradient, roll-camber coefficients, motion ratios, wheel rates and the front roll-stiffness share (`LLTD_front`) are all **derived from those hardpoints by `carDerive`** every time - the lap simulator never sees a typed-in value for them. See `car/carDefault.m` for the reconciled masses/CG/brake bias/springs/ARB and their sources, and `docs/CHANGELOG.md` for what changed in the merge.

## Tests

```matlab
runTestsInBackground        % launches a second MATLAB; poll tests/results/last.txt
run_all_tests('lapsim')     % or in-session, one subfolder at a time
runInBackground('tests/dev/dev_ranked_both.m')   % any long script (ranked optimizer, big sweeps) in a separate MATLAB
```
Last full run (6 Oct 2026): 211 passed, 0 failed, 1 incomplete (the app smoke test needs a desktop).

## Known design findings (reported by the suite, not code errors)

* The v6 **front steering geometry reaches only ~9° of outer-wheel steer within the 80 mm rack travel**, against ~22° needed for a 9 m outside-diameter hairpin (D.11.1.1.d). Flagged as a CHECK row by `checkRules` and in the Vehicle page's derived table (`Max outer steer within rack travel`). Steer authority is now a hard constraint of `optimizeCorner` (Phase 3).
* **v6 bump steer** (Phase 2 transient model): the front toe curve is ≈ −0.15 deg/mm (toe-in in bump) and the rear ≈ +0.05 deg/mm (toe-out in bump) - both roll-oversteer. The car has an understeer gradient of ≈ −2 deg/g and a critical speed of ≈ 20 m/s; with the toe curves zeroed it is neutral. See the Stability page / `stabilitySuite`.
* **Phase 3 geometry optimizer result (4-6 Oct 2026, `tests/results/opt_front5.txt`, `opt_rear1.txt`):** the hairpin needs **21.4° on the OUTER wheel** (`rules/hairpinSteerNeed.m`; the v6 rack gives 8.6°). With the placeholder **80 mm** rack travel the front cannot have both hairpin steer and low bump steer; with **140 mm lock-to-lock (1.6 turns of the Narrco 15T)** the optimizer reaches 23.1° outer / 22.1° inner with the bump steer down from −0.152 to −0.033 deg/mm (band 0.02), and 130 mm would do. The rear goes from +0.053 to +0.019 deg/mm. Both corners together: K −0.23 deg/g at 15 m/s (from −2.06) and a positive static margin at 20 m/s. **The team's decision: how many turns lock-to-lock the rack will have (`car.steering.rackTravel_mm`).** The remaining balance (K should be +0.5 to +1.5 deg/g) is springs / bars, i.e. `optimizeSetup` with the trail-braking constraint.
* **The team's `Suspension Hardpoints.xlsx` is internally inconsistent**: its coordinate table and its SolidWorks variable block disagree on the front tie rod (outboard Z 160 vs 270 mm, inboard Z 160 vs 293 mm) — `hardpointsFromXlsx` reports every such mismatch. The tie-rod height is the bump-steer variable, so this needs settling in CAD first.
* Trail-braking entry into a 12 m corner: 35 % yaw-rate overshoot with the rear saturated under combined slip; braking 2 m later than the friction-limited profile spins the car (brake bias / anti-dive levers).
* The tyre model is a representative MF 5.2 parameter set (`tires/tire_params_mf52.m`), not measured data: fit real data with `fitTireModel` before trusting absolute grip levels; the validity envelope clamps out-of-range inputs and says so once per session.
* Front side-impact keep-out margin is 0.72 mm against a placeholder chassis envelope.
