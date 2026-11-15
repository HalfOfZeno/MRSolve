# MRSolve (formerly FSAE_SimSuite) — Agent Orientation & Project Status

> **Refactor in progress (Nov 2026):** read `docs/refactor/STATUS.md` first; it supersedes the status sections below.

> **Audience:** AI agents (and humans) picking up development of this codebase.
> **Purpose:** one document that lets you understand the whole suite — what it is,
> how it is built, how to run it, exactly where it was left off, and what to do next —
> without re-reading the entire tree.
> **Last reconstructed:** 2026-10-24. **Code state on disk:** 2026-10-24.
> **Repo root:** `C:\Users\yoges\Documents\FSAE_SimSuite\`
> **Team:** Midnight Racing, RIT Dubai. **Regulations:** FSAE 2027 (V1.0).

---

## 0. How to use this document

This is the map, not the territory. Authoritative sources, in order:
1. **`car/carDefault.m`** — the single vehicle definition. Every number lives here.
2. **`car/carRegistry.m`** — every user-facing parameter with units, bounds, source tag, explanation.
3. **`docs/CHANGELOG.md`** — dated history of every change (phase by phase).
4. **`README.md`** — a dense, accurate narrative overview (kept current; read it too).
5. **`docs/*_THEORY_AND_*_GUIDE.md`** — the physics/math derivations behind the code.

If this document and the code disagree, **the code wins** — and fix this document.

**Version control: git, initialized 2026-10-23** (first commit `ab75f03` on `main`). Commit your work as
you go. Before git, the project versioned by (a) timestamped folders under `reports/` and (b) an `archive/`
tree of superseded files (off the MATLAB path); both are retained and tracked as legacy history — `archive/`
is still read-only history you can restore from, and new retirements can be git-removed (or moved to
`archive/` if you want them to stay on disk but off the path). `.gitignore` excludes the regenerable
`car/cache/`, compiled MEX, editor temp and `archive/_to_delete/`.

---

## 1. Mission & current priorities

**Ultimate goal.** A complete simulator suite for the Midnight Racing FSAE car that:
1. **Simulates & visualizes** lap times, performance and full vehicle dynamics from a set of car parameters.
2. **Optimizes** chosen parameters while *holding others fixed* — an "inverse" design mode that outputs the optimal values for free variables given the team's constraints.
3. Uses (1) and (2) to **drive the actual design** of the car.
4. Presents all of this as an **engineering design dashboard**: a math/physics-driven, intuitive UI that communicates the influence and impact of every engineering decision.

**Current priority order (as set by the team, 2026-10-23):**
1. **Clean up the codebase and document it entirely for future agents** (this doc is step one of that).
2. **Finish pending features / fixes** (see §11).
3. **Complete the intended features** to reach the "complete simulator suite" vision (see §12 roadmap).

The suite already does a great deal of (1) and (2) above; the gap to the vision is mostly
**real data replacing placeholders**, **finishing the ranked optimizer polish**, and **the dashboard/UX layer**.

**MR001 (25 Oct 2026) — the current iteration.** The team discarded every earlier suspension geometry (v6, the 24 Oct
"fresh" design, the 2026-09 placeholders). `carMR001()` is the car to work on from now on: geometry inputs are inputs, the
hardpoints are a generic seed built from them (`car/mr001/mr001Seed.m`, NOT a design), and **every input parameter is walked
through and confirmed with the team one by one** through the ledger `reports/MR001/ledger.json` (`mr001Status`,
`mr001Confirm(path, value, source)`, `mr001Ledger`). `carDefault()` (v6) stays as the regression fixture of the tests and of every
stored result; do not "fix" its numbers — record the real ones in the ledger. Confirmed so far: engine = 2006 CBR600RR (PC37);
candidate: the PC37 gearbox (primary 2.111; 2.667 / 1.938 / 1.611 / 1.409 / 1.261 / 1.167) — the suite's old ratios were not a
CBR600RR's (CHANGELOG 25 Oct).

---

## 2. What the suite is (one-paragraph model)

One MATLAB suite for the whole car, driven by **one car definition** (`car/carDefault.m`):
suspension kinematics → vehicle dynamics → lap simulation → FSAE points → sensitivity sweeps → optimizers.
It is the merger of two older projects — `FSAE_Suspension_Sim` (double-wishbone kinematics, whole-car
cornering, hardpoint optimizer) and `FSAE_LTS` (quasi-steady-state lap-time simulator with real restricted
CBR600RR dyno physics, differential, brakes, scoring). Both originals are untouched archives.

**The central principle:** there is exactly ONE source of truth for every number (`car`), ONE load-transfer
function (`vd/four_corner_loads.m`), ONE rules checker (`rules/checkRules.m`), ONE kinematics solve
(`car/carDerive.m`, cached by content hash). The two legacy solvers read `car` through thin *adapter* views
(`carToVp` → kinematics code, `build_vehicle`/`carVehicleParams` → lap-sim code) that hold no numbers of their own.

---

## 3. Environment & how to run

```matlab
cd C:\Users\yoges\Documents\FSAE_SimSuite
setup                 % adds everything except archive/ to the path (safe to re-run)
MRSolve               % the MRSolve dashboard (run records); MRSolveLegacyApp = the old dark-theme app until M7
```

- **MATLAB** with a desktop for the app; the Optimization/Global-Optimization toolboxes for the optimizers
  (particleswarm, patternsearch, fmincon), Statistics for LHS/Sobol sweeps.
- **Transient model MEX:** run `transientCompile` once to build the fast 7-DOF solver; MATLAB fallback exists.
- `setup.m` excludes `archive/` and `.git` from the path by design — code in `archive/` is intentionally dead.

**Headless (no app) is fully supported** — see the API reference in §9. Everything the app does is a plain function.

**Tests:**
```matlab
runTestsInBackground                         % whole suite in a SECOND MATLAB; poll tests/results/last.txt
run_all_tests('lapsim')                      % one subfolder in-session
runTestsInBackground({'test_ranked','test_fixed'}, 'name')   % by test FILE name
runInBackground('tests/dev/dev_ranked_both.m')               % any long script in a separate MATLAB
```

---

## 4. Architecture & data flow

```
carDefault() ──► car struct (the one source of truth)
      │
      ├─ carDerive(car) ──► car.derived  (suspension kinematics; cached in memory + car/cache/*.mat by content hash)
      │                      roll centres, anti-geometry, motion ratios, wheel rates, LLTD_front, camber/toe curves,
      │                      max steer within rack travel, packaging clearances …
      │
      ├─ adapters (hold NO numbers):
      │     carToVp(car)            ──► kinematics-side view (vehicleParams-style)
      │     build_vehicle(car) / carVehicleParams(car) ──► lap-sim-side view
      │
      ├─ SIMULATE:
      │     build_ggv(car)          ──► GGV envelope (per-speed accel limits, aero, tyres, load transfer)
      │     runEvent / runAllEvents ──► Acceleration, Skidpad, Autocross, Endurance times + FSAE points
      │     car.model='transient'   ──► 7-DOF two-track time-domain lap (lapsim/transient/)
      │     stabilitySuite / yawMomentDiagram ──► handling metrics (MMM, step steer, slalom, trail-brake)
      │     checkRules(car)         ──► FSAE 2027 compliance report (every row cites its rule)
      │     suspensionStructure / steeringSystem / massProperties / drivelineSpec ──► whole-car "build" layers
      │
      ├─ OPTIMIZE (each takes opts.fixed = "hold these, solve the rest"):
      │     optimizeCorner  (hardpoints, axis tilts; method 'pso' or 'ranked')
      │     optimizeSetup   (springs, bars, bias, camber on the event points)
      │     tuneDampers     (Ohlins clicks/turns on the transient manoeuvres)
      │     optimizeDriveline (sprockets, chain)
      │     optimizeCar     (all stages, one fixed-list, with a robustness gate)
      │     rankingStudy    (what each geometry quantity is worth in event points → sets the ranked stage order)
      │
      └─ REPORT/VIZ:
            designReport(car) ──► Markdown + PNG design review (sections 1–14) in reports/<timestamp>/
            viz/app/*         ──► the app's axes-based dashboards (reusable outside the app)
            cad/*             ──► hardpoints ↔ team CAD spreadsheet; dimensioned corner drawings; setup sheet
```

**Two lap-sim models:** `qss` (quasi-steady-state GGV, default, fast, used by every event and most optimizers)
and `transient` (7-DOF two-track, time-domain, used for stability/handling and damper tuning). Set `car.model`.

---

## 5. The `car` struct schema (from `carDefault.m`)

SI units in the struct (m, kg, N, deg, Hz) **except** where a suffix says otherwise
(`_mm`, `_Npmm` = N/mm, `_NmPerDeg`). **Hardpoints stay in mm**, in the kinematics frame:
**origin = front-axle midpoint on the ground, X rearward, Y to the left, Z up.**

| Branch | Holds | Notes |
|---|---|---|
| `car.meta` | name, suiteVersion (`1.0.0-phase1`), hardpointSet (`NewChassis_v6`) | |
| `car.model` | `'qss'` \| `'transient'` | selects the lap-sim solver |
| `car.geometry` | `hpFront`, `hpRear` (left-corner hardpoints, mm), wheelbase/track (DERIVED from wheel centres), wheel radius, rim radius, widths | also home of `hpFront/Rear.compliance.*` elastokinematic coeffs |
| `car.mass` | `components` table + `useComponents` flag; DERIVED scalars: car_kg, driver_kg, frontFraction, cgHeight_m, unsprung, Izz/Ixx/Iyy, wheelInertia | **edit the component table, not the scalars** — an explicit scalar edit switches the table off for that car |
| `car.setup` | springs, ARBs (+ARB hardware), static camber/toe, brake bias, ride-height, **damper** (Ohlins TTX25, REAL vendor data), spring catalogue | what the team adjusts at the track |
| `car.tires` | MF 5.2 set from `tire_params_prior` (asphalt-anchored Hoosier-class PRIOR with an uncertainty box `tires.unc`) + muyAssumed, verticalRate, rolling resistance, `thermal` sub-struct (OFF by default) | **a prior, NOT team TTC data** — design decisions are checked across `tires.unc` with `tyreRobustness` |
| `car.aero` | CL·A / CD·A / CoP (flat); ride-height `map`, `rearWing` deltas | `aero_params_default`; flat until CFD/tunnel data |
| `car.powertrain` | `engine` (REAL restricted dyno, β=0.86), `driveline` (REAL gearbox + sprockets/chain), layout | chain final drive is the one chosen number |
| `car.brakes` | caliper (Wilwood GP200, REAL), pedal/MC/rotor/pad, MC layout (`balance_bar`) | mostly PLACEHOLDER |
| `car.steering` | rack (Narrco 15T, 87.88 mm/turn REAL), `rackTravel_mm` (TARGET 105.5 = **1.2 turns lock-to-lock, decided 24 Oct**), handwheel, efficiency, free play, `rackAheadOfFrontHoop` | |
| `car.chassis` | envelope planes (front/main hoop X, side walls, SIS heights), CV angle, `torsionalStiffness_NmPerDeg` (default `inf` = rigid; a finite value pulls `derived.LLTD_front` toward the sprung-mass split via `vd/chassisComplianceLLTD.m`, 24 Oct 2026) | PLACEHOLDER until chassis CAD / a frame twist test |
| `car.design` | ranked-optimizer design limits: apex angle, pivot inclination, kingpin length, heave camber, clearances, travel window, ride-freq target, roll-gradient target | the geometry buildability envelope |
| `car.structure` | `structureDefaults()` — load factors, SF, buckling K, 4130 tube catalogue | drives tube sizing |
| `car.ref`, `car.sim` | reference cornering condition; GGV speed grid, loop count, mesh, kinematic sweep vector | solver numerics |
| `car.sim.racingLine` | **optimal driving, part 2 (24 Oct 2026):** `enabled` (false — every stored number is a centreline number), `method` (`'time'` \| `'curvature'`), `maxIter` 3, `smoothing` 0, `margin_m` = 0.3 + overallWidth/2 (the CG path's distance from each cone line — the car has a width, the point mass does not), `cache` | `lapsim/computeRacingLine.m`, consumed by `runEvent` (Autocross / Endurance only) |
| `car.driver` | **optimal driving, part 3:** `skill` 1.0 (fraction of the GGV used, scales `ay_max` / braking in `build_ggv` via `applyDriverSkill`), `previewTime_s` 0.25, `steerRateMax_degps` 1000 (handwheel), `reactionDelay_s` 0.04 | the transient preview driver (`transientLapSim`); all PLACEHOLDER; defaults = the former hard-coded values |

`car = carRederiveTotals(car)` runs at the end of `carDefault` to populate the mass scalars from the component table.

---

## 6. Source-tag system (critical for an agent)

Every parameter in `carRegistry.m` carries a **tag** telling you how much to trust it:

| Tag | Meaning | Agent action |
|---|---|---|
| `REAL` | measured / vendor / CAD data | trust it |
| `DERIVED` | computed from other inputs (hardpoints, rules, formulas) | don't hand-edit; change the inputs |
| `TARGET` | a design aim the team set (e.g. CG height) | a goal, not a measurement |
| `PLACEHOLDER` | representative guess — **must be replaced before the number is trusted for a design decision** | flag loudly; a prime source of "finish the suite" work |
| `FIXED` | team-set, never optimized (wheelbase, tracks) | never a design variable |

`carRegistry()` returns a table: `path, label, units, tag, group, lo, hi, tip, sweepable`.
The app's parameter tables, the sweeps (which variables can be swept and over what range) and the
optimizers' design-variable lists **all read this registry**. If you add a parameter, add a registry row.

**The biggest clusters of PLACEHOLDER data** (i.e. the "replace with real data" backlog): the tyre model
(`tires.*` — the single most lap-time-sensitive numbers), aero (`aero.*` — no CFD yet), mass components
(swap for CAD mass properties), ARB hardware, most of `car.brakes`, chassis envelope, and `steering.rackTravel_mm`.

---

## 7. Module map (complete, source folders only)

Counts are `.m` files. Full file lists per folder are in the appendix of this doc's source notes;
the summary below is what each folder *is*.

- **`car/` (11)** — the one definition and its machinery: `carDefault`, `carDerive` (kinematics→derived, cached),
  `carRegistry`, `carRederiveTotals`, adapters `carToVp` / `carVehicleParams` / `build_vehicle`,
  `carHardpoints`, `hardpointRegistry`, legacy `vehicle_params_default` / `import_susp_sim_export`. `presets/`, `cache/`.
- **`kinematics/config/` (6)** — hardpoint sets (`frontHardpoints`/`rearHardpoints` = NewChassis v6), `deriveVehicleGeometry`, `makeChassisCandidate`, `mirrorHardpoints`, `vehicleParams`.
- **`kinematics/core/` (30)** — the closed-form corner solver (`solveCornerPose`, `solveBellcrank`, iterative variants),
  sweeps (`runCornerSweep`, `runLateralGSweep`, `runRollSweep`, `runSteerBumpGrid`), geometry helpers
  (`swingArmLine2D` ← instant-axis RC construction, `rodriguesMatrix`, `lineIntersect2D`, `robustFzero` …).
- **`kinematics/metrics/` (25)** — everything measured off a solved corner: camber/toe, caster/KPI, scrub/caster/trail,
  roll centre (`computeRollCenterFV`/`Paired`), anti-geometry, motion ratios, wheel rate, ride frequency, packaging
  clearance, damper force, half-shaft angle, load transfer, design targets, FSAE-rules-compliance helpers.
- **`vd/` (1)** — `four_corner_loads.m`: the ONE 3-term Milliken lateral/longitudinal load-transfer function.
- **`lapsim/` (14)** — QSS solver: `build_ggv`(+surface), `lap_sim`, forward/backward integration, apex speeds,
  `solve_ay_limit`/`solve_ax_limits`/`combined_ax_limit`, `runEvent`, `runAllEvents`, GGV lookups.
- **`lapsim/transient/` (20)** — 7-DOF two-track time-domain model: `transientDerivs`/`BuildModel`/`LapSim`/`Compile`(MEX)/`Step`,
  the yaw-moment diagram (`yawMomentDiagram`, `steadyStateTurn`, `trimSteer`), manoeuvres (`maneuverStepSteer`,
  `maneuverSlalom`, `maneuverTrailBrake`, `maneuverSim`), `stabilitySuite`, `driverSteerGuard`.
- **`tires/` (15)** — MF 5.2 model (`tire_params_mf52`, `tireForces`, `pacejka_fx/fy`, `tire_peak_forces`,
  `tireValidity`, `tireModelChecks`, `fitTireModel`), **`tire_params_prior` (the no-TTC prior + uncertainty box) and `tireEnsemble` (scenario set over the box)**, camber/heave helpers, older placeholder model.
- **`aero/` (6)** — `aero_params_default`, `aero_forces`, `aeroMap` + `aeroMapExample`, `aero_converged` (downforce↔ride-height fixed point), **`designAero` (solver-driven ClA / CdA / CoP targets and T.7 wing sizing before CFD)**.
- **`powertrain/` (2 + driveline/7 + engine/7)** — `drivelineSpec`, `optimizeDriveline`; `driveline/` (chainDrive, diff,
  gear ratios, rpm/speed, wheel force, engine-torque cache); `engine/` (restricted CBR600RR dyno, restrictor model, friction, fit).
- **`brakes/` (2)** — `brake_torque_capacity`, `wilwood_gp200_caliper`.
- **`steering/` (1)** — `steeringSystem.m` (rack/ratios/effort/column/rule checks).
- **`structure/` (6)** — `structureDefaults`, `loadCases`, `cornerMemberForces`, `sizeTubes`, `suspensionStructure`, **`linkCompliance` (toe / camber compliance derived from links, rod ends, tabs, upright, steering)**.
- **`mass/` (4)** — `massComponents` (the lump table), `massProperties` (totals/CG/inertias/unsprung), **`layoutEnvelope` (packaging boxes per component) + `optimizeMassLayout` (masses in, positions out)**.
- **`rules/` (3)** — `checkRules` (the one checker), `printRules`, `hairpinSteerNeed`.
- **`scoring/` (9)** — `benchFromCar` (relative benchmark), FSAE points per event (`points_acceleration/skidpad/autocross/endurance`), time-score laws, efficiency, total.
- **`track/` (8)** — `generateRuleTrack` (rule-feature course generator), `trackEnsemble`, `dubinsCSC`, `build_track`,
  `tracks_fsae`, `import_gps_track`, `optimize_racing_line`, endurance-laps helper.
- **`sweep/` (7)** — `carSensitivity` (OFAT tornado), `carSweep2D`, `carGlobalSensitivity` (LHS/Sobol), `monteCarloTracks`,
  **`tyreRobustness` (designs through the tyre uncertainty box: worst case, tornado, win rate)**, `sweepMetric`, legacy `sensitivity_sweep`.
- **`opt/` (12 + ranked/19 + private/4)** — `optimizeCorner`/`optimizeCornerRanked`, `optimizeSetup`, `tuneDampers`,
  `optimizeCar`, `optimizeDriveline`(in powertrain), `rankingStudy`, `kinematicTargets`, the fixed-param machinery
  (`fixedSpec`/`fixedMask`/`reduceFixed`), free-variable mappers; `ranked/` = the lexicographic optimizer
  (`lexOptimize`, `jointPolish`, `seedCornerR`, `evaluateCornerR`/`evaluateActuationR`, `solveCornerR`/`solveTravelR`,
  `cornerMetricsR`, `rankedTargets`/`rankedParams`, `hpToCorner`/`cornerToHp`, spring/roll setup, clearance/intrusion).
- **`report/` (2)** — `designReport`, `setupSheet`.
- **`cad/` (6)** — `hardpointsToXlsx`/`hardpointsFromXlsx`/`hardpointRows`/`teamVariableMap` (CAD round trip),
  `cornerDrawing`/`exportDrawings` (dimensioned three-view drawings).
- **`viz/` (13) + `viz/app/` (28)** — 3-D renderers and the app's axes-based dashboards (kinematics, clearance,
  track map, telemetry, GG, balance, points, tornado, powertrain, tyres, mass layout, aero balance, yaw-moment,
  manoeuvre traces, steer sweep, ranking, stages, shaded design render, sweep map, Monte Carlo …).
- **`viz/cad/` (5)** — the posed-CAD event viewer: `cadModel` (STL + hardpoint placeholders), `poseCar`, `cadViewer` (+ `update`), `animateEvent` (transient manoeuvre → animation + grip insight), `cadKinematicSweep`. STL files go in `cad/models/`.
- **`util/` (4)** — `getNested`/`setNested`/`getfield_or` (dotted-path access), `structHash` (the cache key).
- **`app/` (1)** — `MRSolve.m` (dashboard) + `MRSolveLegacyApp.m` (was FSAE_SimSuite.m): the old app (pages: Vehicle, Mass, Suspension, Tires, Powertrain, Aero, Track,
  Lap Sim, Stability, Sweeps, Optimizer, Rules).
- **`tests/` (~90 across subfolders)** — `run_all_tests`, `runTestsInBackground`, `runInBackground`; suites under
  `kinematics/`, `lapsim/`, `opt/`, `tires/`, `sweep/`, `cad/`, `app/`, plus `dev/` long-running scripts.
- **`docs/`** — theory guides, CHANGELOG, assumptions, `_snippets/` (raw changelog/readme/theory entries per session).

---

## 8. Conventions & gotchas (read before editing)

- **Coordinate frame (hardpoints):** origin at the front-axle midpoint on the ground, **X rearward, Y left, Z up**, millimetres.
- **Camber sign:** SAE — negative = top of tyre inboard. **Toe:** project convention toe-OUT positive.
- **Hardpoints are the left corner**; the right is `mirrorHardpoints` (Y → −Y). Lateral cases are a left turn, mirrored.
- **`carDerive` is cached** by a content hash of the kinematic inputs (memory + `car/cache/*.mat`). It recomputes only
  when a kinematic input changes. `codeVersion` in `carDerive` bumps the cache when the derivation logic itself changes
  (currently 10: 9 = the 14 Oct instant-axis construction, 10 = the 24 Oct chassis torsional compliance in `LLTD_front`). If you change kinematics math, bump it.
- **Adapters hold no numbers.** Never put a value in `carToVp`/`build_vehicle`/`carVehicleParams`; put it in `car` + registry.
- **Mass model:** edit `car.mass.components`, not the scalars — an explicit scalar edit silently switches the component model off.
- **`opts.fixed`** is the universal "hold these" list understood by every optimizer (`opt/fixedSpec.m` parses it):
  registry paths, hardpoint names (`tie.inner0`, one coord `tie.inner0(3)`, `front:`/`rear:` prefix), axis tilts, ranked
  names, and `'FIXED'` = every FIXED-tagged parameter. Held entries leave the search vector entirely (not pinned by bounds).
- **Git, since 2026-10-23** (`main`, first commit `ab75f03`). `reports/<timestamp>/` snapshots and the `archive/` tree remain as legacy history and are tracked in the repo; `setup.m` still keeps `archive/` off the MATLAB path.
- **Tyre/aero/mass/brake/chassis numbers are mostly PLACEHOLDER** — absolute grip and downforce levels are not yet trustworthy.
- **Rules checker cites rules.** Every `checkRules` row carries its FSAE 2027 rule number; keep that discipline when extending it.

---

## 9. Callable function API reference

Everything the app does is a plain function. `car` flows through the whole pipeline
(`car → carDerive → build_vehicle → build_ggv → lap_sim`). `opts` is always an optional struct;
most accept `opts.progress = @(frac,msg)`. A `[]` car means `carDefault()`.

### Lap sim
- `runEvent(car, eventName, opts) -> out` — one dynamic event; `eventName` ∈ `'Acceleration'|'Skidpad'|'Autocross'|'Endurance'`.
  opts: `bench, track, veh, ggv, V_grid, n_loops, mesh_m, model('qss'|'transient'; transient adds dt/speedMargin/maxSteer_deg/useMex),
  racingLine (true | false | struct of car.sim.racingLine overrides — drive the optimal line inside the lane instead of the centreline; default car.sim.racingLine.enabled = false)`.
  returns: `event, veh, ggv, track, res, pts, (Endurance) n_laps/total_time_s/eff, timing`; with the racing line also `trackCentreline`,
  `res.racingLine (x, y, s, kappa, offset_m, lapTimeCentreline_s, lapTime_s, gain_s, method, margin_m, fellBackToCentreline)`;
  Skidpad / Acceleration skip the line with `racingLineNote` (fixed rule geometry).
- `computeRacingLine(track, veh, ggv, rl, opts) -> [trackRL, info]` — the optimal line for THIS car on THIS track (24 Oct 2026): `track/optimize_racing_line`
  (min-curvature QP, open or closed) in `'curvature'` mode, or the `'time'` fixed point (line → `lap_sim` speeds → speed-weighted curvature cost → line, `rl.maxIter` passes);
  the centreline is a feasible candidate so `info.gain_s >= 0`. Cached in-session by `structHash` (track + corridor + GGV). `rl` = `car.sim.racingLine`.
- `optimalDrivingReport(car, track, opts) -> R` — centreline vs racing line (QSS) and, with `opts.transient`, the transient driver on the line.
  opts: `veh, ggv, racingLine (overrides), transient, transientOpts, n_loops, file (PNG), title`.
  returns: `lapTimeCentreline_s, lapTimeRacingLine_s, gain_s, gainPct, lapTimeTransient_s, driverLoss_s, features (table per track feature), byType, speed, fig (invisible), lines`.
- `applyDriverSkill(ggv, skill) -> ggv` — scales `ay_max`, `ax_brake_max` and the (V, ay) surface by `car.driver.skill` (called by `build_ggv` when < 1; full throttle takes no skill).
- `runAllEvents(car, bench, opts) -> all` — all four events + D.9–D.13 points. `bench.<event>.Tmin`, `bench.efficiency`.
  returns: `veh, ggv, accel, skidpad, autocross, endurance, scores, total, summary(table)`.
- `build_ggv(veh, V_grid, build_surface) -> ggv` — G-G-V envelope vs speed.
  returns: `V, ay_max, ax_accel_max(>0), ax_brake_max(<0), Fz_front/rear, front_grip_share, balance_indicator(>0=understeer), front_limited, LLTD_total_front, brake_lock_margin, surface`.
- `lap_sim(track, veh, ggv, n_loops) -> res` — QSS point-mass lap (`n_loops` default 3, closed tracks).
  returns: `s, V, t, lat_g, long_g, ax, throttle, brake, rpm, gear, Fz_front/rear, lap_time, top_speed, length`.

### Car
- `carMR001([opts]) -> car` — the MR001 iteration (25 Oct 2026): seed geometry from the inputs + every ledger value; `opts.applyLedger=false` = bare seed.
  A designed geometry saved as `reports/MR001/MR001_geometry.mat` (`hpFront, hpRear, label`) replaces the seed.
- `mr001Status([mode, group])` — `'summary'|'next'|'list'|'xlsx'`; `mr001Confirm(path, value, source[, note, status]) -> [car, L]`;
  `mr001Ledger('load'|'reset'|'save'|'apply'|'file')`; `mr001Set(car, path, value)` (registry paths + `mass.components(k).field`).
  Ledger status: `unconfirmed | candidate | confirmed | output`. Tests point `MR001_LEDGER` (env var) at a scratch file.
- `carDerive(car, level, force) -> car` — solves kinematics → `car.derived` (cached); `level` `'quick'|'standard'|'full'`, `force` ignores cache.
  car.derived: `sweepFront/Rear, handoff, LLTD_front, rollGradient_degPerG, rcHeightFront/Rear_m, rollCamberCoeff*, rollSteer*, motionRatio*, wheelRate*, Kphi*, rideFreq*, strokeFront/Rear, chassisSIS, packagingFront/Rear, rules, key/level/timestamp`.

### Optimizers (opt/)
- `optimizeCorner(car, corner, opts) -> [carOut, result]` — corner-hardpoint optimizer; `corner` `'front'|'rear'`.
  opts: `method('pso'|'pso+patternsearch'|'ranked'), freeAxisTilt, boundMm(30), tieBoundMm(120), tiltBoundDeg(6), swarmSize(20), swarmIters(15), penaltyWeight(200), checkPackaging, seedHp, fixed, rng`.
  result: `hp, x, cost, diag, rules, opts, time_s`.
- `optimizeSetup(car, opts) -> [carOut, result]` — springs/ARBs/bias/camber/toe on event points; geometry fixed.
  opts: `tracks, fixed, vars, events, maxEvals, method('surrogateopt'|'patternsearch'), snapSprings, bench, stability('check'|'constrain'|'off'), seed`.
  result: `x0, x, vars, J0, J, history, events0/events, rules, stability0/stability, time_s, accepted` (false ⇒ carOut unchanged).
- `optimizeCar(car, opts) -> [carOut, result]` — chains geometry → setup → dampers (+optional driveline) with rules + transient re-check.
  opts: `stages(default {'geometry','setup','dampers'}), quick, corner, setup, dampers, driveline, fixed, bench`.
  result: `stages, before/after, accepted, report(cellstr), time_s, fixed`.
- `tuneDampers(car, opts) -> [carOut, result]` — Ohlins LS clicks / HS turns on the TRANSIENT model.
  opts: `lsClicks, hsTurns, slalomV(13), slalomSpacing(9.14), stepV(15), cornerRadius(12), weights{pathError,settling,overshoot,body}, fixed`.
  result: `grid(table), J(matrix), best{clicks,turns,score}, base`.
- `rankingStudy(car, opts) -> ranking` — ranks suspension quantities by event-points worth (slow ~30–60 min; use `opts.quick`).
  opts: `quick, V_grid, nSweep(9), passes(2), retuneLLTD, outFile(reports/ranking/ranking.mat), progress`.
  returns: table sorted by `PointsAtStake` (`Quantity, LTSField, Optimum, PointsAtStake, Skidpad, Autocross, Endurance, PointsAtStakeFixedLLTD, Sweep`).
- `optimizeCornerRanked(car, corner, opts) -> [hpOut, result]` — the lexicographic optimizer (normally via `optimizeCorner(...,'ranked')`).
  opts: `nStarts(12), seed('generic'|'car'), targets, stages('corner'|'actuation'|'both'), rng(0), budget, jointPolish, fixed`.
  result: `corner, metrics, actuation, cornerStages/actuationStages, history, feasible, gMax, targets, time_s`.
- `fixedSpec(fixed, car) -> F` — parses the shared `opts.fixed` list. returns: `paths, points{corner,field,coord}, tilt, raw`.

### CAD viewer (24 Oct 2026, viz/cad/)
- `animateEvent(car, event, opts) -> out` — event 'stepSteer'|'slalom'|'trailBrake'|'skidpad'|'lap' (or a result struct); opts show/camera/fps/speed/file/headless/maxFrames; out.frames, insight (lines), limits (table), res.
- `cadViewer(ax, car, opts) -> H`, `H.update(state, loads)`; `poseCar(car, state, M)`; `cadModel(car, opts)`; `cadKinematicSweep(car, corner, opts)`.

### Deformation (24 Oct 2026)
- `carCompliance(car) -> [cF, cR, src]` — the compliance both solvers use: `car.structure.compliance.model` 'derived' (structure/linkCompliance.m, in car.derived.complianceFront/Rear) | 'manual' (hp.compliance) | 'rigid'. Default 'manual' (byte-identical); `optimizeEverything` sets 'derived'.
- `linkCompliance(hp, d, car, axle) -> [C, info]` — toePerFy, camberPerFy, toePerFx, camberPerFx, toePerMz (front: steering stiffness term); info.members / unitLoads.
- `carDerive` adds `complianceFront/Rear`, `rollFactorFront/Rear` (frame twist: per-axle roll = body roll x factor), `chassisCompliance`, `LLTD_front_rigid`.
- `stageChassis(car, ctx, opts)` (opt/private) — torsional stiffness vs its mass on the robust points, knee from marginalReturns; the 'chassis' stage of optimizeEverything.

### Design-under-uncertainty (24 Oct 2026)
- `tyreRobustness(car | {name, car; ...}, opts) -> R` — every design through `tireEnsemble(car.tires)` (OAT lo/hi + `opts.nLHS` joint samples).
  returns: `table` (design x scenario: points, event times, balance), `summary` (nominal/mean/sd/worst/worstScenario/meanRegret), `tornado`, `winRate`, `bench`, `ensemble`.
- `designAero(car, opts) -> D` — ClA sweep per L/D (`opts.ClA`, `opts.LD`, `opts.CdA_body`), CoP sweep (`bestCoP`, `neutralCoP`, `massBalanceCoP`), grip-robustness (`pointsGripLo/Hi`), T.7 box (`achievableClA`), `targetClA`, `wings` (front/rear/floor ClA, area, span, chord, `rulesBox`, `checks`), `lines`.
- `optimizeMassLayout(car, opts) -> [carOut, R]` — positions of the boxed components (`layoutEnvelope(car)`) on the (frontFraction, cgHeight) points map; `opts.map` reuses `R.map`, `opts.fixed` (default the wings), `opts.wIzz` (0.15 pts per kg m^2).
  returns: `map, vars, x0, x, J0, J, before/after (massProperties), points0/points, moves (table), lines`.
- `benchFromCar(car, margin=0.97) -> bench` — a relative scoring benchmark (the car itself, `margin` quicker).
- `marginalReturns(car, path, range, opts) -> R` — diminishing returns of ANY registry path (hardpoint coordinates included): sweeps `range` ([lo hi], a vector, or the registry row) in `opts.n` (9) steps on `opts.metric` ('Points' default via `benchFromCar` once; an event time; `@(car, eo)`), and reports `knee` (slope < `kneeFrac` 0.10 x peak), `plateau` (within `plateauPts` 0.5 of the best), `gainToKnee/gainBeyondKnee`, `direction`, `marginal/marginalPerPct/peakMarginal`; `opts.costPerUnit/costName/minPointsPerCost` -> `pointsPerCost`, `breakEven`; `opts.monteCarlo = n` -> `band.mean/sd/perCourse`, `kneePerCourse`, `kneeSpread` over n rule courses per event; `opts.tyreBox` -> `kneeGripLo/Hi`; `lines`.
- `marginalReturnsTornado(car, results | paths, opts) -> T` — `marginalReturns` on the top `opts.k` (5) bars of a `carSensitivity` result: table `path, impact, knee, plateau, gainToKnee, gainBeyondKnee, direction`.
- `marginalReturnsRanked(car, corner, opts) -> T` — recommended tolerance per ranked stage from the ranking study's `Points(Value)` sweeps (`recommendedTol` = distance from the optimum inside which the marginal cost stays < `kneeFrac` x peak; `pointsWithinTol`); without `reports/ranking/ranking.mat` the `kinematicTargets` bands with note 'no ranking study on disk'.
- `vizMarginalReturns(ax, R) -> H` — the curve with knee / plateau / break-even lines, the course band (right axis) and the grip lo / hi curves.
- `chassisComplianceLLTD(Kf, Kr, Kc, a_f) -> [LLTD_front_eff, info]` — three-spring chassis-in-series model (vd/); `inf` -> `Kf/(Kf+Kr)`, `0` -> `a_f`; used by `carDerive` (`derived.LLTD_front` vs `derived.LLTD_front_rigid`, `derived.chassisCompliance`).

### Aero (gap 6, 25 Oct 2026)
- `aeroMapFromTable(file | table[, opts]) -> map` — CFD / tunnel runs (hF_mm, hR_mm + ClA/CdA/CoP | CL/CD + opts.A | Fz/Fx + opts.V_mps) -> `car.aero.map`
  (full grid as is, scattered runs gridded on the hull; `.runs`, `.hull`, `.gridded`).
- `aeroPlatformReport(car[, opts]) -> R` — per-speed ride heights / ClA / CoP / front load share steady, braking, driving; `R.balanceDrift`,
  `R.copBrake`, `R.sens` (dClA/dh, dCoP/dh, equivalent pitch sensitivities per g), `R.stall`, `R.platform` (sag at Vmax and the wheel rate /
  ride frequency that holds it to `allowSag_mm`), `R.lines`. Flat map -> says so.
- Design-time stages: `'dimensions'` (`stageDimensions`: wheelbase / track grid, rules gates, slalom check) and `stability = 'gate'` in
  `optimizeEverything` (`transientGate(c1, c2[, opts])`: slalom Vmax, step overshoot / settling, trail-brake entry must not get worse).

### Powertrain
- `shift_schedule(ep, dl, r_wheel[, hyst]) -> S` — held-gear shift logic (25 Oct 2026): `S.V_up(g)` upshift speeds at the force crossover,
  `S.step(gPrev, V)` with hysteresis (downshift below `hyst`·V_up(g−1), default 0.85), `S.trace(V, closed)`, `S.rpm(V, gear)`.
  `forward_integration` charges `driveline.shift_cut_s` of coasting per upshift of this schedule (`driveline.shiftCutInQSS`, default true)
  and reports gear / rpm telemetry from it. The FORCE still comes from `wheel_force_at_speed`'s per-node optimum.
- `optimizeDriveline(car, opts) -> [carOut, result]` — chain final drive as integer sprockets on event points.
  opts: `events, bench, nRatio(9), front(12:15), rear(32:56), V_grid, tracks, fixed`.
  result: `ratioScan, pairs, best, J0, J, times0, times, accepted(false ⇒ baseline; candidate in candidateJ/candidateTimes), report, time_s`.
- `drivelineSpec(car, opts) -> S` — spec sheet. `opts.results`(runAllEvents) adds per-event gear use.
  returns: `gears(table), chain, diff, finalDriveFromTeeth, finalDriveUsed, halfShaft, events, lines`.

### Rules
- `checkRules(car, opts) -> report` — FSAE 2027 V1.0 checker; `opts.results` adds track avg-speed rows, `opts.veh` reuses the vehicle.
  returns: `rows{name,rule,value,limit,pass,note,kind('gate'|'info')}, table, allPass, nFailed, failReasons`.
  covers V.1.2, V.1.3.1/.2, V.3.1.1, V.1.4.2, V.4.1, T.3.1.2.c, IC.1.1.1.b, IC.2.4.3, D.11.1.1(.d)/D.12.2.2.

### Transient / stability (lapsim/transient/)
- `stabilitySuite(car, opts) -> S` — MMM at 3 speeds + step steer + slalom + trail-brake.
  opts: `veh, ggv, M, mmmSpeeds([10 15 20]), stepSpeed(15), slalomSpacing(9.14), cornerRadius(12), quick`.
  returns: `mmm(k), stepLinear, stepLimit, slalom, trailBrake, summary(table), findings, car, usedMex`.
- `yawMomentDiagram(car, V, opts) -> mmd` — MMM diagram at speed V.
  returns: `V, beta_deg, delta_deg, ay_g, N, CN, trim, ayMaxTrim_g, stabilityIndexAtLimit, stabilityMoment_NmPerDeg, controlMoment_NmPerDeg, understeerGradient_degPerG`.
- `transientLapSim(track, car, opts) -> res` — time-domain lap on the 7-DOF model with a preview driver.
  opts: `veh, ggv, qss, dt(0.002), speedMargin(0.985), log_dt(0.01), maxTimeFactor(2.5), maxSteer_deg, useMex, gripCorrection`.
  returns: `lap_sim` fields + `res.transient` (time histories + max yaw/sideslip/roll/pitch, offTrack, path error rms).

### Whole-car "build" layers
- `suspensionStructure(car, opts) -> S` — load cases → member forces (inner+outer) → tube sizing → chassis pickups.
  opts: `veh, ggv, V, cases`. returns: `cases, front/rear{evaluations,perCase,members,tubes,pickups,ballJoints,note}, settings, summary`.
- `steeringSystem(car, opts) -> S` — rack/ratios/lock-to-lock/hairpin/effort/column/rule checks. opts: `ayG, veh, ggv`.
  returns: `rack, ratio, effort, column, rules(table), lines`.
- `massProperties(car) -> P` — from `car.mass.components`.
  returns: `total_kg, car_kg, driver_kg, cg_mm, frontFraction, cgHeight_m, sprung_kg, sprungCg_mm, Izz/Ixx/Iyy_kgm2, unsprung_kg(FL/FR/RL/RR), unsprungPerCorner_kg, unsprungCgHeight_m, wheelInertia_kgm2, table, placeholderRows`.

### Report
- `designReport(car, opts) -> out` — one Markdown + PNG figures (sections 1–14).
  opts: `folder, title, bench, stability, sweep, optimizer, results, structure`. returns: `file(.md), folder, figures, results, stability, rules`.

### Sweeps (sweep/)
- `carSensitivity(car, vars, eventName, opts) -> [results, tBase, base]` — OFAT tornado; `vars` = struct array or cellstr of registry paths (±10%).
  results(k): `name, path, valueBase, valueLow/High, tLow/High, dt_low/high, impact` (sorted).
- `carSweep2D(car, pathX, xs, pathY, ys, metric, opts) -> out` — 2-param map; metric via `sweepMetric` (event/'Points'/'Stability'/handle).
  returns: `xs, ys, pathX, pathY, metric, names, Z, Zall, base, best, xBase, yBase`.
- `carGlobalSensitivity(car, vars, metric, opts) -> out` — SRC/PRCC (+optional Sobol); opts `N, method('lhs'|'sobol'), seed, parallel, …`.
  returns: `vars, X, Y, names, src, prcc, R2, S1/ST, ranking(table)`.
- `monteCarloTracks(car, opts) -> mc` — car(s) over n rule courses per event.
  opts: `n(12), events({'Autocross','Endurance'}), compare{name,car}, seed(1000), tracks, V_grid`.
  returns: `tracks.(event), cars, (per event) time_s/avgSpeed_kmh/points/delta_s/featureTime/featureTypes, summary(table), report`.

### Tracks (track/)
- `generateRuleTrack(event, opts) -> track` — one rule-feature course; `event` `'autocross'(open)|'endurance'(closed)`.
  opts: `seed, ds_mesh(1.0), transition_m, width_m, targetLength_m, severity(0.6), veh, ggv, maxTries(12)`.
  track: build_track schema + `event, gen, features(table), rules, closure_gap_m, avgSpeed_kmh`.
- `trackEnsemble(event, n, car, opts) -> [tracks, summary]` — n calibrated courses; summary table (length, speeds, severity, feature counts, rulesPass).

### CAD (cad/)
- `hardpointsToXlsx(car, file) -> out` — export to the team CAD spreadsheet (sheets Coordinates, Team Variables, Global Variables, Both Sides, Vehicle).
  returns: `file, coordinates, teamVariables, variables, checks`.
- `hardpointsFromXlsx(file, car) -> [car, info]` — read back into `car.geometry.hpFront/hpRear`; matches by 'Suite field' then description; rebuilds pivot axes; reports mismatches.
  info: `matched, kept, ignored, warnings, variableMismatches, file`.

---

## 10. Status: what is done (phase timeline)

- **28 Sep 2026 — Phase 1 merge.** Two projects unified onto one `car` struct; one load-transfer function,
  one rules checker, one cached kinematics solve, one headless pipeline, the app, the dashboards, the registry.
  v6 hardpoints on the team-confirmed 1535/1220/1180 mm chassis; all previously-divergent numbers reconciled.
- **1–6 Oct — transient model, tyre model, sweeps, setup/damper optimizers, review fixes.**
  Last **full** test run logged: **2026-10-06 → 212 passed, 0 failed, 1 incomplete** (the app smoke test needs a desktop).
- **8 Oct — ranked (lexicographic) corner optimizer + ranking study + design render + steering chart.**
  Designs a corner from a generic seed, target by target in order of the points each is worth, under hard buildability constraints.
- **14 Oct — the whole-car "build" layers (theory §11, §7.7):** mass/inertia model, suspension structural loads + 4130 tube
  sizing, steering system (effort/ratios/rule checks), aero ride-height map + convergence, chain driveline optimizer,
  manufacturing outputs (dimensioned corner drawings + setup sheet). Plus the instant-axis roll-centre construction.
- **16 Oct (two sessions) — the current frontier:**
  - `opts.fixed` "hold these, optimize the rest" across every optimizer; `driveline` stage added to `optimizeCar` (theory §7.8).
  - Rule-feature course generation (`generateRuleTrack`), Monte-Carlo-over-courses, "robust" objective (theory §12).
  - Ranked optimizer robustness rework (`lexOptimize` subspace-SQP pre-step + whole-box restarts; `jointPolish` reworked).
  - **61 stale files retired** to `archive/superseded_2026-10-16/`.
- **24 Oct 2026 (later) — deformation + whole-car optimizer + optimal driving + marginal returns + CAD viewer.** See the 2026-10-24 CHANGELOG sections.
- **25 Oct 2026 — MR001 and the geometry sprint (CURRENT STATE).** Every earlier geometry discarded; `carMR001()` + ledger
  (`reports/MR001/ledger.json`, 172 rows, all inputs valued and sourced: 58 Driven / 37 Derived_True / 60 Derived_Est / 17 PLACEHOLDER).
  Gearbox corrected to the PC37 ratios; QSS gearshift losses with a held-gear schedule (`shift_schedule`); gaps 1–3, 6, 7 closed
  (`Kband`, `stageDimensions`, `transientGate`, `aeroMapFromTable` + `aeroPlatformReport`, rcMigration 10 mm, rack / actuation boxes).
  **First MR001 geometry delivered** (run 3 front in the packaging boxes + run 2 rear): `reports/MR001/MR001_geometry.mat`,
  `MR001_chassis_nodes.xlsx/.csv`, `MR001_Suspension_Hardpoints.xlsx`; all rule checks pass, hairpin 22.1°, travel 63/57 mm.
  Setup stages (K ∈ [0.5, 1.5]) for runs 2/3 were still running at the time of writing (`tests/results/mr001_design2/3.log`).
  Engineering report (Claude Doc): https://claude.ai/artifact/Rhdnq3H9jiS8LgfFsefg9X . Commits 06fe9d1 … 58990da.
  NOT a final optimum: see the report §1 (targets define it; local multistart; four envelope inputs are candidates; the full
  `optimizeEverything` chain with `stability='gate'` has not been run on MR001; tyre is a prior).
- **24 Oct 2026 — design under uncertainty.** No-TTC tyre prior + uncertainty box + `tyreRobustness`; `designAero` (solver sets ClA/CdA/CoP
  targets and T.7 wing sizes before CFD); `optimizeMassLayout` (masses in, positions out, boxed by `layoutEnvelope`); the steering
  lock-to-lock DECISION (1.2 turns = 105.5 mm, TARGET); the rear bump-steer DOF fix in `rankedTargets`; both corners re-designed from the
  generic seed (`tests/dev/dev_ranked_fresh.m` → `reports/design_2026-10-24/`). See CHANGELOG 2026-10-24.
- **23 Oct 2026 — version control + handoff.** Added this `AGENTS.md` (mirrored to the claude.ai project as
  `AGENT_GUIDE.md`); **initialized git** (`main`, first commit `ab75f03`, 718 files, `.gitignore` for caches/MEX/temp).
  See CHANGELOG 2026-10-23.

**Docs are coherent and merged** through 16 Oct (CHANGELOG, README, both theory guides). The `docs/_snippets/`
folder holds the raw per-session entries (working pattern; keep it).

---

## 11. Pending / in-flight work (priority 2)

### The ranked optimizer has not fully converged (the #1 pending fix)

**UPDATE 2026-10-24: FIXED the DOF side** — `rankedTargets` `hint.bumpSteer` is now `[tie, lower-arm mounts]`; the rack travel is set
(1.2 turns). The fresh two-corner run from the generic seed is in `reports/design_2026-10-24/` (see its `ranked_fresh.log` in
`tests/results/`); read the stage table there before touching the optimizer again. The 23 Oct diagnostic below is kept for the reasoning.

**UPDATE 2026-10-23 (diagnostic; needs a team decision, not a code fix).** The rear bump-steer miss is a *hold-dominance tradeoff, not a convergence bug*. Froze the ranked run's rear wishbone and minimised bump steer over the DOFs: **tie rod alone -> 6.00 deg** (the optimizer got 6.59), **tie + lower mounts (no holds) -> 0.003 deg**, but **tie + lower mounts WITH the rollCamber<=0.58 / rcHeight>=8 holds the earlier high-point stages set -> only 5.85 deg**. Two coupled facts: (1) the `bumpSteer` stage's `stage.vars` is `tie` only, yet bump steer is physically set by the tie rod AND the lower-arm instant centre (the mounts) -- the tie rod alone cannot null it for the frozen wishbone; (2) even freeing the mounts, the rollCamber (~19 pts rear) and rcHeight holds mathematically cap bump steer at ~5.85 deg. So `lexOptimize` and `jointPolish` are behaving correctly (the rear polish is a legitimate no-op), and the rear simply cannot hit low rollCamber + the rcHeight band + near-zero bump steer at once on the generic-seed packaging. **This is a design-priority call (see section 12):** to buy low rear bump steer, loosen the rollCamber/rcHeight hold tolerances or demote them below bumpSteer in the rank order (costing their event points), and/or widen the rear toe-link packaging box. When that is decided, the matching code change is to add the lower-arm mounts to `rankedTargets`' `hint.bumpSteer` (currently `tie`) so the subspace-SQP pre-step moves the DOFs that actually set bump steer. Same reasoning covers the rear rcMigration (16 mm) and kpi (15 deg) misses: their DOFs are frozen by the same holds.

The latest two-corner run is **`tests/results/ranked_both4.log` → `reports/ranked_2026-10-16_0336`**
(the newest of the two 16 Oct runs; `ranked_both3.log` is the earlier `_0252` run). Both corners finished
**feasible and rules-PASS**, and the lap improved (endurance lap 65.443 → 65.271 s) — **but not every
lexicographic target is met**, so the design is legal, not converged.

- **FRONT (feasible, cost 12.54): close but not clean.** Met: anti, KPI, scrub, caster, trail (9.9 err 0.09),
  Ackermann (49.9 %), motion ratio/progression. **Misses:** bump steer **0.0312 vs 0.02 deg tol** (over by ~0.011),
  rcMigration **23.25 vs 2**. Front polish improved the objective (274.9 → 137.7).
- **REAR (feasible, cost 3912.8): the hard failure.** **Bump steer 6.59 vs 0.02 deg** (the long-standing stage-3
  problem — barely better than run #3's ~7 deg and essentially unchanged from the `_0252` run's 7.04), rcMigration
  **16.17 vs 2**, KPI off by **~7 deg**. Rear stage 3 freezes the rear geometry so far out that the **rear polish is a
  no-op** (objective 109396 → 109396, kept).
- rollCamber on both corners (0.605 / 0.570) is a `floor`/`hold=true` "lower-is-better" stage, so its large error is
  expected, not a convergence miss — though it sits above its hold tolerance.

**Current code behavior** (16 Oct rework): `jointPolish` minimizes the tolerance-scaled SSE of only the still-unmet,
non-priced stages while holding priced stages (rollCamber, rcHeight) within achieved error+tol and every met target
within tol — one swarm then multi-start SQP (`polishEvals` 4000). `lexOptimize` adds a **subspace-SQP pre-step**
(moves only the variables a metric depends on, `stage.vars`, with jitter restarts) and a **whole-box restart** (7th swarm)
when the six local swarms stall or the target still misses by >10 tolerances.

**Recommended next action (for the next dev session):** target the **rear bump-steer stage** — it is the single failure
gating the whole rear corner and is why the rear polish does nothing. Verify the rear `bumpSteer` `stage.vars` actually
maps to the rear tie-rod/toe-link pickup DOFs and that lb/ub give the subspace SQP enough travel to pull 6.6° back; if the
geometry genuinely can't reach 0.02°, the tolerance or the rear toe-link packaging needs rethinking. Separately,
**`rcMigration` misses on both corners (23 / 16 vs tol 2) and is never recovered** — confirm it has a `stage.vars` mount
mapping and a whole-box restart path; it reads as un-optimized rather than merely held. Key files:
`opt/ranked/jointPolish.m`, `opt/ranked/lexOptimize.m`, `opt/ranked/rankedTargets.m`.

### Next actions (25 Oct 2026, in order)
1. Read the run 2 / run 3 setup results (`RS.stability`: K, margins), append to the report §7.7 and `reports/MR001/README.md`; copy run 3's ledger over `reports/MR001/ledger.json` (done once already — re-copy if the setup stage wrote candidates).
2. Convergence certificate: `optimizeCorner` front and rear on `carMR001()` with `nStarts` 24, two other seeds; accept if met targets stay met and misses move < 10 %.
3. Full chain on MR001: `optimizeEverything(carMR001(), struct('stages', {{'mass','geometry','aero','setup','chassis','steering','brakes','driveline','dampers'}}, 'robust', struct('n', 4), 'stability', 'gate', 'tyreBox', true))` after `layoutEnvelope` boxes carry the frame concept (main hoop now 1120).
4. Re-run `test_everything` (two tests were being fixed: dimension-test expectation and the gate cache) and the full suite; `transientCompile` from a fresh MATLAB.
5. Gap 8 (dashboard layer) and gap 4 (skidpad tyre-calibration routine) after the CAD deadline; the end-of-sprint codebase evaluation by a fresh agent (cleanliness, readability, physics basis, completeness) is requested by the team.

### Other concrete loose ends:
- **Full test suite re-run 2026-10-24 (end of session 2) -> `tests/results/full_20261024b.txt`: 312 passed / 1 failed / 2 incomplete of 314.** The one failure is `test_transient/testMexMatchesMatlab`: the compiled `transientStep_mex.mexw64` is the 6 Oct build (105 model fields; the model now has 107 - the frame roll factors) and `transientCompile` could not overwrite it while other MATLAB sessions held it. Run `transientCompile` once from a fresh MATLAB with no other session open. The MATLAB fallback is used automatically meanwhile (`transientMexOk`).
- (older) **Full test suite re-run 2026-10-23 -> `tests/results/last.txt`: 283 passed / 1 failed / 2 incomplete of 285** (the 6 Oct "212" predates the 8-16 Oct test modules). The one failure is `test_transient/testMexMatchesMatlab`: Windows **Application Control policy is blocking** the pre-compiled `transientStep_mex.mexw64`, so the MEX-vs-MATLAB comparison cannot run (the pure-MATLAB transient path passes). Fix: allow/re-sign the MEX under the machine policy, or re-run `transientCompile`. `test_app_smoke` stays incomplete (needs a desktop).
- **`archive/_to_delete/` -- DELETED 2026-10-23.** The four stale sync copies were removed after `git grep` confirmed nothing in tracked source references them (only docs/config mention the path); the folder was git-ignored, so no tracked change.
- **App smoke test** (`test_app_smoke/testBuildAndDrivePages`) is INCOMPLETE without an interactive desktop — expected, not a failure.

---

## 12. Open design decisions (waiting on the team, not bugs)

These are surfaced BY the suite; they block design progress, not the code:
- **MR001 ledger walk (25 Oct 2026)** — 125 inputs, 1 confirmed, 8 candidates. The walk order is in `mr001Status`; the first
  batch the team owes is identity + geometry (tyre make / size, wheelbase, tracks, wheel radius, rim) and the component masses.
- **Chassis torsional-stiffness target** cannot come from lap-time points (the 24 Oct run picked the softest frame: only the mass was
  priced, and the gain did not survive the tyre box). `stageChassis` now enforces the handling floor `chassisMinRatio` × (Kf+Kr)
  (default 3 → ~1600 N·m/deg on the fresh car); above it, points + mass decide. Same for pickup-tab / steering stiffness: set by the
  compliance-steer budget, not by points (CHANGELOG 25 Oct).
- **Rack travel / lock-to-lock — DECIDED 24 Oct 2026: 1.2 turns (105.5 mm), tag TARGET.** Basis: FSAE practice 0.9–1.5 turns; Smith ch. 3
  (~2 turns / 16:1 the slowest workable, faster is better); hairpin D.11.1.1.d ~22°. The ranked optimizer sizes the steering arm to it.
  Revisit only if the fresh geometry cannot reach the hairpin within it (the run's rules table says).
- **`Suspension Hardpoints.xlsx` is internally inconsistent** — coordinate table vs SolidWorks variable block disagree on
  the front tie-rod Z (outboard 160 vs 270, inboard 160 vs 293 mm). Tie-rod height *is* the bump-steer variable, so settle in CAD first.
- **Replace PLACEHOLDER data with real data** (the main "finish the suite" lever): tyre TTC fit (`fitTireModel`; until then
  `tire_params_prior` + `tyreRobustness` is the workflow — a decision is trusted only when its ranking holds across `tires.unc`),
  aero CFD/tunnel map (the CFD must hit `designAero`'s targets: ClA ~4.6 at L/D ≥3.5, CoP 0.35–0.40 front), CAD mass properties
  (then re-run `optimizeMassLayout` with the real `layoutEnvelope` boxes — the placeholder main hoop at 1350 mm leaves no engine bay),
  ARB hardware, brake system numbers, chassis envelope.
- **Balance target:** understeer gradient K should be +0.5…+1.5 deg/g. The 24 Oct `optimizeSetup` pass on the fresh geometry
  (`reports/design_2026-10-24/setup_fresh.mat`, `setup_sheet_2026-10-24.xlsx`) is accepted and tyre-robust (wins all 19 scenarios,
  +18 pts) but left K ≈ −0.1 deg/g and the front ARB on its registry ceiling (400 N·m/deg, LLTD 0.71). Next: raise the
  `setup.arbFront_NmPerDeg` bound (or add a rear bar), re-run with `stability = 'constrain'`, and check rcMigration (23 mm on both
  axles, tol 2 — loosen to ~10 mm or add the mounts' travel to `jointPolish`).

---

## 13. Roadmap to the "complete simulator suite" (priority 3)

Mapping the mission (§1) to concrete gaps:

**(1) Simulate & visualize** — largely built (QSS + transient, all four events, stability suite, full dashboards,
design report §1–14). Gaps: trustworthy inputs (see §12), and the dashboard/UX polish of goal (4).

**(2) Hold-and-optimize ("inverse" design)** — built: `opts.fixed` across every optimizer, `optimizeCar` running
geometry→setup→dampers→driveline with a robustness gate, the ranked lexicographic corner designer. Gap: finish the
ranked optimizer polish convergence (§11), and widen the fixed-parameter UX in the app.

**(4) Engineering design dashboard (the biggest remaining build).** Today the "UI" is the MATLAB uifigure app and the
Markdown+PNG design report. To reach "an intuitive dashboard that communicates the influence/impact of every decision":
- the sensitivity machinery already exists (`carSensitivity` tornado, `carSweep2D` maps, `carGlobalSensitivity` LHS/Sobol,
  `monteCarloTracks`) — surface it as the dashboard's core "what-moves-what" layer;
- decide the dashboard's delivery medium (richer MATLAB app vs an exported interactive HTML/web dashboard the team can open
  without MATLAB) — this is an open architecture choice worth raising with the team;
- tie every shown metric back to its rule (the `checkRules` discipline) and its driving parameters (the registry).

**Suggested re-entry sequence for the next dev session:**
1. Re-run the full test suite (`runTestsInBackground`); confirm green against the 14/16 Oct modules.
2. Confirm/finish the ranked optimizer two-corner convergence (§11); commit a clean `reports/<timestamp>/` run.
3. Delete `archive/_to_delete/` after confirming no references.
4. Then pick up the highest-value design decision the team is ready for (likely the rack-travel call), or begin the dashboard layer.

---

## 14. Known design findings (reported by the suite, not code errors)

- v6 front steering reaches only ~9° outer steer within 80 mm rack travel (needs ~22°); flagged by `checkRules`.
- v6 bump steer: front toe ≈ −0.15 deg/mm, rear ≈ +0.05 deg/mm (both roll-oversteer); K ≈ −2 deg/g, critical speed ≈ 20 m/s;
  neutral with the toe curves zeroed.
- Trail-braking into a 12 m corner: 35 % yaw-rate overshoot with the rear saturated; braking 2 m late spins the car.
- The tyre model is representative MF 5.2, not measured — fit real data before trusting absolute grip.
- Front side-impact keep-out margin is 0.72 mm against a placeholder chassis envelope.

---

## 15. Keeping this document current

When you finish a work session:
1. Add a dated entry to `docs/CHANGELOG.md` (and the matching `docs/_snippets/` entry in their style).
2. Update `README.md` if a user-facing workflow changed.
3. Update this file's §10 (done), §11 (pending), §12 (decisions) so the next agent starts from truth.
4. If you changed the `car` schema or added a parameter, update `carDefault.m` **and** `carRegistry.m` (and §5/§6 here).
5. Commit to git with a descriptive message (the repo is on `main`); the next agent reads history from there.
