# VERIFY: what was checked here, and what must run in MATLAB

## A. Already checked (Octave 8.4 + Python, this session)
MATLAB was not available. The staged MATLAB code was run under GNU Octave 8.4 on the real repo (`carDefault`, `build_vehicle`, `transientBuildModel`, the 7-DOF), with harness-only shims for Octave gaps: `table`/`struct2table`/`cell2table`, `round(x,n)`, `sum`/`mean 'omitnan'`, `max`/`min 'all'`, `readmatrix`, `datetime`, `structHash` (no Java), `contains`, `coder.target`, and `verify*` stand-ins for matlab.unittest. None of these shims is staged. The maths was first prototyped in Python (`proto/*.py`).

| Test file | Octave result |
|---|---|
| `tests/powertrain/test_lsd.m` | 11 / 11 pass |
| `tests/powertrain/test_traction_control.m` | 5 / 5 pass |
| `tests/tires/test_tire_physical.m` | 7 / 7 pass |
| `tests/road/test_road_psd.m` | 7 / 7 pass (timings in section D) |

Key numbers (carDefault), all reproduced in Octave:
- **Gadola torque bias.** TB 2.448 on power (paper: 2.45) and 6.338 off power (paper: 6.34).
- **QSS diff at 8 m/s (lateral limit, a_y):** open 1.526 g (identical to the legacy QSS), clutch-pack 1.497 g, spool 1.073 g.
- **QSS corner exit at 12 m/s and half the lateral limit (a_x):** open 0.81 g, clutch-pack 0.98 g, spool 1.05 g.
- **7-DOF steady turn.** The preload moves torque to the inner wheel (understeer). The inner-to-outer force difference is 185 N, equal to the QSS formula.
- **75 m acceleration, 7-DOF.**

  | Case | Time | Peak driven slip |
  |---|---|---|
  | existing driver limiter | 3.900 s | 0.15 |
  | flat out, no TC | 3.912 s | 0.93 |
  | TC + LC | 3.954 s | 0.42 |
  | TC with an ideal ECU (no delay) | 3.907 s | 0.29 |

- **Tyre physical ensemble.** 41 members; the refit reproduces the sampled physical values within 2.7e-6; every member passes `tireModelChecks`.
- **Road.** Both tracks carry the target PSD exactly. The co-spectrum ratio equals the specified coherence exactly. The analytic quarter car matches Python to 4 digits. The 36-state RMS(Fz,dyn/Fz,stat) is [0.176 0.167 0.110 0.106] against the quarter cars' [0.170 0.171 0.119 0.119].

## B. Must run in MATLAB (in this order)
1. **Copy the staged files** over the repo (same relative paths; `patches/*.diff` show every change to existing files). Add `'powertrain', 'road'` to the default subset in `tests/run_all_tests.m`.
2. **New tests under matlab.unittest:**
   `run_all_tests({'test_lsd', 'test_traction_control', 'test_tire_physical', 'test_road_psd'}, 'features')`.
   Under Octave they ran through a converter, so in MATLAB check that `functiontests(localfunctions)`, `verifyWarningFree` and `verifyNotEmpty` behave as expected.
3. **MEX rebuild (required: `transientDerivs`, `tireForces` and the model struct all changed).** Run `transientCompile` for the 28-state car and again with `car.transient.unsprungDof = true` (36 states). Then confirm `transientMexOk(M)` is true for: (a) a flat road, (b) a `roadPSD` road (variable-length tables: `transientCompile` now declares `roadZL/ZR/SL/SR` as `coder.typeof(0, [1 Inf], [0 1])`; if Coder rejects the struct-field edit, fall back to a fixed 8193-point table, where every road has N = 8192), and (c) each `diff_type`. Codegen points to watch:
   - `pressureTerms` in `tireForces.m`: field-by-field `isfield` checks, no dynamic field names.
   - `mod` in the road lookup.
   - The new M fields are all double scalars or rows.
   - `transientStep_mex` must match `transientStep` within 1e-6 (`test_transient.m` already checks this).
4. **Regression of the existing suite.** Run `run_all_tests()`, then compare `tests/baseline` (`runBaselineScore`). Expected changes:
   - **7-DOF with `diff_type 'lsd'`.** The tanh law is replaced by stick/slip with the same TBR magnitude. Lock is now real (no chatter, no 0.5 rad/s smear), so transient lap times, yaw-moment diagrams and `stabilitySuite` can shift slightly. Re-baseline these if `test_transient*` uses tight tolerances.
   - **`diff_type 'locked'`** is now a true spool; it was lockFrac 0.98 before.
   - **The QSS with `'open'/'locked'/'lsd'` is unchanged** (capacity model path, byte-identical maths). The exception is a car that HAS `car.powertrain.control` with TC on: `tractionUtil` now defaults to `model 'physics'` (e.g. `tests/chassis/test_frameMR003.m` sets `tc = true`). Set `model = 'constant'` to restore the old numbers.
   - **`tireForces` without pressure fields** is identical to before (tested).
5. **Speed.** Time `build_ggv` with `diff_type = 'clutchpack'` (kinematic diff in every `accelOK` bisection) against `'lsd'`. In Octave, `solve_ay_limit` took ~6 s for 5 speeds. If MATLAB is over 2x slower than the legacy model, cut `nG` in `lsdQssAxle` from 161 to 81 (the capacity changed by under 0.2 % in the prototype) or cache `lsdSlipShape` per tyre.
6. **Physics checks in MATLAB on the MR001 car** (not only carDefault):
   - **(a)** Run `yawMomentDiagram` / `stabilitySuite` with open, clutch-pack (30/80/45-60 deg, 0/35/150 N m) and spool. The preload must move the yaw-moment diagram towards understeer at low a_y, and the drive ramp must add exit traction. Check the stability gate stays satisfied for the optimiser's corners.
   - **(b)** Run `transientLapSim` on the autocross track with clutch-pack and confirm the QSS diff yaw moment `d.diffMz_Nm` matches the 7-DOF `TlsdTransfer · t/R` in sign and magnitude at corner exit.
   - **(c)** Compare `maneuverLaunch` with TC on/off against the QSS 75 m with `tractionUtil` 'physics'. The QSS u ≈ 0.74-0.81 while the launch clutch slips may be pessimistic. Calibrate `ecuDelay_s` / `wheelSpeedFilter_s` so the QSS 75 m matches the 7-DOF, then both against logs.
   - **(d)** Run `maneuverRoughRoad` at 10/15/20/25 m/s and with a 25 mm kerb on one side. `liftFraction` should be > 0 only with the kerb, matching `kerbStrikeLoads`.
7. **Tyre box in the robustness sweep.**
   `tyreRobustness({'A', carA; 'B', carB}, struct('mode', 'physical', 'nLHS', 16))`.
   Check the tornado ranks muY / loadSensY / camber first for the QSS events. Then sweep `pressure_kPa` 69:7:97 and pick the pressure whose WORST-case points are best (ppy1 in [-2, 1] dominates; if it decides the ranking, run the two-pressure skidpad test before trusting it).
8. **Optimiser wiring** (DESIGN.md §5 snippets). Add the LSD ramps, preload, TC slip target and tyre pressure to `opt/designVariables.m` and `car/carRegistry.m`. Then run `optimizeSetup` with those variables and the stability gate, and snap the ramps to the sets Drexler can supply.
9. **Switch the default.** Set `dl.diff_type = 'clutchpack'` in `driveline_params_default.m` once 1-8 pass, re-run the baseline and record the new reference.

## C. Data that replaces the assumptions (priority order: longest levers first)
1. **Tyre** (largest lever: μ, load sensitivity, pressure). Collect:
   - a constant-radius skidpad at two hot pressures (ppy3, μ_y), with steering-angle sweeps (C_α, α_pk);
   - a straight-line traction ramp with wheel speeds (κ_pk, C_κ);
   - a step-steer (σ_y).

   Fit them with `fitTireModel`, then shrink `tirePhysicalBox` rows to the measured spread.
2. **Drexler.** Get the ramp-angle sets on offer, the plate stack (n, radii, so the geometry replaces `rampGain` 0.42), and a measured breakaway torque per preload stack (designjudges §6.4).
3. **MaxxECU.** Get the TC loop rate, cut-pattern resolution, wheel-speed trigger tooth count and filter, and the ignition-cut latency from a logged step. Then fit `ecuPeriod_s`, `ecuDelay_s`, `wheelSpeedFilter_s` and `cutLevels`, and use logged launches to validate `maneuverLaunch`.
4. **Road.** Use damper pots plus wheel accelerometers on the competition surface, then an inverse quarter car (`quarterCarRoadHolding`), to give Φ₀ and w in place of the class-A assumption.

## D. Octave run of `tests/road/test_road_psd.m`
7 / 7 pass:

| Test | Time |
|---|---|
| testPsdIntegralMatchesTargetRms | 0.1 s |
| testCoherence | 0.1 s |
| testKerbOnOneSide | 0.1 s |
| testQuarterCarAgainstTimeDomain (ode45, within 10 %) | 459 s in Octave |
| testGripFactor | 0.0 s |
| testTransientReadsRoadWithWheelbaseDelay | 17.7 s |
| testRoughRoadSevenDof (within 25 % of the quarter cars) | 93.9 s |

All four new test files therefore pass under Octave: **30 / 30**. In MATLAB, re-run them under matlab.unittest (B.2) and with the rebuilt MEX (B.3).
