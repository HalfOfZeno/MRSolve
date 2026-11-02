# MR003 — resume point

## LIVE STATUS (3 Nov 2026 01:45 local) - commit b4ccca7
- The QSS lateral limit disagreed with the yaw-moment diagram (QSS ~1.65-1.70 g vs MMM 1.56-1.63 g) and with the 7-DOF on the
  front-weight lever (QSS: more front = faster; MMM + 7-DOF: slower). User chose: calibrate, then re-solve.
  -> lapsim/ayCalibration.m + build_ggv hook (car.sim.ayScale); ARB are surrogate/layout variables (each layout at its own setup).
- Earlier step-1 results (MR003_layout_lean80/90/99, cock0, fh0, stage1c_surface) are QSS-only: SUPERSEDED.
- New sourced constraints: T.1.1 / T.1.2 cockpit templates (rules/cockpitTemplates.m; T.1.1 forces MH half-width 299.7 at the USIS -
  MR002E failed it by 41 mm), F.8.4.3 bulkhead 405 x 335 needs a diagonal, team CAD clouds in chassis/data (CBR600RR engine via the
  mount-sketch transform, Drexler diff, Narrco rack, TTX25 envelope); rack clevis span 289.5 -> tie-rod inner |Y| 144.75 fixed;
  front rocker/damper X limited to the bulkhead bay; TTX25 stays 200 / 57 / 143 (user).
- 3 Nov 02:40: stage1f (ARB as surrogate inputs) FAILED validation (hold-out R2 0.32/0.36/0.74): the MMM trimmed limit has a
  limit-oversteer cliff in the ARB plane (dev_mr003_arbprobe). Fix: lapsim/bestArbMMM.m solves the ARB pair inside every sample /
  every benchmark car (half-plane MMM grid lapsim/mmdOneSided.m, ayCalibration 3rd arg). stage1f_surface.mat is SUPERSEDED.
- RUNNING: job_mr003_stage1h.bat (5-D calibrated surface, ARB inside -> stage1h_surface.mat, ~100 min). NEXT: job_mr003_stage1g.bat
  (now reads stage1h) (layout ->
  MR003_layout.mat + stations), then the 4 solves job_mr003_s2_*.bat, then job_mr003_stage3.bat (calibrated benchmark + 7-DOF + T.1.2 with
  actuation + export).
- If interrupted: re-run whichever of those has no output .mat yet, in that order.

# (history) paused 2 Nov 2026, ~13:20 UTC, power/wifi loss

## State
- **Code: complete and committed** (see `git log -1`). New modules: `chassis/` (frameBaseMR002E, frameBaseMR003REF, frameStations, frameLayoutApply, frameCornerBoxes), `rules/checkFrameRules.m` + `rules/sesTubeCheck.m` (SES/regulation layer), `structure/frameTorsionFE.m` (beam FE, K + tube mass), `aero/aeroConfig.m`, `sweep/responseSurface.m`, `opt/optimizeFrameLayout.m`, `opt/eventPoints.m`, `powertrain/tractionUtil.m`, toe-link capacity in `opt/ranked/evaluateCornerR.m` / `rankedParams.m` (buckling of `car.structure.compliance.linkTube_mm`, SF/K/4130 from `structureDefaults`, Fy from `loadCases` — filled by `carMR003`), `cad/exportFrameVariables.m`, `car/carMR002Eref.m`, `car/carMR003.m`. Tests: `tests/chassis/test_frameMR003.m` (6/6).
- **Assumption audit done (user rule: no hand numbers).** Sources per limit are in the code comments and in `rules/checkFrameRules.m` rows: helmet +5 = team R205 circle; HR pad 38 mm + plate sized for T.2.8.5 900 N; T.1.3.1/T.1.3.2 driver rows; chain >= 120 deg wrap / no sprocket overlap / <= 80 pitches; 15 mm clearance (MR002 CAD iteration); base pickups within 25 mm of the node (F.7.8.2.a); USIS band exactly F.6.4.4.b; half-shaft angle report-only (needs the CV spec); TC/LC utilisation 1.0 in design runs (calibration hook); limiter 14,400 rpm (end of dyno data); cockpit (hip X) and hip Z free.
- **Step 1 (stations/CoM) was RUNNING when paused** — `tests/dev/dev_mr003_stage1c.m` (log `tests/results/mr003_stage1c.log`). If `reports/MR003/MR003_layout.mat` is newer than 13:14 UTC 2 Nov and the log says `LAYOUT SAVED`, step 1 finished; otherwise re-run it.
- Earlier results (`stage1*.mat`, `stage1b.mat`, old `MR003_layout.mat` from 12:58 UTC) used superseded assumptions (TC 0.97, 15,300 rpm, hand bounds). **Do not use them.**
- Step 2 (suspension solves) and step 3 (benchmark/export) have NOT run with the final inputs.

## Resume (in order, Windows, repo root)
1. `tests\dev\job_mr003_stage1c.bat` (≈ 15 min; 6-worker pool). Wait for `LAYOUT SAVED` in `tests\results\mr003_stage1c.log`. Read the station table: FH X, MH base X / lean, bulkhead X (`R.S.bh.x`), hip X/Z (`R.S.driver.hip`), diff X, front %, CG.
2. Launch the four suspension solves in parallel: `job_mr003_s2_front_generic.bat`, `job_mr003_s2_front_car.bat`, `job_mr003_s2_rear_generic.bat`, `job_mr003_s2_rear_car.bat` (≈ 45–60 min). Each writes `reports/MR003/solve_<axle>_<seed>.mat`.
3. `job_mr003_stage3.bat`: picks the best feasible front/rear combination by mean points over none/front/full aero, saves `MR003_geometry.mat`, benchmarks MR001 / MR002 / MR002E / MR003 under identical assumptions, derived-compliance check, toe-link loads, 7-DOF autocross on MR002E vs MR003, frame rules, and exports `MR003_variables.txt`, `MR003_tab_lengths.csv`, `MR003_frame_rules.csv`, `MR003_benchmark.csv`, `MR003_mass_table.csv`.
4. Gate: MR003 must beat or tie (≤ 0.03 % of a lap ≈ 20 ms autocross) every earlier car in all three aero configs; tabs 8–25 mm all pass; frame rules all pass.
5. User then generates a STEP wireframe of the hoops/bulkhead from SolidWorks to verify the stations before the rest of the skeleton.

## Open decisions for the user
- Half-shaft plan-angle limit: needs the CV joint part number / rated articulation.
- Wheelbase: held at 1550 (earlier SimSuite output); the free-wheelbase run is reported in `stage1c.mat` (`RA`).
- Frame K absolute: pickup-loaded FE 1185–1250 N·m/deg vs the old hoop-node 2302; the suite uses ratios on 2302 until the SolidWorks torsion study.
