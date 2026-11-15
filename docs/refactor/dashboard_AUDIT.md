# MRSolve dashboard and visualization audit

Snapshot: `/home/claude/src2` (no `.mat` files in the snapshot; the 2026-11-07 test log is `tests/baseline/baseline_tests.txt`).
Scope: `app/FSAE_SimSuite.m` (renamed `app/MRSolveLegacyApp.m` on 15 Nov 2026) (2628 lines), `viz/` (13), `viz/app/` (37), `viz/cad/` (5), `tests/app/*`, `tests/viz/*`.
MATLAB was not run. Every finding comes from reading the code and the stored test log. Line numbers are `file:line`.

Plan rule under test: **"V Visualize: reads run records only; never scores or solves"** (plan v2, stage V).

---

## 0. Summary of the main findings

| # | Finding | Evidence | Consequence |
|---|---|---|---|
| F1 | The app is a solver front end, not a viewer. 11 of its 13 pages call solvers on a button press. Several redraws also solve: moving a slider runs `solveCornerPose`, and opening the Aero or Powertrain page runs `carDerive` or `build_vehicle`. | §1 table, column "computes" | This breaks rule V. It also makes pages slow, and two people looking at "the same car" can see different numbers. |
| F2 | **Five FSAE scorer sites** feed the dashboard, not the three listed in the plan audit. They are `points_*` via `runEvent`/`runAllEvents` (Lap Sim page, Sweeps "Points", `designReport`), inline `time_score_linear` copies in `monteCarloTracks` and `marginalReturns` (Track > Monte Carlo, and any marginal-returns view), `time_score_*` in `optimizeSetup`, and `points_*` in `rankingStudy` (Optimizer > Ranking study). The app's Design page and `vizFsPoints` are the only FS 2027 consumers. | §3 | Every "points" number on the Lap Sim, Sweeps, Track MC and Optimizer pages uses FSAE D.9–D.13 laws and maxima (675 max in `vizPointsBar`). |
| F3 | The Design page depends on sprint folders and filename conventions. It scans `reports/*/` for `<NAME>_layout.mat` holding `S, B, car`, picks the alphabetically last one, then reads up to 12 sidecar files, a frozen `stage1j.mat` and `car<NAME>()` by `feval`. | §4 | This is the cause of the `testDesignPage` failure (§5). The page breaks when a sprint folder is added or archived, which the plan schedules (D8). |
| F4 | The app writes into `reports/` from six places, for example `ranking.mat`, which `rankedTargets` then reads, and `<NAME>_frame_app.mat`. | §4 | Hidden coupling: pressing a dashboard button changes later solver behaviour. |
| F5 | `test_app_smoke` has never run in the background suite. Its desktop assumption filters it out, so only the Design page has app coverage. | §5 | Removing the FSAE scorers will break the Lap Sim page with no test noticing. |
| F6 | Valuable viz functions have no app caller. `animate_lap`, `animateSweep`, `animateCarSweep`, the whole posed-CAD stack (`animateEvent`, `cadViewer`, `cadKinematicSweep`), `vizMarginalReturns`, and the triangulation check `frameViewTriangulation` (no viz). Library features with no page include `marginalReturns*`, `tyreRobustness`, `designAero`, `aeroPlatformReport`, `optimizeMassLayout`, `optimalDrivingReport`, `fsScoreCar`, `transientGate` and `optimizeEverything`. | §6 | The goal "use every feature in a meaningful way" is not met. The user's top asks (marginal returns, Monte Carlo, tornado in points, CAD through events, IC/roll axis) have engines but no page, or no viz at all (IC/RC/roll axis). |
| F7 | No viz draws instant centres, the roll axis or side-view anti lines. `computeRollCenterFV` / `computeAntiGeometry` build them but return only heights and percentages. | §6.3 | Explicit user goal; also needed for the plan's "Kinematics" SolidWorks sketch export. |
| F8 | Plotting code is duplicated. There are 8 copies of `noData`, 3 of `ternary`, 3 frame-segment renderers, 3 corner renderers, 2 palettes, 2 points-bar charts, 4 inline plots in the app, and two `.m` helpers copied from `tests/dev/dev_mr004_stage3.m`. | §7 | |
| F9 | Event maxima are not one constant. `fsScore2027` and `vizFsPoints` use FS 2027 Table 1 (50/50/100/250/75). `data/scoring/FSAA26_CV_Pmax.csv` records that FS Alpe Adria 2026 CV redistributed the DV points (skidpad 75, accel 75, endurance 325, efficiency 100). | `scoring/fsScore2027.m:13`, `viz/app/vizFsPoints.m:28`, `data/scoring/FSAA26_CV_Pmax.csv:5-9` | Not a code bug, but an open decision. Points reported "for FSAA" differ from Table 1, and the optimiser's event weights depend on which set is used (endurance weight 325 vs 250). |

---

## 1. App pages and tabs (`app/FSAE_SimSuite.m`)

Navigation: `pageNames` at `:85` lists 13 pages. Constructor `:53-61` launches on `carDefault()` (`:55`), the v6 regression fixture the plan restricts to tests. "Computes" = calls a solver, scorer or model on user action or redraw.

| Page / tab | Shows | Computes itself (rule V violations) | Scorer | Reads / writes files | Status |
|---|---|---|---|---|---|
| **Vehicle** `:273-415` | Registry parameter table (edit), derived kinematics table `:312-342`, hardpoint presets `:280,367-378` | `carDerive` (Solve kinematics `:410-415`; `ensureDerived` `:262-270` from every page) | – | Save/Load `car.mat` via dialogs `:386-399` | Edits the car in memory, which belongs in the spec. Presets are v6 / "Placeholder 2026-09" (`car/presets/hardpointPresets.m:4`), dead under MR002F. Derived table cites FSAE `V.3.1.1` `:327`. |
| **Mass** `:131-214` | Component table (edit), summary, `vizMassLayout` | `massProperties` `:157` on each edit | – | Export CSV `:209` | Live editor. Header text says "Y left" `:139` (axis convention still disputed in the plan). |
| Suspension > Corner (3-D) `:432-438,588-599` | One corner at a bump / rack slider pose | `vizCornerScene` → `solveCornerPose`/`solveBellcrank` on every slider move; `computeCamberToe` `:593` | – | – | Useful, but should replay stored poses. |
| Suspension > Whole car `:440-447,601-607` | Car at ay (roll + steer) | `vizCarScene` → `runLateralGSweep` | – | – | Same. |
| Suspension > Kinematics vs travel `:449-450,579` | `vizKinematicsDashboard` 2×4 tiles with target bands | `kinematicTargets` inside the viz (`vizKinematicsDashboard.m:14`): bands are hard-coded, not sourced from spec | – | – | Keep; bands must come from `spec.cornerObjective`. |
| Suspension > Packaging `:452-454,580-584` | `vizClearanceHeatmap` F/R | – (uses `car.derived.packaging*`) | – | – | Keep. Link-to-link and halfshaft clearance (the r77/r78 clashes) are not shown anywhere. |
| Suspension > Render `:456-465,496-503` | `vizRenderDesign` shaded render | – | – | Export → `reports/render_<date>/` `:566-571` | Keep (Export page). |
| Suspension > Steering `:467-471,505-514` | `vizSteerSweep` + `steeringSystem` lines / rule table | `computeAckermannSweep` (`vizSteerSweep.m:20`), `steeringSystem` `:508` | – | – | Hairpin line cites FSAE `D.11.1.1.d` (`vizSteerSweep.m:28`). |
| Suspension > Loads `:473-487,516-544` | Tube schedule, member forces, pickups, load cases | `suspensionStructure` `:529` | – | – | Superseded by 7b Loads + sizing. |
| Suspension toolbar `:421-429` | Export CAD xlsx `:2289`, Import CAD `:2300`, Drawings `:546`, Setup sheet `:557`, Export PNGs `:2277` | `exportDrawings`, `setupSheet`, `hardpointsFromXlsx` (mutates car) | – | Writes `reports/drawings_<date>/` `:547`, `reports/setup_<date>.xlsx` (`report/setupSheet.m:18`) | Belongs to stage X (Export). Import belongs to the round-trip diff. |
| **Tires** `:610-618` | Registry 'Tires' table (edit) + `vizTires` | `tireForces`/`tire_peak_forces` in the viz (`vizTires.m:45,53`) | – | – | Model curves are cheap, but they evaluate the model. Precompute in stage 1 (spec view). |
| **Powertrain** `:621-641` | Registry tables, `vizPowertrain`, `drivelineSpec` text | `build_vehicle` `:633`, `wheel_force_at_speed`/`aero_forces` (`vizPowertrain.m:31,33`), `drivelineSpec` `:638` | – | – | Same. |
| **Aero** `:644-667` | Registry table, `vizAeroBalance` | `carDerive` + `build_vehicle` + `aero_converged` inside the viz (`vizAeroBalance.m:12,16,17`) | – | – | Buttons replace `car.aero.map` with an example map `:662-667`: a PLACEHOLDER shape loaded into the car. |
| Track > Layout `:686-688,723-753` | Track map + curvature | `tracks_fsae`, `build_ggv` + `generateRuleTrack` `:735-736`, `import_gps_track` | – | GPS file dialog | Tooltips and avg-speed bands are FSAE `D.11.1.1 / D.12.2.2`, "40-48 / 48-57 km/h" `:676,741`. FS 2027 has no speed envelope (`rules/checkRules.m:11`). Inline curvature plot `:748-749`. |
| Track > Monte Carlo `:690-721` | `vizMonteCarlo` 4 tiles | `monteCarloTracks` `:713` | **FSAE** linear laws inline (`sweep/monteCarloTracks.m:83-84`); tile title "D.11.4 / D.12.13 points" (`vizMonteCarlo.m:52`) | – | Port to stage E with `fsScoreCar` per course. |
| **Lap Sim** `:759-895` | Results table (time, top/avg speed, "Corrected", "Score"), points bar, track map, telemetry, G-G + GGV, balance, transient, wheel hop | `runAllEvents`/`runEvent` `:816-837` (QSS or 7-DOF), `ensureDerived` `:818` | **FSAE** `points_*` (`lapsim/runEvent.m:134-143`), `fsae_total_score` (`lapsim/runAllEvents.m:38`), FSAE efficiency `.eff.Score` `:850`; `vizPointsBar` hard-codes FSAE maxima 100/75/125/275/100 (`vizPointsBar.m:7`); bench tooltip cites FSAE D.9.4/D.10.4/D.11.4/D.12.13 `:768` | Manual Tmin fields `:769-772` | Named for removal in plan v2 ("app Lap Sim page call fsScoreCar"). Uses illustrative `tracks_fsae` layouts, not the ctx ensemble. |
| **Stability** `:898-1009` | Summary table + findings, MMM (`vizYawMomentDiagram`), step / slalom / trail (`vizManeuver`) | `stabilitySuite` `:953` | – | – | Engine is good; port to Setup/E outputs. FSAE cites in tooltips `:905,907`. |
| **Sweeps** `:1012-1144` | OFAT tornado, 2-D map, LHS/Sobol bars | `carSensitivity` `:1098`, `carSweep2D` `:1104`, `carGlobalSensitivity` `:1109` | "Points" metric = `sweepMetric` → `runAllEvents` (**FSAE**, `sweep/sweepMetric.m:36-40`); OFAT blocks Points, so the tornado is in **seconds** only `:1057-1059` | Export CSV `:1135` | The tornado is in seconds, not points. Decision impact needs ∂P/∂x. |
| **Optimizer** `:1147-1480` | 7 modes: corner (pso / pso+patternsearch / ranked), setup, dampers, driveline, whole car, ranking study, design report; tables + inline plots | `optimizeCorner` `:1431`, `optimizeSetup` `:1438`, `tuneDampers` `:1444`, `optimizeDriveline` `:1450`, `rankingStudy` `:1457`, `optimizeCar` `:1462`, `designReport` `:1470`; `computeCornerDesignTargets` `:1429` | **FSAE** in `optimizeSetup` (`opt/optimizeSetup.m:156-159`), `rankingStudy` (`opt/rankingStudy.m:142-144`), `optimizeCar`/`designReport` (`runAllEvents`) | Ranking writes **`reports/ranking/ranking.mat`** `:1456`, which `rankedTargets` reads; `designReport` writes `reports/<timestamp>/` | Becomes the job queue (Runs page). Inline plots `:1342-1348`, `:1369-1373`, `:1387-1391`. FSAE cites `:1274,1282`. "Apply to car" `:1472-1480` mutates the car with no lineage record. |
| **Design** `:1491-2225` (7 sub-tabs) | Points, Frame rules, Weldability, Frame members, Packaging, Unsprung, CAD export (MR003/MR004/MR005 pipeline) | `fsScore2027`/`fsEfficiency2027` `:1795-1798` (**scores in the app**); `checkFrameRules` `:1832`; `weldabilityCheck` `:1860`; `frameTorsionFE` `:1904`; `optimizeFrameMembers` `:2070`; `kerbStrikeLoads` `:2034`; `frameFatigueSpectrum` `:2068`; `frameMacroModel` `:2065`; `exportFrameVariables` `:2064,2201`; `packagingEnvelopes` `:2109`; `unsprungModel`/`applyUnsprungModel` `:2126,2143` | FS 2027 `fsScore2027` on **frozen** `stage1j.mat` Tmin/T3 | See §4 (12 file conventions) | Dead under plan v2 (MR003-5 chain archived, D8). Uses `frameTorsionFE`, but the plan names `frameFE` as the one FE model. Its "viz pending" machinery `:1744-1755` and `exist(...)` guards `:1934,2025,2039-2041,2120-2124,2139-2140` are dead: every guarded function now exists (`opt/optimizeFrameMembers.m`, `mass/unsprungModel.m`, `mass/applyUnsprungModel.m`, `structure/kerbStrikeLoads.m`). |
| **Rules** `:2228-2275` | `checkRules` table, exports | `checkRules` `:2255` (calls `carDerive`) | – | CSV / TXT exports | Label says "Formula SAE Rules 2027 V1.0" `:2236`, but the default ruleset is FS2027 (`rules/checkRules.m:4,44`). Header comment `:21` is also stale. |
| Banner / status `:220-237` | Stale kinematics / lap flags | – | – | – | Concept survives: "run is older than spec" banner. |

App-level helpers that duplicate library or dev code: `applyKerbFactors` `:2536` (copy of dev `withKerbFactors`), `appendFrameSkuVariables` `:2547-2581` and `appendEnvelopeVariables` `:2583-2597` ("exactly as tests/dev/dev_mr004_stage3.m appendCadVariables"). The plan folds these into `writeFrameCSV`. `hotspotTable` `:2468` re-derives the pipeline's `_FEA_hotspots.csv`.

---

## 2. Viz functions

"Computes" = calls a solver, model or scorer. "Callers" = non-comment callers outside the file (grep, archive excluded).

### 2.1 `viz/app/` (37, the "dashboard axes")

| Function | Shows | Computes | App caller | Other callers | Verdict for the new layer |
|---|---|---|---|---|---|
| vizAeroBalance | Downforce/drag vs V at converged ride heights + ClA map | **carDerive, build_vehicle, aero_forces, aero_converged** (`:12,16,17`) | Aero `:657` | designReport, test_aeroMap | Refactor: input = stored aero view (curves per config). Aero page. |
| vizBalance | Balance indicator vs V from GGV | – | Lap Sim `:865` | – | Reuse (reads stored GGV). Setup page. |
| vizBand | Shaded target band helper | – | – | 3 viz | Keep (helper). |
| vizCarScene | Whole car rolled + steered at ay | **runLateralGSweep** (`:9`) | Suspension `:603` | – | Refactor to stored roll poses. Corners page. |
| vizClearanceHeatmap | Link-to-tyre clearance steer × bump | – | Suspension `:582-583` | computePackagingClearance (comment) | Reuse. Corners page; extend to link-to-link / halfshaft from `linkClearanceR`. |
| vizColors | Semantic colours | – | many | 30+ | Keep; merge `vizPalette` into it. |
| vizCornerScene | One corner at (theta, rack) | **solveCornerPose, solveBellcrank** (`:9,13`) | Suspension `:591` | – | Refactor: interpolate stored pose grid. Corners page. |
| vizFrameMembers | Frame members coloured by SKU / class / utilisation / fatigue / energy | – | Design `:1932,1937` | test_viz_mr004, optimizeFrameMembers (comment) | Reuse. Structure page. Legend says "FSAE rule class (F.3.2)" (`:78`); relabel FS T 3.x. |
| vizFrameSkus | Cut length per SKU, stock to buy, mass vs baseline | – | Design `:1932` | test_viz_mr004 | Reuse. Structure page; also feeds the static app CCBOM. |
| vizFsPoints | FS 2027 points stacked (Pmin / performance / above Pmax) + efficiency | Re-implements capping and Pmin (`:28,43-44`) with hard-coded Table 1 maxima | Design `:1808` | test_viz_mr004 | Refactor: input = `fsScoreCar` S (`pointsCapped`, `pointsUncapped`, `Pmax`, `stretch`, σ). Lap & events page. |
| vizGGOnEnvelope | Lap G-G over GGV slices | – | Lap Sim `:863` | designReport | Reuse. Lap & events. |
| vizGGVSurface | GGV surface | – | Lap Sim `:864` | – | Reuse. Lap & events. |
| vizGlobalSensitivity | SRC / Sobol bars | – | Sweeps `:1081` | – | Reuse. Robustness. |
| vizKinematicsDashboard | 2×4 kinematics vs travel with bands | `kinematicTargets` (`:14`): bands not from spec | Suspension `:579`, Optimizer `:1310` | designReport, test_viz_ranked | Reuse; pass bands from spec. Corners page. |
| vizManeuver | Step / slalom / trail traces | – | Stability `:998-1008` | designReport | Reuse. Setup page (transient checks). |
| vizMarginalReturns | Metric vs value, knee, plateau, course band, grip lo/hi | – | **none** | test_marginal_returns only | **Unused, valuable.** Robustness page. |
| vizMassLayout | Side / top component masses + CG | **massProperties** (`:9`) | Mass `:171` | designReport, test_massModel | Refactor: input = stored mass-properties table. Mass & layout. |
| vizMonteCarlo | MC over courses: time, feature share, delta, **points** | – (draws FSAE points from monteCarloTracks) | Track `:717` | test_ruleTracks | Reuse after the points source changes to fsScoreCar; title `:52` cites FSAE. Robustness + Lap & events. |
| vizPackaging | Frame + part point clouds + envelopes 3-D | **frameTorsionFE** (`:33`) + `partGeometry` file loads (`:43`, `chassis/data/`) | Design `:2105` | test_viz_mr004 | Refactor: input = stored frame topology + decimated part clouds. Mass & layout. |
| vizPointsBar | Event points (FSAE maxima) or times | – (FSAE maxima `:7`) | Lap Sim `:852` | – | **Retire** (replaced by vizFsPoints). |
| vizPowertrain | Engine curves, thrust per gear | **wheel_force_at_speed, aero_forces** (`:31,33`) | Powertrain `:633` | – | Refactor to stored curves. Car page (powertrain tab). |
| vizRanking | Points at stake per geometry quantity | `load(file)` when given a path (`:14`) | Optimizer `:1324` | designReport, rankingStudy, test | Legacy (ranking replaced by sensitivity-weighted objective). Keep for legacy runs only. |
| vizRenderDesign | Shaded suspension render | – (carHardpoints) | Suspension `:499` | vizRenderViews, test | Reuse. Corners + Export. |
| vizRenderViews | 4 PNG views | writes files | Suspension `:568` | designReport, test | Reuse in stage X. |
| vizRuleMargins | Frame-rule slack bars | `parseLimit` (text parsing only) | Design `:1851` | test_viz_mr004 | Reuse. Structure page. |
| vizStages | Ranked optimizer stage convergence | – | Optimizer `:1308` | designReport, test | Legacy mode only; add a seed-spread / multistart view for the simultaneous solve. |
| vizSteerSweep | Inner/outer steer vs rack, Ackermann | **computeAckermannSweep** (`:20`), kinematicTargets (`:21`) | Suspension `:507` | designReport, test | Refactor to stored Ackermann sweep. Corners page. |
| vizSweepMap | 2-D contour + best cell | – | Sweeps `:1073` | – | Reuse for plateau maps. Robustness. |
| vizTelemetryStack | Distance telemetry stack | – | Lap Sim `:862` | – | Reuse. Lap & events. |
| vizTires | Tyre curves | **tireForces, tire_peak_forces** (`:45,53`) | Tires `:617` | – | Refactor to stored curves (+ tyre-box band). Car page (tyre tab). |
| vizTornado | OFAT tornado (seconds) | – | Sweeps `:1064` | designReport | Reuse with a points axis. Robustness. |
| vizTrackMap | Track map coloured by telemetry | – | Track `:747`, Lap Sim `:894` | designReport | Reuse. Lap & events. |
| vizTransientTraces | 7-DOF lap traces | – | Lap Sim `:868` | – | Reuse. Lap & events. |
| vizUnsprung | Unsprung mass by component | – | Design `:2132` | test_viz_mr004 | Reuse. Mass & layout. |
| vizWeldFlags | Weldability flags on frame | **frameTorsionFE** (`:32`) | Design `:1877` | test_viz_mr004 | Refactor: input = stored topology. Structure. |
| vizWheelHop | Fz and unsprung heave traces | – | Lap Sim `:875` | transientLapSim (comment), test | Reuse. Setup / Lap & events. |
| vizYawMomentDiagram | Milliken moment diagram | – (draws `yawMomentDiagram` output) | Stability `:993` | designReport | Reuse. Setup page. |

### 2.2 `viz/` (13)

| Function | Shows | Computes | Callers | Verdict |
|---|---|---|---|---|
| animate_lap | MP4 of a lap: track heat map, car icon, speed trace, live G-G, HUD | – (pure over `track`, `res`) | **none** | **Unused, valuable.** Lap & events "Export video" from stored telemetry. Its G-G / speed drawing duplicates vizGGOnEnvelope / vizTelemetryStack. |
| animateSweep | GIF of one corner through bump/droop | – (pure over a sweep) | **none** (only mentioned in comments) | **Unused, valuable.** Corners page "Export GIF" from the stored heave sweep. |
| animateCarSweep | GIF of the car rolling through an ay sweep | **runLateralGSweep** (`:25`) | **none** | **Unused, valuable.** Refactor to stored roll poses. Corners page. |
| computeSweepBounds | Fixed axis box over a sweep | – | animate* | Keep. |
| drawChassisEnvelope | PLACEHOLDER SIS box | – | plot*Assembly3D, test | Replace input with spec envelopes. |
| drawComponentLegend, drawCornerLinkage, drawGroundPlane, drawSphereMarker, drawTireCylinder | Renderer parts | – | plotAssembly3D / plotCarAssembly3D | Keep as the one linkage renderer. |
| plotAssembly3D / plotCarAssembly3D | One corner / whole car at solved poses | – | vizCornerScene, vizCarScene, tests | Keep. |
| vizPalette | Second palette (bg / text / materials) | – | viz/, viz/cad | Merge into vizColors (one theme). |

### 2.3 `viz/cad/` (5): posed-CAD viewer ("the CAD model through dynamic events")

| Function | Shows | Computes | Callers | Verdict |
|---|---|---|---|---|
| animateEvent | Posed CAD car through step steer / slalom / trail-brake / skidpad / lap, friction-circle bars, first tyre at limit, insight lines, limits table | **carDerive** (`:42`), **maneuverStepSteer/Slalom/TrailBrake** (`:56,59,62`), **generateRuleTrack + transientLapSim** (`:69-70`), **build_vehicle/build_ggv** (`:198`), **maneuverSim** (`:209`). It already has a replay mode for a result struct (`:47-49`). | tests only | **Unused, highest value** (user goal "CAD model through dynamic events explaining grip limits"). Use replay mode only, on stored 7-DOF logs from stage E. Skidpad radius cites FSAE D.10 (`:65`). |
| cadViewer | Scene build + `update(state)` | `poseCar` per frame | animateEvent, cadKinematicSweep, tests | Keep; feed it pose tables. |
| poseCar | Rigid transforms of CAD bodies for a state | **solveCornerPose, solveBellcrank** (`:36,42,99,113`), computeCamberToe | cadViewer, cadModel | Refactor: interpolate stored pose grid (heave × steer) instead of solving per frame. |
| cadModel | STL parts or placeholders | **carDerive** (`:66`), **solveCornerPose** (`:84,94`); STL from `cad/models/` (`:59`) | cadViewer, tests | Static asset load is acceptable (manifest the STLs); move the poses out. |
| cadKinematicSweep | CAD corner through heave/steer with camber / toe / RC labels | **carDerive** (`:24`) | tests only | **Unused, valuable.** Corners page, replaying stored poses. |

`rules/frameViewTriangulation.m` (FS T 1.1.11 / T 3.11.5 node triangulation) has library callers (`structure/frameMacroModel.m`, `opt/optimizeFrameMembers.m`) but no viz. Plan v2 says "frameViewTriangulation → viz/". **It is a rules check, so keep it in `rules/`** and add `vizTriangulation` for the Structure page (flag for the main session: plan text conflicts with the code's role).

---

## 3. Scorer use by the dashboard (FSAE scoring is being removed)

| Site | Laws | Feeds | file:line |
|---|---|---|---|
| `runEvent` → `points_acceleration/skidpad/autocross/endurance` | FSAE D.9–D.12, clamped | Lap Sim results table `.pts.Score`, `.pts.T_corrected` | `lapsim/runEvent.m:134-143`; app `:845-856` |
| `runAllEvents` → `fsae_total_score`, `.scores`, `summary.points_available` | FSAE D.9–D.13 | Lap Sim, `vizPointsBar`, `designReport`, `optimizeCar`, `sweepMetric('Points')`, `tyreRobustness`, `pointsContext`, `optimizeEverything` final check | `lapsim/runAllEvents.m:34-43`; `opt/optimizeCar.m:239`; `opt/optimizeEverything.m:239`; `sweep/sweepMetric.m:32-40`; `sweep/tyreRobustness.m:32`; `report/designReport.m:107` |
| `endurance.eff.Score` (`efficiency_model`) | FSAE efficiency | Lap Sim efficiency row | app `:850` |
| `vizPointsBar` | FSAE maxima 100/75/125/275/100 hard-coded | Lap Sim | `viz/app/vizPointsBar.m:7` |
| `monteCarloTracks` inline `time_score_linear(…,118.5,6.5)`, `(…,250,25)+25` | FSAE D.11.4 / D.12.13 (a copy **not** in the plan's three-scorer table) | Track > Monte Carlo, `vizMonteCarlo` tile 4 | `sweep/monteCarloTracks.m:78-85` |
| `marginalReturns` inline `time_score_linear` | FSAE (copy) | any marginal-returns view (none in app yet) | `sweep/marginalReturns.m:204-205` |
| `optimizeSetup` `time_score_linear/quadratic` | FSAE D.9.4–D.12.13 (copy) | Optimizer > Setup / Whole car | `opt/optimizeSetup.m:156-159` |
| `rankingStudy` → `points_*` | FSAE | Optimizer > Ranking study, `vizRanking`, `ranking.mat` → `rankedTargets` | `opt/rankingStudy.m:142-144` |
| `robustPoints` local laws (via `eventPoints`, stages) | FSAE copy | `optimizeEverything` (no app page) | `opt/private/robustPoints.m` |
| `fsScore2027` / `fsEfficiency2027` | FS 2027 D 9.1.1 / D 9.4 | Design > Points (app scores in-page), `vizFsPoints` | app `:1795-1798` |
| `fsScoreCar` | FS 2027, capped and uncapped, stretch | **no dashboard consumer** | `scoring/fsScoreCar.m` |

Every row above except `fsScoreCar` must stop feeding the dashboard. The new layer reads `fsScoreCar`'s `S` from the run record (stage 8) and `E`-stage per-course results scored by `fsScoreCar`.

---

## 4. Hidden file loads and conventions

| Where | Path / convention | Read / write | Problem |
|---|---|---|---|
| Design `scanDesignFolders` `:1603-1623` | `reports/*/` containing `<NAME>_layout.mat` with `S, B, car`; `<NAME>` = folder name or the first `*_layout.mat` stem; default = **alphabetically last** folder `:1606,1621` | R | "Newest" is a sort order, not a date or a run id. MR005F sorts last and lacks the sidecars (§5). |
| Design `dsLayout` `:1701-1712` | `<NAME>_layout.mat` (`S`, `B`, `car`) | R | |
| Design `designCar` `:1714-1728` | `feval('car<NAME>')` if it exists, else the layout's `car` | R | Car identity depends on what functions are on the path; MR003-5 functions are being archived. |
| Design Points `:1767-1786` | `reports/<NAME>/stage1j.mat` (`Tmin`, `T3`), `stage5.mat` (`EFmin`, `X0`), `<NAME>_benchmark.csv` | R | Frozen sprint Tmin; replaced by the hashed ctx (`data/scoring/…`). |
| Design Frame rules `:1838` | `<NAME>_frame_rules.csv` | R | |
| Design Weldability `:1866` | `<NAME>_weldability.csv` | R | |
| Design Frame members `:1886-1899` | `<NAME>_frame.mat` (`R`, `R2`) or `<NAME>_frame_app.mat`, newest by `datenum` | R | |
| Design Frame members `:2052` | **writes** `<NAME>_frame_app.mat` into `reports/<NAME>/` | **W** | Viewer writes into a result folder. |
| Design hotspots / mount flags `:1981-1988` | `<NAME>_FEA_hotspots.csv`, `<NAME>_mount_flags.csv` | R | |
| Design Packaging `:2081,2091` | `<NAME>_mass_table.csv`, `<NAME>_envelopes.csv` | R | A missing mass table marks the tab "error" even when the live result succeeded `:2083`. |
| Design CAD export `:2165-2173` | `<NAME>_tab_lengths.csv`, `<NAME>_mounting_points.csv` | R | |
| Design CAD export `:2189-2225` | Writes the user-chosen SolidWorks variable file and appends SKU / BRACE / ENV rows | W | Second writer of the CAD variable format (the plan wants one `writeFrameCSV`). |
| Optimizer Ranking `:1456` | **writes** `reports/ranking/ranking.mat` | **W** | `rankedTargets` reads it, so a button press changes the solver. |
| Optimizer Design report | `designReport` → `reports/<yyyymmdd_HHMM>/` (`report/designReport.m:30`); reads `reports/ranking/ranking.mat` (`:196`) | W/R | |
| Suspension Drawings / Render / Setup sheet | `reports/drawings_<date>/` `:547`, `reports/render_<date>/` `:567`, `reports/setup_<date>.xlsx` (`report/setupSheet.m:18`) | W | Exports without a manifest. |
| Through library calls the app makes | `structure/kerbStrikeLoads.m:32`, `structure/frameFatigueSpectrum.m:41` fall back to `reports/MR003/stage1i_surface.mat`; `chassis/partGeometry.m:16` loads `chassis/data/*` point clouds; `viz/cad/cadModel.m:59` loads `cad/models/*.stl`; `vizRanking.m:14` loads a path | R | The first two are hidden dependencies (plan v2 already flags them); the last three are assets that belong in the manifest. |
| Tests | `tests/viz/test_viz_mr004.m:14` loads `reports/MR003/MR003_layout.mat`; `:156` `reports/MR003/stage1j.mat` | R | Test fixtures must not live in sprint folders. |

---

## 5. Failing app tests: root causes

### 5.1 `test_app_design_page/testDesignPage`: **FAILS** (baseline 2026-11-07, 162 s, `tests/baseline/baseline_tests.txt:4-157`)

Root cause: the Design page and its test both depend on the state of untracked sprint folders.

1. `scanDesignFolders` picks the alphabetically last `reports/<X>/` with a `<NAME>_layout.mat` holding `S, B, car` (`app:1606,1621`). On the user's machine that is `reports/MR005F/` (`MR005F_layout.mat`, car "MR002E"). That folder has none of the sidecars the sub-tabs read.
2. So, per the log:
   - **Points**: `stage1j.mat` and `MR005F_benchmark.csv` are missing, so status 'error' (`app:1772,1786`). The test fails at `test_app_design_page.m:29-30`.
   - **Packaging**: the live `packagingEnvelopes` succeeds (4 envelopes), but the missing `MR005F_mass_table.csv` sets `st = 'error'` (`app:2083`), so the tab is not "drawn" (`app:1675`). Fails at `:29-30`. This is an over-strict status: a missing optional input should be 'pending'.
   - **CAD export**: `MR005F_tab_lengths.csv` and `MR005F_mounting_points.csv` are missing (`app:2165-2179`). Fails at `:29-30`.
   - **Frame rules, pipeline CSV**: `MR005F_frame_rules.csv` is missing. Fails at `:45`.
   - **Weldability, pipeline CSV**: `MR005F_weldability.csv` is missing. Fails at `:50`.
3. Latent faults that the folder choice hides:
   - `test:53` `app.design.fe.K_NmPerDeg` errors (dot-indexing `[]`) whenever the folder has a `<NAME>_frame.mat`. In that case `refreshDsMembers` loads `R` and never builds `fe` (`app:1885-1908`). The MR005 folder has `MR005_FEA_hotspots.csv`, which implies an `MR005_frame.mat`.
   - `test:55-57` (pending path) is dead because `optimizeFrameMembers` exists.
   - `test:24` `assumeNotEmpty(app.design.folder)` hides the "no folder" case as Incomplete.

Fix direction: retire the Design page and this test with it. Its content moves to the Structure and Mass & layout pages, tested against a committed fixture run (DESIGN §8). As a stop-gap only: pass the design folder explicitly, and treat missing optional sidecars as 'pending'.

### 5.2 `test_app_smoke/testBuildAndDrivePages`: **does not pass** (Incomplete in every background run, `baseline_tests.txt:158-177`)

Root cause: `assumeTrue(usejava('desktop') && feature('ShowFigureWindows'))` at `test_app_smoke.m:8`. `runTestsInBackground` runs `-batch`, so `usejava('desktop')` is false and the test is filtered. It is listed `false 0.44s` (`baseline_tests.txt:327`). So **no page except Design has run in any automated suite**. `test_app_design_page` shows that hidden uifigures work in the same runner, because it gates only on `feature('ShowFigureWindows')` (`test_app_design_page.m:13-18`). The smoke test could have used the same pattern.

When run on a desktop, the code shows these further failure points (not executed, so unconfirmed):
- `:19` `verifyTrue(app.rulesReport.allPass)` on `carDefault()` (v6 fixture). The default ruleset switched to FS2027 on 4 Nov (`rules/checkRules.m:4,44`), and AGENTS §14 records v6 rule findings, so this assertion is fragile.
- `:21` `isfield(app.results,'summary')` depends on `runAllEvents`' FSAE summary (`lapsim/runAllEvents.m:40-43`). It will break when `points_*` / `fsae_total_score` are removed per plan v2.
- `:14` never opens Mass or Design.
- `onRunLapSim` → `uiprogressdlg`/`uialert` (`app:241,250`) need a visible figure. Under hidden figures the Lap Sim, Stability and Rules runs would need the `dsRun` pattern (`app:1730-1738`), which only the Design page uses.

Fix direction: replace with `test_app_shell` (hidden figure, fixture run, every page opened, a "solver tripwire" proving no solver or scorer is called). See DESIGN §8.

Other baseline failures (`test_frameMR003`, damper, MEX, stability gate) are outside the dashboard scope.

---

## 6. Unused or under-used but valuable

### 6.1 Viz with no app caller

| Function | Value for the user's goals | Target page |
|---|---|---|
| `animateEvent` + `cadViewer` + `poseCar` + `cadModel` | "CAD model through dynamic events explaining the grip limits": friction-circle use per tyre, first tyre to the limit, load transfer, camber loss | Lap & events and Setup (replay of stored 7-DOF logs) |
| `cadKinematicSweep` | Linkage motion with camber / toe / RC labels | Corners & kinematics |
| `animate_lap` | Shareable lap video with HUD | Lap & events (export) |
| `animateSweep`, `animateCarSweep` | Heave and roll GIFs for design reviews / TVSD | Corners & kinematics (export) |
| `vizMarginalReturns` | Knee, plateau, break-even, course band, grip lo/hi | Robustness |

### 6.2 Library features with no page (all have run-record homes in plan v2)

`marginalReturns`, `marginalReturnsTornado`, `marginalReturnsRanked`, `tyreRobustness`, `designAero`, `aeroPlatformReport`, `aeroConfig`, `optimizeMassLayout`, `layoutEnvelope`, `optimalDrivingReport` / `computeRacingLine`, `fsScoreCar` (+ `stretch`), `transientGate`, `optimizeEverything`, `frameFE`, `frameLoadCasesFE`, `sesTubeCheck`, `cockpitTemplates`, `frameViewTriangulation`, `exportSkeletonCSV`, `gpSurface` / `responseSurface`, `computeHalfShaftAngle`, real-track pool `data/tracks/index.csv` (`use_as`, `weight_in_real_pool`).

### 6.3 Visuals that do not exist yet (needed for the user goals)

| Missing viz | Data source that exists | Why |
|---|---|---|
| Front-view instant centres per side, swing-arm lines, RC, RC migration over heave / roll | `computeRollCenterFV` (IC is computed internally, then discarded) | User goal "show ICs / roll axis"; plan "Kinematics" sketch |
| Side-view IC, anti-dive / anti-squat lines from contact patch or wheel centre | `computeAntiGeometry` | Same |
| 3-D roll axis (front RC → rear RC) with CG and its moment arm | RC heights F/R + mass properties | Same |
| Link-to-link / link-to-halfshaft / link-to-tube clearance over poses | planned `linkClearanceR` / `cornerClearanceReport` | r77/r78 clashes were only found in Python |
| Points-based tornado and ∂P/∂x "decision impact" bars | planned stage E sensitivities | Core dashboard goal |
| P distribution (P10) histogram / CDF | planned MC on inputs | Robust objective |
| 1-D plateau slices with margin-to-cliff markers | planned E | "Plateaus, not cliffs" |
| Lineage graph and decision waterfall (ΔP per changed field) | planned `diffCars`, run records | Revisions |
| K-vs-mass Pareto, utilisation and fatigue D per part, failure hierarchy | planned 7b | Structure |
| Real vs generated course comparison | ctx tracks + real pool | Lap & events |

---

## 7. Duplicated plotting code

| Duplicate | Copies | Action |
|---|---|---|
| `noData(ax,msg,c)` local function | vizFrameMembers, vizFrameSkus, vizFsPoints, vizPackaging, vizRuleMargins, vizUnsprung, vizWeldFlags, vizWheelHop; plus app `axesNote` `:1757` | One `viz/app/vizNote.m` |
| `ternary` | app `:2394`, vizMonteCarlo, vizRanking | `util/ternary.m` or inline |
| Frame line-segment drawing (`seg(1:3:end,…)`) and re-running `frameTorsionFE` to get topology | vizPackaging `:33-34`, vizWeldFlags `:32-37`, vizFrameMembers (own copy) | One `vizFrameLines(ax, topo)` over stored topology |
| Corner / linkage 3-D renderers | `plotAssembly3D`/`drawCornerLinkage` (viz/), `vizRenderDesign` `drawCorner/tube/ball/wheel` (viz/app), `cadViewer`/`poseCar` (viz/cad) | Keep plotAssembly3D (schematic) + cadViewer (CAD); have vizRenderDesign share the renderer primitives |
| Palettes | `vizPalette` (viz/, viz/cad) and `vizColors` (viz/app) | One theme |
| Points bar | `vizPointsBar` (FSAE) and `vizFsPoints` (FS 2027) | Keep vizFsPoints only |
| G-G and speed trace | `animate_lap` internal subplots vs `vizGGOnEnvelope` / `vizTelemetryStack` | animate_lap calls the viz functions per frame, or keeps its fast line-update path but takes shared styling |
| Inline plots in the app | track curvature `:748-749`, driveline scan `:1342-1348`, setup history `:1369-1373`, damper map `:1387-1391` | `vizCurvature`, `vizDrivelineScan`, `vizOptHistory`, `vizDamperMap` |
| Page-to-PNG report path | `designReport` `saveAxes/savePanel` re-runs the same viz with its own `runAllEvents` | Report = a stage-X export of the same page views from the run record |
| CAD variable appenders | app `:2547-2597` vs `tests/dev/dev_mr004_stage3.m` | Fold into `writeFrameCSV` (plan) |
| Rule cite text in viz titles / tooltips | FSAE cites in app `:327,676,741,768,905,907,1023,1274,1282,2236`, `vizSteerSweep:28`, `vizMonteCarlo:52`, `vizFrameMembers:78`, `animateEvent:65` | Cite strings come from the run's rules table (FS 2027) |

---

## 8. Test inventory: keep or rewrite

| Test | Covers | Hidden deps | Keep / rewrite |
|---|---|---|---|
| tests/app/test_app_design_page | Design page | `reports/<NAME>/` sidecars | **Retire** with the page; replaced by page tests on the fixture run |
| tests/app/test_app_smoke | All pages (never runs) | desktop | **Rewrite** as `test_app_shell` (hidden, fixture run, tripwire) |
| tests/app/test_viz_ranked | vizRenderDesign, vizRenderViews, vizSteerSweep, vizStages, vizRanking/dashboard, rankingStudy tiny budget | carDefault + carDerive | **Keep** the viz tests (update inputs to view payloads where signatures change); move `testRankingStudyTinyBudget` to `tests/opt/` (it tests a solver) |
| tests/viz/test_viz_mr004 | vizFrameMembers, vizFrameSkus, vizPackaging, vizRuleMargins, vizWeldFlags, vizFsPoints, vizUnsprung, vizWheelHop | `reports/MR003/MR003_layout.mat`, `stage1j.mat` | **Keep the contracts**, switch to `tests/fixtures/runs/` payloads; vizFsPoints input becomes `fsScoreCar` S |
| tests/viz/test_cad_viewer | cadModel, poseCar, cadViewer, animateEvent headless, cadKinematicSweep | carDefault + carDerive | **Keep**; add a replay-only test (stored log + pose table, solver tripwire on) |
| tests/sweep/test_marginal_returns | vizMarginalReturns smoke | – | Keep |
