# MRSolve dashboard: target design (Visualize solveline) and the static-events app

Companion to `AUDIT.md`. Plan basis: Refactor plan v2 (stage **V Visualize: "reads run records only; never scores or solves"**, Runs / Revisions / lineage views, feature coverage "viz/, app/ → V", Kinematics sketch export). Rules: FS Rules 2027 v1.0. Nothing here was run. Skeleton files under `/home/claude/work/dash/` mirror the repo paths; they are untested drafts.

---

## 1. Principles

1. **One direction of data.** `runSolveline(spec)` → stage outputs → run record. The app only reads. Everything shown is traceable to `(runId, stage, artifact, hash)`.
2. **No solving or scoring in `app/` or `viz/`.** Anything a page needs that takes a model evaluation (pose grids, Ackermann sweep, GGV surface, tyre / engine / aero curves, frame topology, mass properties, points under alternative maxima) is produced by the solveline as a **view payload**. A test enforces this (§8).
3. **One allowed computation:** linear or quadratic algebra on *stored* sensitivities for the "what-if" predictor (§6.3). Its output is always labelled *predicted*, never stored as a score, and limited to the stored validity range.
4. **The only writes** are a job request (`jobs/pending/*.json`), a lineage decision (accept / reject through the lineage API), and export copies. All three go through named functions, never ad-hoc `save` calls into `reports/`.
5. **Pages are the stages.** Each page reads the outputs of named solveline stages. A stage that has not run shows a "stage not run in this run" note, never a fallback computation.
6. **Every number carries its context:** FS 2027 rule cite, ctx name + hash, fidelity, σ, capped / uncapped, source tag (REAL / DERIVED / TARGET / PLACEHOLDER).

---

## 2. Architecture

```
spec (car/specs/MR002F.m) ──► runSolveline(spec, flow)        (worker watching jobs/, or runSolvelineInBackground)
                                   │  stage k: out = stageX(spec, in); gate; wall time; input hash
                                   │  then  view_k = stageViews.(k)(out)      ← view payloads made HERE, not in the app
                                   ▼
runs/<runId>/run.json                      header, stages[], gates, decisions, warnings (small, JSON)
runs/<runId>/<stage>/out.mat               full stage output (solver data)
runs/<runId>/<stage>/view.mat              page payload (decimated, plot-ready, versioned viewSchema)
runs/<runId>/<stage>/frames/*.mat          large lazy parts (per-course telemetry, 7-DOF logs, pose grids)
runs/index.json                            one row per run (id, spec, parent, status, ctx hash, P, σ, created)
jobs/{pending,running,done,failed}/*.json  queue; jobs/worker.json heartbeat
lineage/lineage.json                       spec commits / branches (id, parent, reason, status, runId, git tag)
        │
        ▼
app/RunStore.m        the only reader (memoised by file hash; schema check; read-only)
app/MRSolve.m         thin uifigure shell: nav, run A / run B pickers, banner, status; lazy page build
app/pages/page*.m     one file per page: build(parent) once, render(store, runA, runB) on run change only
viz/**                draw functions: (ax|panel, payload, opts) → handles; no file I/O, no solver calls
```

### 2.1 `run.json` (schema `mrsolve.run/1`)

```json
{
  "schema": "mrsolve.run/1",
  "id": "R-20261108-1432-MR002F-a3f9",
  "spec": {"id": "MR002F", "hash": "…", "parent": "MR002E", "reason": "", "status": "main"},
  "flow": "derive", "code": {"git": "…", "dirty": false},
  "ctx": {"name": "FS2027_ctx_v1", "hash": "…", "TminSource": "FSAA26-CV", "maximaSets": ["FS2027-T1", "FSAA26-CV"]},
  "created": "2026-11-08T14:32:00+04:00", "host": "…", "status": "done",
  "stages": [
    {"key": "s8_score", "status": "done", "gate": {"pass": true, "detail": "σ recorded"},
     "wall_s": 412.3, "inputHash": "…", "cacheHit": false,
     "artifacts": ["s8_score/out.mat", "s8_score/view.mat"],
     "summary": {"P_uncapped": 368.27, "P_capped": 365.13, "sigma": 1.9, "fidelity": "qss"}}
  ],
  "headline": {"P_capped": 365.13, "P_uncapped": 368.27, "sigma": 1.9, "P10": 361.0, "mass_kg": 313.8},
  "warnings": ["bars bound-active (front)"],
  "viewSchema": {"s4_corners": 1, "s8_score": 1, "E_eval": 1}
}
```

`summary` holds only scalars, so the Runs page and run pickers never open `.mat` files.

### 2.2 View payloads (one `view.mat` per stage, field `V`, `V.schema = <int>`)

| Stage | Payload `V.*` (produced by the solveline) | Used by page |
|---|---|---|
| s0/s1 spec, car | `fields` (path, value, unit, tag, provenance, assignedBy), `placeholders`, `curves.tyre` (Fy-α at loads, μ-Fz, camber, with tyre-box band), `curves.engine` / `curves.thrust` (per gear), `curves.brakes`, `rules` (checkRules FS 2027 table) | Car |
| s2 ctx | `courses` (id, source generated / real, discipline, length, features, Tmin basis), `Tmin`, `stretchTmin`, `maxima` (per set), `Vc` table | Lap & events |
| s3 / s7 layout + mass | `massTable` (components + provenance), `props` (CG, Izz, unsprung, weight distribution vs targets), `envelopes`, `stations`, `loop` (per iteration: station Δ, pickup Δ, mass Δ) | Mass & layout |
| s4 corners (+ s5) | per axle `poseGrid` (heave × roll × rack: hardpoints, wheel centre, spin axis, IC_fv per side, IC_sv, RC, camber, toe), `curves` (metrics vs travel + sourced bands + tolerance), `ackermann` sweep, `clearance` (tyre grid, link-pair min gaps + worst pose), `rollAxis` (RC_f, RC_r, CG, moment arm), `solveEvidence` (seeds, spread, basins, active constraints, d_j*, tol_j, legacy stage history) | Corners & kinematics |
| s6 setup | `springs` (catalogue index, steps softer / stiffer, MR holes), `rates`, `rideFreq`, `Kphi`, `LLTD`, `bars` + `boundActive`, `setupBox` feasibility grid, per aero config, `mmm(V)`, `balance(V)`, `dampers` grid | Setup |
| aero block | per config {ClA, CdA, CoP, mass, source}, `map` grids (h_F, h_R, pitch, yaw), `platform` (sag, drift brake / drive), `balanceVsV`, `targets` (designAero), `elements` build-up with uncertainty | Aero map |
| s7b loads + sizing | `topology` (X, E, labels, ruleClass), `members` (SKU, OD, wall, utilisation static / buckling / fatigue, energy share, removed), `skus`, `perPart` utilisation table, `fatigue` (spectrum, D, life km, γMf), `paretoKmass`, `modes` vs engine orders, `kerb`, `frameRules`, `triangulation`, `weld`, `hierarchy` | Structure |
| s8 score | `fsScoreCar` S per fidelity (times, Tmin, `pointsUncapped`, `pointsCapped`, `stretch`, `efficiency`, `bars`, `ayScale`, warnings), plus `byMaxima.<set>` (emitted by the scorer, not rescaled in the app), `perCourse` (time and points per course, generated + real, mean ± σ), `telemetry` (one decimated representative lap per event; others lazy in `frames/`), `ggv` (envelope + surface), `racingLine` gains | Lap & events |
| E evaluate | `mc` (samples: inputs → P, per-event; P10 / P50 / P90), `tornado` (lo / hi ΔP **in points** and Δt), `global` (SRC, S1, ST), `marginal` (marginalReturns R per variable, refit on fsScoreCar), `plateau` (1-D slices: x, P, constraint-edge markers, margin-to-cliff, width, free flag; 2-D contours for the strongest pairs), `sens` (∂P/∂x, σ, units, typical Δx, ΔP_typ, H diagonal + top off-diagonals, validity range), `tyreBox` (winRate, worst case), `setupBox`, `VcSens`, `transient` logs for CAD replay (step / slalom / trail / skidpad / AX lap) + `limits` (first tyre at limit, peak util) | Robustness, Setup, Lap & events |
| R revisions | `diff` (diffCars field diff with provenance), `metricDiff`, `scoreDiff` (capped / uncapped, ±σ, 2σ tie flag), `waterfall` (predicted contributions per changed field + residual), gates | Revisions |
| X export | `manifest` (file, sha256, source run, stage, time), `csvCounts` by tag, `sketch` (kinematics sketch geometry per pose configuration), `envelopes` list, `handedness` result, `roundTrip` diff, `drawings` and `renders` paths | Export / CAD manifest |

Size rule: `view.mat` under ~5 MB per stage. Telemetry is decimated to 2,000 samples per lap, pose grids are stored at the verify resolution (5 mm heave steps), and part point clouds are decimated once by the solveline.

---

## 3. App shell (`app/MRSolve.m`)

- Left nav = the page list below. Top bar has **run A** (default: newest done run on `main`), **run B** (compare, optional), a "spec newer than run" banner (compares `spec.hash` with the current spec file), and the ctx name / hash.
- Each page is built on first show (lazy) and re-rendered only when run A or B changes. Tabs inside a page draw on first selection, the same lazy pattern the Stability page already uses (`app:975-989`).
- No `uiprogressdlg` for compute: there is none. Long reads (lazy frames) show an inline "loading" note.
- Hidden-figure safe: no `uialert` or `uiprogressdlg` on a hidden figure (the `dsRun` lesson, `app:1730`).

---

## 4. Page map

| # | Page | Stages read | Reuses viz | New viz | Interactions (all read-only) |
|---|---|---|---|---|---|
| 1 | **Runs / job queue** | `runs/index.json`, `run.json`, `jobs/*`, `worker.json` | – | `vizStageTimeline` (wall time per stage vs benchmark, cache hits) | pick run A / B; enqueue spec + flow; cancel job (flag file); open logs |
| 2 | **Car / spec & lineage diff** | s0, s1, E (`rules`, `sens`) | `vizTires`*, `vizPowertrain`* (payload input) | `vizSpecDiff` | diff vs parent or run B; filter PLACEHOLDER rows **sorted by \|∂P/∂x\|** (which placeholder matters most) |
| 3 | **Corners & kinematics** | s4, s5 | `vizKinematicsDashboard` (sourced bands), `plotAssembly3D` / `plotCarAssembly3D` via `vizCornerScene`* / `vizCarScene`*, `vizClearanceHeatmap`, `vizSteerSweep`*, `vizRenderDesign`, `vizStages` (legacy runs), `cadKinematicSweep`* (replay), `animateSweep`, `animateCarSweep`* (GIF export) | `vizInstantCentresFV` (per side IC, swing-arm lines, contact-patch lines, RC, RC migration trail), `vizAntiSV` (SV IC, anti-dive / squat lines, %), `vizRollAxis` (3-D, RC_f → RC_r, CG, moment arm), `vizLinkClearance` (pair × pose matrix), `vizSeedSpread` | pose scrub = interpolation on the stored grid (heave / roll / rack sliders snap to grid nodes; values shown at nodes only) |
| 4 | **Setup & ARB / spring / damper** | s6, E (`transient`, `setupBox`) | `vizYawMomentDiagram`, `vizBalance`, `vizManeuver`, `vizWheelHop`, `animateEvent` (replay) | `vizSpringIndex` (catalogue position, ±2 steps, MR holes), `vizSetupBox`, `vizDamperMap` (from app `:1387-1391`) | per aero config selector; CAD replay of step steer / trail-brake with the first tyre at its limit |
| 5 | **Mass & layout** | s3, s7 (loop), 7b (sized masses), E (`sens` ∂P/∂m) | `vizMassLayout`*, `vizUnsprung`, `vizPackaging`* (stored topology + clouds) | `vizLayoutLoop` (fixed-point history), `vizMassBudget` (frame vs < 28 kg gate / 25 kg goal, points per kg) | none |
| 6 | **Aero map** | aero block, s6 per config, s8 per config, E (`sens` ∂P/∂ClA along drag law) | `vizAeroBalance`* (curves) | `vizAeroConfigs` (points and times per config), `vizAeroMap` (ClA / CoP contours vs h_F, h_R; pitch / yaw slices), `vizAeroTargets` (designAero targets + T 7 box) | config selector |
| 7 | **Lap & events** | s2, s8, E (`perCourse`, `mc`, `transient` lap) | `vizFsPoints`* (S input), `vizTelemetryStack`, `vizTrackMap`, `vizGGOnEnvelope`, `vizGGVSurface`, `vizTransientTraces`, `vizMonteCarlo` (rescored), `animate_lap` (export), `animateEvent` (lap replay) | `vizCourseCompare` (per course time / points, generated vs real, Tmin basis), `vizEventRatio` (T / Tmin vs Tmax per event, FS 2027 Table 9) | capped ↔ uncapped toggle; maxima set (FS 2027 Table 1 / FSAA26-CV); stretch benchmark (FSG26) markers; course picker (lazy telemetry) |
| 8 | **Structure** | 7b, E (`hierarchy`) | `vizFrameMembers`, `vizFrameSkus`, `vizRuleMargins`, `vizWeldFlags`* (stored topology) | `vizTriangulation` (frameViewTriangulation result), `vizUtilisation` (per part: static / buckling / fatigue D, governing case), `vizKmassPareto` (with K ≥ 3–5 × (Kφf + Kφr) line), `vizModes` (frequencies vs CBR600RR engine orders and wheel hop) | colour mode; part filter |
| 9 | **Robustness** | E | `vizTornado` (points axis), `vizGlobalSensitivity`, `vizMarginalReturns`, `vizSweepMap` (plateau contours), `vizMonteCarlo` | `vizPDistribution` (histogram + CDF, P10 / P50 / P90), `vizDecisionImpact` (ΔP per typical change, sorted, longest levers first), `vizPlateau` (1-D slices with margin-to-cliff and "free" flags), what-if panel (§6.3) | variable picker; what-if sliders (predicted, labelled); "queue revision" → job |
| 10 | **Revisions** | lineage, R (per child run), E (`sens` of parent) | – | `vizLineageGraph` (parent → child, reason code, status), `vizDecisionWaterfall` (§6.2) | launch revision (enqueue `stageRevise` job), accept / reject (lineage API) |
| 11 | **Export / CAD manifest** | X | `vizRenderViews` outputs, `vizRenderDesign` | `vizKinematicsSketch` (the SolidWorks "Kinematics" 3-D sketch preview: pivot axes, kingpin axis, FV ICs, RC, swing-arm lines, SV ICs, anti lines, 3-D roll axis, scrub / trail / caster markers, CG; pose configurations static / bump / droop / 1° roll / full lock) | open file location; copy manifest |

`*` = viz whose input changes from `car` to a stored payload (the solving moves into the solveline: `AUDIT.md` §2).

**Rules** has no page of its own. The FS 2027 `checkRules` table is a tab on Car, frame rules sit on Structure, and gate status shows per stage on Runs.

### 4.1 What each page answers (one line each)

1. Runs: is the run done, which gates passed, how long it took, what is queued.
2. Car: what exactly is this car, where each number comes from, what changed from its parent.
3. Corners: what the linkage does over travel / roll / steer, why (IC / RC / roll axis), and whether it clears everything.
4. Setup: what the car is set up with, whether that setup is reachable from the catalogue, and how it behaves in yaw.
5. Mass & layout: where the mass is, what it costs in points, and whether the layout loop converged.
6. Aero: which configuration wins, by how many points, and what the CFD targets are.
7. Lap & events: FS 2027 points (capped for reporting, uncapped for ranking), per course, real vs generated, with telemetry and replay.
8. Structure: whether every part is safe for the design life, and where the mass and stiffness come from.
9. Robustness: how sure the points are (P10), which decisions matter most, and where the cliffs are.
10. Revisions: what each change bought, predicted vs realised.
11. Export: what was sent to CAD, from which run, and whether the round trip matches.

---

## 5. Keeping pages fast

| Rule | How |
|---|---|
| No solving on click | Payloads are precomputed (§2.2); pose scrubbing uses stored nodes; the what-if uses stored g, H. |
| Small reads | `run.json` summaries feed lists. `view.mat` is loaded once per run and memoised in RunStore by `(path, bytes, mtime, sha256)`. Large parts (per-course telemetry, 7-DOF logs, full pose grid) are lazy `frames/` files. |
| Draw once | A page renders only on a run A / B change; tabs draw on first selection; animations update `XData` / `hgtransform` matrices instead of re-plotting (as `cadViewer.update` does). |
| Bounded data | 2,000 samples per telemetry trace; uitable paging over 500 rows; decimated point clouds. |
| Budget test | `test_page_perf`: each page renders the fixture run in < 1.5 s hidden (soft, reported; hard fail at 5 s). |
| Long work elsewhere | Everything over a second runs in the worker (plan: ~60 s MCP limit, `jobs/`). The app shows progress from `run.json` stage status by polling a 2 s timer on the Runs page only. |

---

## 6. Decision impact

### 6.1 Definitions (all from stage E, computed by the solveline with `fsScoreCar`)

- **Sensitivity** gᵢ = ∂P/∂xᵢ in points per unit (P = uncapped total incl. Efficiency, the ranking currency). Central differences on the scorer at the chosen fidelity, step = the variable's build tolerance or design step. σ(gᵢ) comes from the ensemble seeds. Curvature Hᵢᵢ (and the top off-diagonals) comes from the same stencil or the GP surrogate.
- **Typical change** Δxᵢ_typ is stated in the spec per variable (1 kg; 1 mm hardpoint; 0.1 ClA; 1 N·m/deg / 100 N·m/deg bar; 1 tooth; 1 % CoP). Then **ΔP_typ = gᵢ Δxᵢ_typ**, shown with ±2σ.
- **Validity**: the plateau width and margin-to-cliff from the 1-D slices; outside it the bar is hatched "outside the fitted range".
- **Capped vs uncapped**: ranking and sensitivities use uncapped points (plan); reporting shows capped. When an event is above its cap, the capped ΔP is 0 for that event. The bar shows both values so a gain past Tmin is not mistaken for competition points.

### 6.2 Views

- **Decision-impact bars** (`vizDecisionImpact`, Robustness): one bar per design variable, ΔP_typ sorted by |ΔP| (the longest levers first), coloured by area (mass, aero, kinematics, setup, driveline, structure), whiskers ±2σ, grey when |ΔP| < 2σ ("not resolvable at this fidelity"), and a marker for "free" variables (choose for mass, cost or manufacture). Hover gives the source stage, fidelity, step and validity.
- **Marginal returns** (`vizMarginalReturns`): for the levers with a cost (mass, K torsional, ClA with drag and mass, spring rate), the knee, plateau and break-even points-per-cost, with the course band and tyre-box curves. This is the "stop investing here" answer, refit on `fsScoreCar`.
- **Revision waterfall** (`vizDecisionWaterfall`, Revisions): start at the parent's P, add one bar per changed field gᵢΔxᵢ (+ ½ΔxᵀHΔx as "interaction"), then the residual (realised − predicted), ending at the child's P. The tie band is ±2σ_combined. A revision whose ΔP sits inside the band is labelled "tie" (plan stage 9 rule).
- **Placeholder impact** (Car page): each PLACEHOLDER field with |gᵢ| × its uncertainty half-width = "points at risk from this guess", sorted. It tells the team which measurement to buy first.

### 6.3 What-if predictor (the one in-app computation)

ΔP_pred = gᵀΔx + ½ ΔxᵀHΔx over the stored g, H, with sliders limited to the stored validity box. It shows "predicted, ± band, not a score". The "Queue as revision" button writes a job (branch spec with these Δx, reason code chosen by the user), and the real ΔP appears in Revisions when the run finishes. This gives instant feedback without breaking rule V.

---

## 7. Feature coverage (every viz function gets a home or is retired)

| Function | Page | Change |
|---|---|---|
| vizAeroBalance | Aero | payload input |
| vizBalance, vizYawMomentDiagram, vizManeuver, vizWheelHop | Setup (and Lap & events for wheel hop) | – |
| vizBand, vizColors (+ merged vizPalette) | all | merge palettes |
| vizCarScene, vizCornerScene, plotAssembly3D, plotCarAssembly3D, draw* | Corners | stored poses |
| vizClearanceHeatmap | Corners | + link-pair view |
| vizFrameMembers, vizFrameSkus, vizRuleMargins | Structure | relabel FS T 3 |
| vizWeldFlags, vizPackaging | Structure / Mass & layout | stored topology |
| vizFsPoints | Lap & events | input = fsScoreCar S |
| vizGGOnEnvelope, vizGGVSurface, vizTelemetryStack, vizTrackMap, vizTransientTraces | Lap & events | – |
| vizGlobalSensitivity, vizSweepMap, vizTornado (points) | Robustness | tornado in points |
| vizKinematicsDashboard | Corners | bands from spec |
| vizMarginalReturns | Robustness | first caller |
| vizMassLayout, vizUnsprung | Mass & layout | stored props |
| vizMonteCarlo | Robustness / Lap & events | fsScoreCar points |
| vizPowertrain, vizTires | Car | stored curves |
| vizRanking, vizStages | Corners (legacy runs only) | legacy flag |
| vizRenderDesign, vizRenderViews | Corners / Export | – |
| vizSteerSweep | Corners | stored sweep |
| animate_lap | Lap & events (export) | first caller |
| animateSweep, animateCarSweep, computeSweepBounds | Corners (export) | first caller; stored poses |
| animateEvent, cadViewer, poseCar, cadModel | Lap & events, Setup (replay) | replay only; poseCar interpolates the stored grid |
| cadKinematicSweep | Corners | replay |
| vizPointsBar | – | **retire** (FSAE) |
| frameViewTriangulation (rules/) | Structure via new vizTriangulation | stays in rules/ |

The plan's "a test asserts every library function has a library or flow caller" extends to viz: `test_viz_coverage` asserts every `viz/**/*.m` file is called by a page or by another viz.

---

## 8. Tests

| Test | Action |
|---|---|
| `test_app_design_page` | **Retire** with the Design page (milestone M5). |
| `test_app_smoke` | **Replace** with `test_app_shell`: hidden figure (gate on `feature('ShowFigureWindows')` only), open MRSolve on `tests/fixtures/runs/<fixture>/`, visit every page and tab, assert no 'error' notes, assert the "stage not run" note on a fixture with missing stages. |
| (new) `test_viz_readonly` | Static scan: no file in `app/` or `viz/` calls a denylisted solver or scorer (`carDerive`, `build_vehicle`, `build_ggv`, `runEvent`, `runAllEvents`, `lap_sim`, `solveCornerPose`, `solveBellcrank`, `runLateralGSweep`, `computeAckermannSweep`, `transientLapSim`, `maneuver*`, `stabilitySuite`, `yawMomentDiagram`, `fsScoreCar`, `fsScore2027`, `points_*`, `time_score_*`, `frameTorsionFE`, `frameFE`, `massProperties`, `optimize*`, …). It also checks there is no `load(`, `readtable(` or `save(` outside `RunStore.m`. |
| (new) solver tripwire in `test_app_shell` | Prepend a temp folder with stubs of the denylisted names that `error('tripwire:<name>')`, so any dynamic call is caught too. |
| (new) `test_runstore` | Schema version check, memo invalidation on file change, missing stage → empty with a status, corrupt `view.mat` → a page note. |
| (new) `test_decision_impact` | On a fixture pair (parent, child), the waterfall sums to the realised ΔP exactly (residual closes it) and the predicted part equals gᵀΔx + ½ΔxᵀHΔx. |
| (new) `test_page_perf` | Render-time budget per page (§5). |
| `test_viz_ranked` | Keep; switch `vizSteerSweep` input to a stored sweep; move `testRankingStudyTinyBudget` to `tests/opt/`. |
| `test_viz_mr004` | Keep the contracts; fixture from `tests/fixtures/runs/` instead of `reports/MR003/…`; vizFsPoints fed an `fsScoreCar` S. |
| `test_cad_viewer` | Keep; add a replay test with the tripwire on. |
| `test_marginal_returns` | Keep (viz smoke); the engine test moves to fsScoreCar points. |

**Fixture run.** `tests/fixtures/runs/MR002F_ref/` is a small committed run record built from the baseline: `fsScoreCar(…, 'legacy')` S reproducing 368.27, the baseline skeleton CSV for the Export page, and a tiny E stage (3 variables, 3 courses). Building it is a solveline test (`makeFixtureRun`), so viz tests never depend on `reports/`.

---

## 9. Migration order

| Milestone | Ship | Why this order | Retire / change in the old app | Tests |
|---|---|---|---|---|
| **M0 Foundation** | `RunStore`, `run.json` v1, `viewSchema`, `MRSolve.m` shell, fixture run, `stageViews` hook in `runSolveline` | Everything else reads through these | – | `test_runstore`, `test_viz_readonly` (warn-only on the old app until M7), `test_app_shell` (shell + Runs) |
| **M1 Lap & events + Runs** | Pages 1 and 7 | `fsScoreCar` exists (Step 1), and plan v2 removes `points_*`, which breaks the old Lap Sim page. The ~60 s MCP limit needs the job queue view. | Old Lap Sim: drop the FSAE "Score / Corrected" columns and `vizPointsBar`; show times only, with a pointer to the new page | `test_viz_mr004/testFsPoints` on S |
| **M2 Robustness + Car / spec** | Pages 9 and 2 | The user's core goal (decision impact, Monte Carlo, tornado, marginal returns). An E-stage subset (OFAT ∂P/∂x, marginalReturns, MC over courses) can run on the baseline spec now, after `monteCarloTracks` / `marginalReturns` switch to `fsScoreCar`. | Old Sweeps page and Track > Monte Carlo: hidden | `test_decision_impact` (single-run part) |
| **M3 Corners & kinematics + Export / CAD manifest** | Pages 3 and 11 | Needs stage 4 pose grids + IC / RC data, and stage X canonical CSV + Kinematics sketch, which the frame-node CAD work waits on | Old Suspension page: hidden | `test_cad_viewer` replay, `test_viz_ranked` updates |
| **M4 Revisions** | Page 10 | Needs `stageRevise`, `diffCars`, lineage | Optimizer "Apply to car" removed | `test_decision_impact` (pair) |
| **M5 Structure + Mass & layout** | Pages 8 and 5 | Needs 7b and the 3 ↔ 7 loop | **Design page + `test_app_design_page` deleted**; Mass page hidden | `test_viz_mr004` on fixture |
| **M6 Setup + Aero map** | Pages 4 and 6 | Needs stage 6 per aero config and the aero block | Stability, Aero, Tires, Powertrain pages hidden | – |
| **M7 Cut-over** | `MRSolveLegacyApp.m` (was `FSAE_SimSuite.m`) → `archive/`; `designReport` becomes a stage-X export of page views | – | – | `test_viz_readonly` becomes a hard fail; `test_viz_coverage` |

While M1–M6 are in progress, the old app stays launchable but is labelled "legacy: solves live, FSAE-era". No new feature goes into it.

---

## 10. Static-events app (separate app: "MRSolve Statics")

### 10.1 What FS 2027 requires (rule text, `FS_Rules_2027_v1.0.txt`)

Maxima: BPP 75, C&M 100, ED 150 (A 1.2.5, Table 1). FSAA 2026 CV winners scored the same maxima (75 / 100 / 150, `data/scoring/FSAA26_CV_Pmax.csv:2-4`). Points are bounded 0 ≤ P ≤ Pmax (A 1.2.8).

**General / deadlines**

| Requirement | Rule |
|---|---|
| Documents and forms by the action deadlines in the Event Handbook | A 5.1.1 |
| Largely incomplete or unreadable documents count as not submitted | A 5.2.3 |
| Correction requests: corrected version within 168 h (7 days); an incomplete correction → de-registration | A 5.3.1, A 5.3.4 |
| Late submission: −10 points per late submission; not submitted within 24 h of the deadline → de-registration | A 5.4.1, A 5.4.2 |
| Vehicle Status Video before its deadline | A 5.6.1 |
| Vehicle presented finished, fully assembled, ready-to-race (needed to score C&M and ED; not for BPP) | S 1.1.1–S 1.1.2, S 3.7.1, S 4.5.1, S 2.1.5 |

**Business Plan Presentation (S 2)**

| Item | Rule |
|---|---|
| For-profit business model with a product / service integrating the team's own prototype or a component of it | S 2.1.1 |
| Ineligible bases (consumables, fasteners, scrap, tooling, off-vehicle equipment, test equipment, PPE, standalone software / data without a team-developed on-vehicle part, resold bought parts, items not on the current prototype) | S 2.1.2 |
| Show explicitly how the product derives from the current prototype | S 2.1.3 |
| Judges as investors / partners (roles allowed) | S 2.1.4 |
| 10 min maximum, then Q&A; only introduced presenters may answer | S 2.2.1–S 2.2.4 |
| Supporting material only counts if referenced | S 2.2.5 |
| Deep-dive topic published before the event, must be in the 10 min | S 2.2.6 |
| **BPEFS** (Executive & Financial Summary), PDF via website by the handbook deadline; further requirements published on the website | S 2.3.1–S 2.3.3 |
| Scoring categories: Exec & Financial Summary 10, Content 20, Finances 15, Deep Dive 10, Demonstration & Structure 15, Delivery 10, Q&A content 10, Q&A delivery 5, General impression 5 (= 100) | S 2.4.1, Table 4 |
| −15 points if S 2.1.1 / S 2.1.2 are not met | S 2.4.2 |
| Non-finalists: 65 · Pteam / Pmax(non-finalists); finalists 71–75 | S 2.4.6, S 2.4.7 |

**Cost and Manufacturing (S 3)**

| Item | Rule |
|---|---|
| Objective: manufacturing processes, costs and GHG emissions; trade-offs, make-or-buy, prototype vs series | S 3.1.1 |
| Three CRD before the event: **CCBOM** (online tool), **Supporting Material File** (PDF), **Cost and Emissions Explanation File** (PDF) | S 3.2.1, S 3.3.1 |
| Judging next to the car: Part 1 CCBOM discussion (spec matches the car; costs / emissions realistic; manufacturing feasible), Part 2 Cost Understanding, Part 3 Real Case (task published before the event) | S 3.2.2–S 3.2.5 |
| Changelog of vehicle changes since the CRD deadline allowed (missing parts cannot be added through it) | S 3.3.2 |
| CRD brought as hard copy or digital, reviewable by two judges, **identical to the submitted versions** (else 0 for Part 1) | S 3.3.3, S 3.3.5, S 3.3.6 |
| CCBOM content: actual processes incl. assembly, tooling (jigs, moulds), actual material / fabrication / bought-part / assembly costs, CO2e per part and process | S 3.4.2 |
| Structure: system → (tool-defined) assembly → optional sub-assembly → part → materials, processes, fasteners, tooling, overhead | S 3.4.3 |
| All parts fitted at any time during the event | S 3.4.4 |
| **2027 systems: Grounded Low Voltage System and Chassis and Body** | S 3.4.6 |
| Part naming; bought / made classification; a modified bought part is made; bought only if catalogue-buyable; bought-part emissions = fasteners only | S 3.4.7–S 3.4.11 |
| Fasteners, self-made fasteners, tooling (part-specific production tooling included), no hand / power tools, processes defined | S 3.4.12–S 3.4.16 |
| Metric units; realistic costs excluding R&D and real-estate capex; EUR with stated exchange rates; no max cost, no receipts; machine rates and wages shown | S 3.4.17–S 3.4.21 |
| CO2e cradle-to-gate LCA incl. transport between steps, excluding R&D | S 3.4.22–S 3.4.25 |
| Supporting Material File: drawings, exploded views, pictures | S 3.5.1 |
| Explanation File: cost model, GWP methodology, emission factors per material | S 3.6.1–S 3.6.3 |
| Scoring: Part 1 50, Part 2 25, Part 3 25; missing items deducted down to 0 for Part 1; finals cap non-finalists at 80 | S 3.7.2, S 3.7.3, S 3.7.5 |

**Engineering Design (S 4)**

| Item | Rule |
|---|---|
| Evaluates the engineering process and effort; proprietary units judged on selection and application only | S 4.1.1, S 4.1.2 |
| Autonomous capability is also part of this discipline | S 4.1.3 |
| **TVSD**: structured overview allowing evaluation of design decisions, methods and validation per Table 5 categories; submitted by the handbook deadline | S 4.2.1, S 4.2.2 |
| TVSD must contain **three technical drawings (no renders): front, top, side, each with overall length, width, height annotated** | S 4.2.3 |
| Referenced evidence must be available at the event on request | S 4.2.5 |
| Judging = TVSD + questions + vehicle inspection; points deducted if the team cannot explain the engineering and construction | S 4.4.1–S 4.4.3 |
| Table 5 maxima: Overall Vehicle Concept 25, Software 10, Vehicle Performance 30, Mechanical / Structural 15, Tractive System / Powertrain 25, LV-Electrics / Electronics 15, Autonomous Functionality 15, Driver Interface 10, TVSD 5 (= 150) | S 4.5.2, S 4.5.3 |

Flag: Table 5 gives 15 points to Autonomous Functionality for CV / EV as well (S 4.1.3). A CV team without an autonomous system should treat those 15 points (and possibly part of Software 10) as at risk, and ask the organisers how they are judged for a non-DV car.

### 10.2 Data model (JSON, `statics/data/<season>/`, tracked in git)

```
event.json        {name, class:"CV", handbook:{url, version}, deadlines:[{id, deliverable, due (ISO + tz), rule}],
                   maxima:{BPP:75, CM:100, ED:150, source}, penalties:{late:"A 5.4.1 −10", deregister:"A 5.4.2 24 h"}}
deliverables.json [{id, discipline (BPP|CM|ED|General), type (BPEFS|CCBOM|SupportingMaterial|CostEmissionsExplanation|
                    TVSD|TVSD-Drawings|VSV|Changelog|Deck|Handouts), rule, owner, status
                    (todo|draft|review|submitted|correction-requested|accepted), file:{path, sha256, version},
                    submittedAt, correctionDue, frozenHash (S 3.3.6), checks:[{rule, text, pass, note}]}]
evidence.json     [{id, kind (mrsolve-run|revision|sensitivity|structure|aero|test-data|textbook|drawing|photo),
                    ref:{runId, stage, artifact, sha256}, snapshot:{key values copied at link time},
                    stale (computed: ref run superseded on main or hash mismatch), source, addedBy}]
decisions.json    [{id, edCategory (Table 5 key), title, question, alternatives:[{name, P, sigma, evidenceId}],
                    chosen, rationale, deltaP:{realised, sigma, predicted, fidelity, evidenceId},
                    validation:{plan, status, result, evidenceId}, owner, tvsdSection, judgeQuestions:[…]}]
ccbom.json        {systems:[{name ("Chassis and Body"|"Grounded Low Voltage System"), assemblies:[{name (tool list),
                    subassemblies:[…], parts:[{name, made|bought, qty, materials:[{name, mass_kg, eurPerKg, co2ePerKg, src}],
                    processes:[{name, qty, unit, time_h, rateRef, co2e_kg}], fasteners:[…], tooling:[{name, cost, uses, co2e}],
                    overhead:[…], cost_EUR, co2e_kg, sourceRef:{runId, csvTag, csvName}}]}]}],
                   costModel:{machineRates[], wages[] (incl. overheads), exchangeRates[] (S 3.4.19),
                    emissionFactors[] (with source, S 3.6.3), transport[] (S 3.4.24)}, submitted:{sha256, date}}
bpp.json          {concept, vehicleLink:{component, evidenceId} (S 2.1.3), eligibility:[S 2.1.2 checks],
                   rubricSelfScore:{Table 4 key: {score, confidence}}, deepDive:{topic, published}, presenters[],
                   rehearsals:[{date, duration_s}], qaBank[], financials:{…}}
estimate.json     {static:{BPP, CM, ED (per category), confidence}, dynamicFromRun:{runId, P_capped, sigma}}
```

The evidence `ref` uses the same `(runId, stage, artifact, sha256)` key as the dashboard, so a decision card always resolves to the exact run record. When `main` moves, `stale` is set and the card shows "re-link to run …".

### 10.3 Engineering evidence from MRSolve

| Discipline | Generated from run records (read-only via `app/RunStore.m`) | Rules served |
|---|---|---|
| **ED decision cards** | Each accepted lineage commit becomes a draft decision: reason code, changed fields, realised ΔP ± σ, waterfall contributions, gates (Revisions payload). Top levers from `E.sens` become "why we prioritised X" cards (ΔP_typ, marginal-returns knee). Alternatives from aero-config comparison, pushrod vs pullrod, spring-index options. | S 4.2.1 (design decisions, methods, validation), S 4.4.3 |
| **ED validation** | Structure: per-part utilisation, fatigue D over the design life, FE K with its calibration factor vs the team's shell / solid FEA, modal margins. Aero: CFD targets vs (later) results. Kinematics: CAD round-trip diff. Test days: a `test-data` evidence kind (logged laps vs sim, correlation plots) to add as data arrives. | S 4.2.1, S 4.2.5 |
| **ED category mapping** | Concept (25): aero config choice, mass targets, robust P10 objective, rim / tyre choice. Performance (30): lap sim, kinematics, setup, MMM, sensitivities, Monte Carlo. Mechanical / Structural (15): 7b sizing, fatigue, kerb loads, triangulation. Powertrain (25): engine, gearing / driveline optimisation, diff tuning, launch / traction control. LV (15): LV system and ECU / dash. Driver interface (10): steering lock-to-lock, pedal box, seat, cockpit template. Software (10) and Autonomous (15): see the flag in §10.1. TVSD (5). | S 4.5.3 Table 5 |
| **TVSD drawings** | Stage X writes front / top / side vehicle drawings with overall L, W, H dimensioned (not renders). The app checks presence and the three dimensions. | S 4.2.3 |
| **C&M CCBOM (Chassis and Body)** | Canonical CSV MEMBER rows → tube SKU, cut length, mass (material); end conditions → notching / fishmouth count (process); bends (process); joints → weld length estimate (π·OD per joint per pass) and TIG time (process); TAB / GUSSET rows → plate parts (made); welding jig (tooling, S 3.4.14); bodywork / aero package masses from the aero block; seat; floor; firewall. Mass and dimensions come from 7b sized members, so the BOM matches the built car. | S 3.4.2, S 3.4.3, S 3.4.8, S 3.4.14, S 3.4.17 |
| **C&M CCBOM (Grounded LV System)** | Spec LV component rows (battery, ECU, dash, harness, switches, sensors, shifter actuation where electrical) with bought / made tags; harness length estimate from the layout. | S 3.4.6, S 3.4.10 |
| **C&M changelog** | BOM diff between the run frozen at CRD submission (`submitted.sha256`) and the current head run → changelog rows; the app blocks adding *missing* parts through the changelog. | S 3.3.2, S 3.3.6 |
| **C&M explanation file** | Cost model, machine rates, wages, exchange rates, emission factors with sources and transport legs, exported as tables for the PDF. | S 3.4.19–S 3.4.24, S 3.6 |
| **BPP** | Link the product to a specific team-designed component with its MRSolve evidence (e.g. a sized part, a tuned system), so the "derived from our prototype" slide has numbers behind it. | S 2.1.1, S 2.1.3 |

### 10.4 Pages

1. **Overview**: countdown to every deadline (from `event.json`), late-penalty and de-registration risk flags (A 5.4), the overall points estimate (static self-assessment + dynamic capped P ± σ from the head run) against 1000 and the FSAA26 CV winners, and a "points per hour of work" priority list (category max × gap ÷ remaining effort).
2. **Deliverables**: table / board of every deliverable with status, owner, file hash, rule checks (e.g. BPEFS is a PDF, TVSD has 3 dimensioned drawings, CRD frozen hash = presented hash), and correction-request timers (A 5.3.1).
3. **Engineering Design**: Table 5 matrix (category × evidence coverage, max points, self-score), decision cards with live ΔP evidence and stale flags, validation tracker, TVSD outline generator (sections per category with linked figures exported from the dashboard), and a judge Q&A bank per category.
4. **Cost & Manufacturing**: CCBOM tree for the two 2027 systems (generate / refresh from a run, then hand-edit with provenance), cost model editor, CO2e roll-up, make-or-buy notes, BOM diff → changelog, export in the website tool's import layout (CSV), checklists for the Supporting Material and Explanation files, Real Case prep notes.
5. **Business Plan**: S 2.1.2 eligibility checker (blocks the −15 penalty), Table 4 rubric self-score, BPEFS checklist, deck outline and rehearsal timer log (10 min), presenter list (S 2.2.4), Q&A bank, financial model inputs.
6. **Evidence library**: every linked artifact with its run, hash and stale status. One click opens the dashboard page that produced it.
7. **Settings**: event, deadlines (typed in from the Event Handbook, since the rules defer to it), maxima set, cost-model defaults.

Implementation: `statics/MRStatics.m` (uifigure) + `statics/model/*.m` (load / save JSON, validators, `ccbomFromRun`, `decisionsFromLineage`), sharing `app/RunStore.m` read-only. It never calls solvers. The same `test_viz_readonly` denylist covers `statics/`. The JSON files are the source of truth, so a later web view can read the same data.

---

## 11. Open questions for the user

1. **Event maxima for optimisation**: FS 2027 Table 1 (accel 50, skidpad 50, endurance 250, efficiency 75) or the FSAA 2026 CV distribution (75 / 75 / 325 / 100, `data/scoring/FSAA26_CV_Pmax.csv`)? The choice changes the optimiser's event weights, not only the reported points. Proposal: rank on the target event's set (FSAA), and report both.
2. **Autonomous Functionality (15) and Software (10)** in ED for a CV car without an AS: confirm with the organisers how a non-DV car is judged (S 4.1.3).
3. Delivery medium: MATLAB app only, or also an exported read-only HTML view of run records for team members without MATLAB? (AGENTS §13 left this open.) The run-record design supports both.
4. `frameViewTriangulation`: keep it in `rules/` (it is a rules check with library callers) rather than moving it to `viz/` as plan v2 says?

---

## 12. Skeleton files in this folder (drafts, never run)

| File | Purpose |
|---|---|
| `app/RunStore.m` | The single read-only reader (index, run.json, view payloads, lazy frames, job queue), memoised by file stamp |
| `app/MRSolve.m` | Thin shell: run A / B pickers, banner from `run.json`, lazy page build and render-on-run-change |
| `app/pages/pageLap.m` | Example page (Lap & events): reads `s8_score` / `s2_ctx` payloads only |
| `viz/app/vizDecisionImpact.m` | ΔP per typical change, ±2σ, unresolved and out-of-range marking (§6.2) |
| `tests/app/test_viz_readonly.m` | Rule V lint over `app/`, `viz/`, `statics/` (legacy app reported, not failed, until M7) |
| `statics/model/staticsDefaults.m` | FS 2027 static-discipline structure with rule cites (Tables 4 and 5, S 3.7.2, S 3.4.6, A 5 penalties) |
