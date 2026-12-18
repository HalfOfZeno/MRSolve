# MR003 design record r01 (08_design_record)

Built 6 Dec 2026 from the frozen MR003 state (design freeze 23 Nov 2026). Every file here is a **copy**; no original was moved or changed. Source paths are in `_copied_manifest.csv`.

## Start here
- `MR003-ADM-DESIGNRECORD-INDEX-r01.csv`: one row per simulation or analysis output that fed the design (lap sims, scoring runs, AVL runs, aero maps, FE, topology, kinematics, MC / sensitivity, CFD prep, compliance). Columns: id (JOBMAP eNNN alias or DR-NNN), subsystem, kind, date, inputs, key result, source path, archive path.
- `13_theory/MR003_CAD/MR003_THEORY_AND_METHODS.md`: the math behind every model.
- `12_figures/`: design-process figures (a–g) made from the archived data.
- The Claude Doc "MR003 design record" carries the math, the key results and the figures in one place.

## Layout
| Folder | What |
|---|---|
| 01_lapsim | QSS lap-sim jobs and traces: `runs_dev/dash`, `dash2`, `dash3` (e133–e147 scripts, `MR003_d2_traces_dash.mat`, `MR003_d2_car.mat`, `d2data.mat`), `04_sim/lapsim`, `04_sim/setup`, the render drive lap |
| 02_scoring | MRSolve run records (`run_records/<runId>/run.json`, 71 runs), mrq queue logs (`runs_dev/mhb_mrq/out/eNNN.txt`), PERF_001 close-out |
| 03_aero_avl | AVL 3.52 decks and outputs (`runs_dev/avl`, .avl/.cmd/.log/.ft), aero map families (`aero_revA`, `aero_r3`, `aero_r4`, `a2`, `aero2`, `aeroP1`), `MR003_CAD/aero` |
| 04_powertrain_ie | intake / exhaust studies (`ie2`, `turbo`, `MR003_CAD/ie`), gearing tables (`04_sim/gearing`), IE / FUEL / COL close-out notes, radiator |
| 05_mass_layout_opt | mass and layout optimization (`mass`, `novel`, `amr`, `revC`) |
| 06_suspension_kin | kinematics and actuation (`body`, `pullrod`, `pushup`, `rearact*`, `steer`, `MR003_CAD/susp_r2`, `susp_kin.csv`) |
| 07_frame_fe | frame beam FE (`mhb`, `mhb/final` e049–e062, `frame`, `frame2`, `hosts*`, `tube125*`), FRM_007 / FRM_008 / FRM_g7 / FRM_g8 (incl. `fe_r6p3g8.zip`), frame skeletons r6.3b–g8 |
| 08_components_topo_fe | topology (carrier plates DRV_003, uprights r1 SolidWorks configs), component FE (uprights r2, S1 swan neck, IA) |
| 09_mc_sensitivity | MC samples, variance share, tornado (`04_sim/mc`), `mhb/rad` jobs (MC, d2 score, CoP, ride-height, mass roll-ups, radiator) |
| 10_cfd | CFD geometry r1 and package r02 (no solved CFD exists) |
| 11_compliance | compliance workbooks r01 / r02, rules audit r3b, RULES_004 close-out, open items r04, register r05 |
| 12_figures | new figures a–f, `g_topology/` (existing topology / FE images), `existing/` (deck and close-out figures) |
| 13_theory | theory and methods, onboarding, JOBMAP, CODEMAP, FILEMAP, handoffs |
| _build | the scripts that built this archive (copy, index, figures) |

In each subfolder, `_code/` holds the MATLAB (.m) and Python (.py) scripts that produced the results, mirrored by source folder.

## Rules used
- Copied: csv, json, txt, md, png, xlsx, mat, AVL .avl / .run / .st / .fs / .dat / .cmd / .log / .ft, named FE / CFD zips; .m and .py into `_code`.
- Not copied: CAD (.step, .SLDPRT, .SLDASM), renders, files over 100 MB, solver temp and backups (SolidWorks LoadCaseManager / GGD folders, `_cache`, `backup_*`, `_parked`). They are listed by path in `_skipped_index.csv`.
- Not copied: `runs\_dev\mex`, `cadpack`, `sw` (compiled helpers and CAD export packs, not results).

## Tags
[S] sourced, [C] computed, [A] assumed, as in the source files. The headline score is car d2, model B, 13/52: 572.07 / 600.40 / 409.19 (capped / uncapped / FSG) [C e147]. The d3 re-score is pending.

## Figures
| File | Shows | Data |
|---|---|---|
| a1_lap_speed_gear.png | speed and gear vs distance, autocross fsg2023_layout | `01_lapsim/runs_dev/dash3/MR003_d2_traces_dash.mat` |
| a2_gg.png | g-g diagram, all AX / EN courses | same |
| b_points_event_modelAB.png | points per event (model A) and totals model A vs B | e137 F01 CSV, e147 FloorGearSweep CSV |
| c_aero_map_avl.png | ClA / CdA / CoP vs ride height; FW ground enhancement ours vs AVL | e135 map slices; AVL C_fw_h*.ft; AVL cross-check r0 |
| d_torque_gearing.png | restricted torque (base / tuned) and final-drive sweep | e137 F08, e147 |
| e_frame_evolution.png | tube mass and torsional stiffness r5a → r6.3g8 | skeleton META rows, e062, FRM_008, g8 note (r4 not on disk) |
| f_mc_tornado.png | MC score distribution and uncapped tornado | e134 samples (e145 statistics), e136 |
| g_topology/ | carrier-plate SIMP, upright design space, S1, uprights r2, FRM_007 utilization | existing PNGs |

## r02 additions (6 Dec 2026)
- `12_figures/gallery/<subsystem>/`: 105 design visualizations that were not yet in r01 (CAD-audit figures, carrier-plate topology views, cadpack images, detail views, CAD stills / screenshots, render videos and 3 sample frames per 23 Nov animation). Copies only.
- `12_figures/MR003-ADM-FIGINDEX-DATA-r01.csv`: one row per unique figure (214, deduplicated by md5): id, subsystem, what it shows, source simulation / job, date, archive path, source path.
- Zip: `MR003_design_record_r02.zip` (r01 kept).
