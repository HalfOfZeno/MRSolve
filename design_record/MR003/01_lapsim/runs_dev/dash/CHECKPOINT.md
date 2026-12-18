# Dashboard IE + aero panels: checkpoint (18 Nov 2026, paused on request)

Status: investigation finished, NO deliverable code written yet. Nothing outside `runs\_dev\dash\` was touched.

## What the dashboard is (found)
- Implemented, not design-only. Entry `app\MRSolve.m` (classdef, uifigure shell, left nav, run A / B pickers), reader `app\RunStore.m`, pages `app\pages\page<Key>.m`.
- Page interface: `P = page<Key>(parent)` returns `struct('title', .., 'render', @render, 'ui', ui)`; `render(store, runA, runB)`; data only through `[V, st] = store.view(runId, stageName)`.
- Registration: `MRSolve.PAGES / TITLES / MILESTONE / IMPLEMENTED` constants (IMPLEMENTED now = Runs, Mass, Lap, Robustness; 'Aero' exists as a pending key, milestone M6; no intake/exhaust key).
- View payloads: `solveline\stageViews.m` registry -> `solveline\views\view<Stage>.m` (V.schema integer, pure reshaping). Stages: `solveline\stages\stage<X>.m`, contract in `runSolveline.m` header (def = stageX(): name, deps, needs, options, inputs, gate, summary). Custom registry via `opts.registry`, custom run root via `opts.root`.
- Rule V lint (`tests\app\test_viz_readonly.m`): no load / readtable / save / fopen and no solver names in `app\`, `viz\`, `solveline\views\`. So file reading must live in the stage.
- Style of the new pages: light theme, uigridlayout, note label on top, uitabgroup of uiaxes, uitable below; blue [0.20 0.45 0.75], orange [0.85 0.45 0.15], grey context (this pair passes the colour-blind check; `vizColors` front/rear also blue/amber).
- `setup.m` keeps `runs\` off the path, so shadow code here is not picked up by other sessions.

## Plan (agreed with myself, not started)
Shadow tree under `runs\_dev\dash\code\` mirroring repo paths:
- `solveline\stages\stageIntakeExhaust.m`, `stageAeroPackage.m` (read the source files)
- `solveline\views\viewIntakeExhaust.m`, `viewAeroPackage.m`
- `app\pages\pageIntakeExhaust.m` (new key 'IntakeExhaust', title 'Intake & exhaust'), `pageAero.m`
- `viz\app\vizIeLayout.m`, `vizIeMargins.m`, `vizAeroMap.m`, `vizAeroConfigs.m`, `vizAeroSplit.m`, `vizAeroSide.m`
- `test\MRSolveDash.m` (copy of MRSolve.m with the patch), `dashStages.m` (registry, solveline 'intent'), `dashBuildRun.m` (runSolveline with `root = runs\_dev\dash\root`, spec struct id 'MR003A', then write `<key>.view.mat`), `dashLaunch.m`, `dashSnapshots.m`
- `snapshots\*.png`, copies to `C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\dash\`, `MERGE_NOTES.md`
Merge patch to write up: MRSolve.m PAGES/TITLES/MILESTONE/IMPLEMENTED lines; two rows in `stageViews.m`; two rows in `solvelineStages.m` (proposed in 'evaluate').

## Data findings to reuse
- `r6_inputs.mat`: `ko5.ie` (22 items as briefed), `ko5.cloud` 22360 x 3, `I5.S` stations (`S.mh.topSurf = [1218.1 1322.5]`, `S.post.x = 1720`, `S.post.zTop = 722.9`), `aeroO` (FW mounts BT/BB at X -564.4, Y 220; RW mounts PT/PM; `c = [-532 154 1808 908]`, meaning unconfirmed).
- `ie_revG_plenum.mat`: `PG` 9385 x 3, box axes `ur`, `vr`; convex-hull volume 7.882 L (matches 7.88 L gross). Project PG on ur / vr / Y for the box sizes.
- `r6_final_clear.mat` -> `Rc.clear` (131 members: ieMargin_mm, ieCapsule) and `Rc.F` (X, E, D, lab). Stored values: CT-CU 22.1 (plenum), PM_-PT_ 5.3 (muffler), M1_-ME_ 6.8 (tail). Use it to cross-check recomputed per-item margins. Label map CSV -> table: `_L` -> '', `_R` -> `_`.
- DISCREPANCY to report: these margins come from `runs\_dev\frame\bfeR3Solve.m` line 57-58, i.e. after 15 mm + 3.2 mm (intake) / 4.0 mm (exhaust), not "15 + 2" (17 mm is the engine clearance).
- Surface envelope: `rules\surfaceEnvelope.m` (`SE.dist`) exists; still to test whether it or the 2-D line (1218.1, 1322.5)-(1720.0, 735.6) reproduces 253 / 211 / 196 / 224 mm and lowest intake Z 523.
- Skeleton CSV rows: META, PARAM (WHEELBASE 1550, TYRE_OD 511.664, TYRE_RL 255.832), POINT, MEMBER, HOOP (control points with bend radii), TAB, GUSSET. META wing_loads "FW 1670 N on BT/BB; RW 1229 N on PT/PM".
- Aero: index CSV keys config (full / wings / front), hFW0_mm 90..120, FW_hole / RW_hole L M H, plus cfdFactor 0.8 +- 0.1, yaw factors, source text (undertray NOT modelled, constants ClA 1.90 CdA 0.16). Map grid hF 0..60, hR 15..80. `aeroMapFamily` + `aeroMapSelect` do the loading (call them in the stage). `score_revA.mat` -> table `T` (12 rows: aero, uncapped, capped, barF, barR; per-event columns are NaN). `score_MR003A_estimate.txt` has 3 rows (B / C / D).
- FS 2027 T 8.2 box numbers exist only as coded in `aero\designAero.m` lines 90-100 (700 mm ahead, 250 mm behind, rear max height 1100).
- AVL decks `runs\_dev\avl\*.avl`: FW chord 0.400, span 1.430; RW chord 0.600, span 1.390 (cross-check cases; differ slightly from the briefed 1420 / 660).

## Not available
- No Projects tool in this session: rev F / rev G IE docs, `aero_map_MR003_revA.md`, `MR003_aero_r1.md`, `MR003_aero_hardpoints_r1.csv`, `MR003_frame_r6_status.md` could not be read. On disk only IE rev B / rev C docs (`proposals\ie_revB`, `ie_revC`) carry the tuning intent (runner 200 mm -> 10 550-11 600 rpm, 230 reserve, plenum 6.0 L net, primaries 345 mm equal length 4-2-1 pairs 1-4 / 2-3, muffler 125 x 300). Wing geometry will be taken from the brief and labelled so; RW chord orientation unknown, so do not draw it as a horizontal 660 mm chord (it would cross the 250 mm rear limit).

## MATLAB queue
- Alive at pause (pid 25580), commands d001-d006 done, `in\` empty. Next command name: d007. Batch instance has ShowFigureWindows = 1, so hidden uifigure should work; exportapp untested.
- d001 unzipped `aero_map_MR003_revA.zip` into `_ref\` (CSV only, no docs); d006 removed that scratch folder.

## Next steps, in order
1. Write `stageIntakeExhaust.m` + `viewIntakeExhaust.m`; run; check against Rc.clear, the envelope depths and Z 523.
2. Write IE viz + page; snapshot; look; fix.
3. Write `stageAeroPackage.m` + view + viz + page; snapshot; look; fix.
4. `MRSolveDash.m`, registry, build run under `runs\_dev\dash\root`, launcher; try exportapp per page.
5. Copy PNGs to `_claude_view\dash\`; write `MERGE_NOTES.md`; hand back.
