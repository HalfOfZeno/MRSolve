# MRSolve dashboard for MR003A - pause notes (20 Nov 2026, 02:30 Dubai; lap-viz task added 09:00 Dubai)

## STATE 20 Nov 16:15 Dubai - Mass page shows MR003A (job m001 = mass_01.m, passed, installed)
- Run 20261120T120549_01dd3f (import2; layoutMass = stageImportCarMass). Launch: `cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; app = MRSolve([], '20261120T120549_01dd3f'); app.show('Mass');`
- Page uses the SCORED car: 310.58 kg with driver, front 38.7 %, CG z 300 mm, frame 31.91 kg (29.99 + 1.92), K 922.7; flags MISMATCH vs r63b.car 320.76 kg and the uprights note 320.8 kg.
- Backup of the replaced files: backup_20261120T160535\ (earlier install: backup_20261120T152347\). tests\app 50 passed, 0 failed, 2 filtered.

## STATE 20 Nov ~15:45 Dubai (superseded: i001 installed and passed at 15:30)
- g001 done, all checks pass (shadow code first): run 20261120T100531_6178e2; demo window open with
  `start "MRSolve demo MR003A" matlab -nosplash -r "cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash2\code', '-begin'); app = MRSolve([], '20261120T100531_6178e2');"`
- New score RB on r6.3b (31.912 kg, K 922.7): 575.00 capped / 605.794 uncapped / FSG 413.571; times 3.824 4.779 69.095 66.895 s (g001_A_totals.txt).
- i001 (install_01.m, user approval relayed by the coordinator) is RUNNING in the dash2 queue (pid 21640), waiting for the mhb queue (pid 15560, e034 stuck, needs the user to end it in Task Manager).
  It starts by itself when runs\_dev\mhb\mrq\heartbeat.txt reads idle / stopped and mhb\mrq\in is empty; gives up (installs nothing) after 3 h (about 17:15 Dubai).
  Then: backup_<time>\ of every replaced file, install 15 files, tests\app + page checks on the tracked code, restore on any failure, tracked demo window, queue stops. Result: mrq\out\i001.txt.

## LIVE DEMO build (prepared 20 Nov ~13:30 Dubai, no MATLAB used): waiting for the lead's go
- On go: start the dash2 queue (launch_mrq_dash2.bat), copy `go_01.m` to `mrq\in\g001.m`, read `mrq\out\g001.txt` (~15 min: trace job ~6 min, tests ~6 min). It stops the queue itself.
- go_01 does: A `lap\job_lap_traces.m` (re-scores revA and RB, stops if the totals / times differ from c050 / e020; writes `lap\MR003A_traces_dash.mat` + `lap\csv\`; the other agent's `MR003A_traces.mat` (job mhb e022, other layout) is not used);
  B shadow tests of the new code in `code_demo\`; C install only if B passes (snapshots `snapshots\*.before_demo`; pageLap.m is TRACKED and replaced; MRSolve IMPLEMENTED + 'Car'; stageViews + lapTraces, designRecords);
  D rev H capsules -> `mr003a_ie_revH_inputs.mat`; E run `import2` (score = RB S, lapTraces, designRecords; r6.3b skeleton for aero / IE / corners with fallback to r6.2); F tests\app; G every page hidden; H opens the lead's window.
- New code in `code\`: pageLap.m (telemetry tab), pageCar.m, stageLapTraces.m, stageImportScoreMat.m, stageDesignRecords.m, viewLapTraces.m, viewDesignRecords.m, importStages.m (import2), test_page_lap_telemetry.m, test_page_car.m, test_import_stages.m.
- Records for the Car page copied to `OneDrive\...\_claude_view\MR003_demo_records\` (aero rev B, IE rev H, cockpit, corners CAD + parts list, more parts). Demo script: `DEMO_SCRIPT.md` here and in that folder.
- Update (coordinator, same day): Structure page now takes `runs\_dev\frame2\r6p3b_final.mat` (struct r63b, r62 fields, being written by the MATLAB agent) with the r6.3b skeleton and tabs_r6p3b; only if the file is missing at run time does it keep the r6.2 record (with its own r6.2 label; go_01 reports it).
  The run's score / lap traces are car `RB_r6p3b` = aero RB with the r6.3b frame mass (tubeKg + 0.08 x hot) and K (R.K) from that record (or the skeleton META if the file is missing): a NEW score, printed in g001.txt. revA and RB (r6.2) reproduction checks unchanged.
- r63b written (coordinator): stageFrameStructure (code\ copy) now takes a record without split / warn / views / pickupTest / o.fail / o.worst (counted from its own strength table, tagged), strain-energy columns that a members table lacks stay NaN;
  test_page_structure gains testRealFrameRecordR63b (gate + cross-checks, 14 cases, element masses = tubeKg, K = R.K / Rn.K, hot ends, page renders every colour mode); go_01 B runs it, C installs stageFrameStructure + the test.
  job_lap_traces reads r63b and STOPS unless it gives the stated scorer inputs: frame 31.912 kg (tubeKg + 0.08 x hot), K 922.7 (R.K, front bosses pinned).
- The OneDrive copy `_claude_view\MR003_demo_records\DEMO_SCRIPT.md` is the FIRST version (overwrite was refused); the current script is `runs\_dev\dash2\DEMO_SCRIPT.md` and /mnt/user-data/outputs/MR003_demo/DEMO_SCRIPT.md.

## Lap-time viz task (paused 20 Nov ~09:00 Dubai, RAM needed by another agent)
- Done: found the r6.2 score job = `runs\_dev\mrq\done\c050.m` (score part; NOT c054/c055, which are skeleton gusset jobs), context `data\scoring\FS2027_ctx_v2c.mat`.
  The suite already has `scoring\fsLapTraces.m` (scorer laps WITH telemetry: s V t rpm gear throttle ...; AX + EN courses); accel / skidpad come from `tracks_fsae` + `lap_sim` as in `scoring\private\fsEventTimesQSS.m`.
- Job `runs\_dev\dash2\mrq\done\w003.m` (queue pid 26260): re-scores c050's car with `fsScoreCar(c2, ctx, 'qss')`, prints MATCHES 0/1 against 574.96 / 604.69 and times 3.814 / 4.783 / 69.149 / 66.953,
  saves `runs\_dev\dash2\lap\MR003A_r6p2_score.mat`, and only if it matches runs fsLapTraces + accel / skidpad and saves `runs\_dev\dash2\lap\MR003A_r6p2_laps.mat`. Result: `runs\_dev\dash2\mrq\out\w003.txt` (read it first).
  It was mid-run at the pause; the stop job `zstop` runs after it (the queue cannot stop inside a job).
- NOT done: stage `lapTraces` (import of the laps .mat) + view + Lap-page telemetry tab with a test; PNGs (track maps by speed, speed / gear vs distance, g-g, event table) and CSVs to /mnt/user-data/outputs/MR003_lap_viz/.
  Time lost per corner / segment: the suite has no such output (lap_sim gives traces only); not started.
- w003 RESULT: re-score MATCHES (574.96 capped / 604.69 uncapped / stretch 412.63; times 3.814 4.783 69.149 66.953; bars [700 125]; 121 s); saved `lap\MR003A_r6p2_score.mat` (S, c2, ctx).
  fsLapTraces ran (14 s; AX / EN lap times equal S.timesRaw exactly) but the job then stopped on the accel / skidpad step: `fsApplyScoringConventions` is a PRIVATE scoring function,
  so the laps .mat was NOT written. Queue stopped (heartbeat `stopped 08:56:17 pid 26260`).
- Next: one job: load lap\MR003A_r6p2_score.mat; L = fsLapTraces(c2, ctx, S); accel / skidpad with `ft = tracks_fsae(c2.sim.mesh_m, L.veh)` and `lap_sim(ft.accel / ft.skidpad, L.veh, L.ggv, c2.sim.n_loops)`,
  accepted only if their lap times equal S.timesRaw.accel_s / .skidpad_s; save laps .mat + CSVs; then stage / view / page tab / test / PNGs as listed above.

## State
- Run for the dashboard: `20261119T221317_041378` in `runs\` (spec MR003A, solveline `import`, registry `importStages`, 7 of 7 stages done).
  Launch: `cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; app = MRSolve([], '20261119T221317_041378');` (it is also the newest run, so `app = MRSolve` opens it).
- Pages that render data for it (hidden window, component tree checked): Runs, Corners, Mass, Aero, IntakeExhaust, Lap, Structure, Export.
  Robustness is empty with the note "Stage monteCarlo: unknown-stage" (no Monte Carlo / sensitivities exist for MR003A).
- Installed 20 Nov (all untracked new files): `app\pages\pageStructure.m pageCorners.m pageExport.m`; `solveline\views\viewFrameStructure.m viewCornersPack.m viewCadPackage.m`;
  `solveline\stages\stageFrameStructure.m stageCornersPack.m stageCadPackage.m stageImportLayoutMass.m stageImportScore.m`; `solveline\importStages.m slSkeletonRead.m slMdRead.m`;
  `tests\app\test_page_structure.m test_page_corners.m test_page_export.m test_import_stages.m appPagesFixture.m`. Development copies: `runs\_dev\dash2\code\`.
- Tracked files edited: `app\MRSolve.m` (IMPLEMENTED now Runs, Corners, Mass, Aero, IntakeExhaust, Lap, Structure, Robustness, Export) and `solveline\stageViews.m` (three view rows).
  Copies from before the install: `runs\_dev\dash2\snapshots\*.before_install`. `solveline\solvelineStages.m` was NOT touched (its earlier uncommitted edit is kept). No commit.
- Tests after the install (`runtests tests\app`, job v011): 39 passed, 0 failed, 2 filtered by their own assumptions (test_app_design_page: no frame model in the design folder;
  test_app_smoke: needs an interactive desktop). test_viz_readonly passes. New: test_import_stages 3, test_page_structure 7, test_page_corners 5, test_page_export 5.
- Queue instance `runs\_dev\dash2\mrq` (pid 8696) stopped by job v012. The hung instance pid 14028 (`runs\_dev\dash\mrq`, heartbeat "busy ... t002") was not started here and was left alone.
- Dashboard windows opened for the lead (own MATLAB each, left open): 02:06 on run `20261119T220345_e826f7` (opened before the install: Structure / Corners / Export show "pending" there),
  02:25 on run `20261119T221317_041378` (all pages; launched after the install, window itself not inspected).
- Queue heartbeat: `stopped 20-Nov-2026 02:26:56 pid 8696 done 12`. No job is running.

## What the run holds (every number comes from a file; nothing was re-solved)
- layoutMass: output of run `20261116T223158_9ca398` re-published unchanged. That layout (L04B) was made on spec MR002G and failed its own gate (3 rule / packaging rows with tolerance);
  the Mass page therefore shows MR002G-on-L04B masses (307.76 kg, frame row 35.5 kg, K 795), NOT the MR003A final (310.15 kg, frame 31.48 kg, K 777).
- score: text record `runs\_dev\cadpack\score_MR003A_r6p2_both.txt` (574.96 capped / 604.69 uncapped). Per-course results, bar box, calibration scale, efficiency are not in the record and are shown empty.
- aeroPackage: stage evaluated on the r6.2 skeleton (15 s). intakeExhaust: stage evaluated on the r6.2 skeleton with the rev G capsules (see below).
- frameStructure: `runs\_dev\frame2\r6p2_final.mat` + `runs\_dev\cadpack\frame, tabs_r6p2, engine_diff`: 101 elements, 14 load cases, 0 failing members, worst utilG 0.902, K 777.2 / 653.7 N m/deg, tubes 29.24 kg, total 31.48 kg.
- cornersPack: `runs\_dev\cadpack\actuation\hp_F04G_R05B.mat`, `verify.mat`: F04G + R05B.
- cadPackage: manifest of `C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package` (22 files, index `0_README_index.md`, 16 numbered flags, 21 of 21 compared files equal `runs\_dev\cadpack`).

## Open points for the lead
1. THREE intake / exhaust capsule sets exist. `runs\_dev\frame2\r6_inputs.mat` (18 Nov) and the set stored in the frame r6.2 record (`r62.I.ie`) have the muffler at the old height and the long outlet;
   `runs\_dev\cadpack\ie_aero\ie_revG.mat` (19 Nov, rev G) has the muffler axis 30 mm higher, the outlet shortened and the tail blended. The frame r6.2 record was therefore not checked against rev G.
   The dashboard run uses rev G (`runs\_dev\dash2\mr003a_ie_revG_inputs.mat` = rev G capsules + engine cloud and stations of the r6.2 record). Tightest margin on r6.2 is the same with both sets: +2.1 mm, muffler to PM_R-PT_R.
2. Three import runs for MR003A are in `runs\`: `..._e826f7` (4 stages, pre-rev-G capsules), `..._3bfaa3` (7 stages, but cadPackage read the working folder `runs\_dev\cadpack`, no index), `..._041378` (the one to use). None deleted.
3. stageFrameStructure needs `bfeBuild` (shadow frame tools, `runs\_dev\frame` / `frame2`) on the path to MAKE a run; reading the run in the dashboard does not. Its real-record test skips without it.

## Next steps
1. Robustness for MR003A needs a real monteCarlo / sensitivities run on an MR003A spec (not done; nothing to import).
2. Decide open point 1 (which capsule set is the car's) and, if wanted, a layoutMass output for MR003A itself instead of the MR002G layout import.
3. Pages still pending in the shell: Car, Setup, Revisions. `docs\refactor\dashboard_DESIGN.md` was not updated for the import solveline and the three new pages.
4. Optional: promote the shadow inputs (`runs\_dev\frame2`, `runs\_dev\cadpack`) to `data\car\MR003` so the import stage defaults stop pointing into `runs\_dev`.
