# MRSolve refactor: handoff status for a fresh chat (8 Nov 2026, end of session)

Read this whole file before touching the repo. It is written for an agent that starts with only the FSAE project
context (FS 2027 rules in `Rules/FS_Rules_2027_v1.0.txt`, the textbooks under `Textbooks/`, the MR002F docs).

## 0. What this work is
SimSuite (the team's MATLAB vehicle-simulation suite) is being refactored into **MRSolve**: one declarative car spec per
car, one scoring function on FS 2027 rules, "solvelines" (staged, cached, recorded runs), a job-queue worker, a new
dashboard and a separate static-events app. The user's standing rule: **never refactor out anything that can improve the
car** -- MRSolve must end more complete, robust, accurate and efficient than SimSuite. Features worth adding get added.

- **Plan of record:** Claude Doc "SimSuite Refactor: Codebase Map and Audit" -- https://claude.ai/artifact/BdH2jt6MUPFigj9KifoCyG
  (docs container `560c0a88-e2fb-47b6-815c-3c99b2e50ffb`). Sections that matter: "Refactor plan v2", "Decisions in chat
  (8 Nov)", "Directions from 8 Nov (afternoon)", "Textbook review (8 Nov)" (23 adopted items). Read its comments too.
- **Repo:** `C:\Users\yoges\Documents\FSAE_SimSuite` on the user's laptop, branch **`refactor/mrsolve`**. `main` is
  untouched. Tag `refactor-baseline` = the pre-refactor state (everything archived/untracked is recoverable there).
- **Repo copy of this file:** `docs/refactor/STATUS.md` (same text). Design docs: `docs/refactor/dashboard_AUDIT.md`,
  `docs/refactor/dashboard_DESIGN.md`.

## 1. How to work with the user (standing instructions)
- **Usage-aware pacing.** The user is near the weekly usage limit. Track everything; **stop after each significant
  chunk is complete and committed, report, and wait for the user's OK before the next one**, stating an approximate
  usage cost (small / medium / large) for the next chunk. If usage runs short, pause gracefully at a committed state.
- Bring decisions as **chat choices with enough context** (AskUserQuestion), not open questions.
- Archive unused code (`archive/`), untrack unused reports; never delete work outright.
- Reference the textbooks for any model you build (Heissing "Chassis Handbook", Smith "Engineer/Prepare/Tune to Win",
  Guiggiani, Katz, Milliken RCVD where available) and cite section/equation in the code header.
- Teach while doing: short engineering context with each change (theory, what changed, why). Casual but precise tone,
  no filler. "MTT:" prefix from the user = minimal-token answer.
- Use parallel subagents for independent chunks when the user asks for speed (they did for this refactor).
- Periodic short progress updates; keep checking progress against the plan.
- Doc comments: do not @-mention Claude in replies.

## 2. Tooling notes (learned the hard way)
- The laptop is reached through the device bridge: a **MATLAB MCP** (`evaluate_matlab_code`) and a Linux shell
  (`device_bash`, repo mounted at `$HOME/mnt/FSAE_SimSuite`). The shell **cannot delete** in connected folders
  (extract archives with `tar xzf X --overwrite`). Files can only be committed from the cloud workspace into connected
  folders (the repo is one; `Downloads` root is not).
- **~60 s limit per MATLAB MCP call.** Never run long tests interactively (it blocks and can kill the session). Use
  `runTestsInBackground(subsetCellOrFolder, outName)` -> `tests/results/<outName>.log` while running, `<outName>.txt`
  when done; `runInBackground('script.m', outName)` for arbitrary scripts. Poll with device_bash.
- After a MATLAB session restart: `cd` to the repo and run `setup` first (path is lost).
- Git runs through MATLAB `system('git ...')` (no git on the Linux side). Write commit messages to a temp file and use
  `git commit -F`. End every commit message with:
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>` and `Claude-Session: <session url>`.
- `tests/results/`, `*.log`, `/jobs/`, `/runs/**` (except `runs/*/run.json`), `/runs/_cache/` are gitignored.
- The 7-DOF transient uses a MEX (`transientStep_mex`, built by `transientCompile`, MATLAB Coder). Any change to
  `transientDerivs`, `tireForces` or the model struct needs a rebuild; a stale MEX was the cause of a 53-vs-58 tyre
  field error earlier. If the .mexw64 is locked, rename it then rebuild.
- `test_fsScoreCar/testNoFilesystemSideEffects` snapshots repo files: run it **alone**, with no other job editing files.
- Untracked folder `Claude outputs/` in the repo root holds a copy of the aero research doc; leave it or ask.

## 3. Committed on `refactor/mrsolve` (newest last)
| commit | content | verified |
|---|---|---|
| 67d85d1 | 432 unused sprint files -> `archive/sprints_2026-11` | tests 343/6/1 vs baseline 342/7/2 (same old failures) |
| 1245d56 | 1,079 unused report files untracked (~173 MB, kept at tag); fixtures -> `tests/fixtures` | legacy score 368.2661 exact |
| 66d88b1 | **Step 1**: `scoring/fsScoreCar` + sealed FS 2027 scoring context; `data/scoring` (FSAA26 CV, FSG26 EV results, Tmin/Pmax CSVs) | 11/11, legacy bit-for-bit |
| 80fd5ca | Real track library `data/tracks` (30 courses, 8 tier A), `track/real` loaders, `tools/tracks` parsers | all 30 run in lap_sim |
| c89e564 | `docs/refactor` dashboard AUDIT + DESIGN | - |
| cf7eb8f | **Step 1b** (FSAA CV scoring, ctx v2) + **Step 3** (`car/specs/MR002F.m`, `car/buildCar.m`) | test_fsScoreCar 10/10 clean rerun; buildCar == old chain (0 diffs), 368.266106 bit-for-bit, 6/6 |
| 368642f | Track generator recalibrated to FS 2027 + real courses | 56/56 (track folder, ruleTracks, racing_line, solver_physics) |
| (latest; `git log -1`) | **Step 4** solveline + run records + stage cache + job-queue worker; this STATUS file; staged archives | 27/27 (§4) |

### What each piece does (engineering summary)
- **Scoring (Step 1/1b).** `S = fsScoreCar(car, ctx, opts)`; fidelity `'legacy'` (reproduces the old robustPoints
  number exactly) or `'qss'` (one deterministic QSS solve). Context `FS2027_ctx_v2` (`buildScoringContext`) seals the
  course ensemble (50/50 real tier-A + generated), Tmin and Pmax, and is hashed (`scoringContextHash`, v2 hash
  62f7d36ada87f803). Default `TminSource 'FSAA26-CV'`: Tmin from the FSAA 2026 CV winners, transferred to each course
  by reference-car speed: `vWin(X) = vAnchor * vRef(X) / vRefPool`, `Tmin(X) = L(X) / vWin(X)` (`fsTminTransfer`),
  AX ratio 0.99. `'legacy-FSG26-scaled'` kept. Pmax from FSAA26 CV (`FSAA26_CV_Pmax.csv`: BP 75, Cost 100, Design 150,
  Skid 75, Accel 75, AX 100, Endurance 325, Efficiency 100); FS 2027 Table 1 values are the fallback. FSG26 EV Tmin is
  the "stretch" target. Analogy: the context is a sealed exam paper -- every car sits the same one, and its hash
  proves it.
- **Car spec (Step 3).** `car = buildCar('MR002F')` reads `car/specs/MR002F.m` (a flat list of path = value overrides on
  `carDefault`, plus hardpoint CSVs in `data/car/MR002F/`) and records a `specHash`. Replaces the old chain of
  sprint scripts that each patched the car. Naming: cars `MR###<letter>`; solves `F/R + number + letter + _reason`;
  lineage like git (main = MR002F).
- **Generator.** `generateRuleTrack` now has hairpins (150-200 deg turnarounds), <= 2 slaloms, FS 2027 D 6.1 / D 7.1
  80 m straights, width 3.0 m, `calibrate=false` default (courses are not tuned to the car), ruleset `'FS2027'`
  default with `'FSAE-legacy'` kept. All 16 feature statistics fall inside the real courses' p10-p90.
- **Track library.** `[tracks, w] = real_track_set(fullfile(root,'data','tracks'), 'endurance')`. Tiers A (scoring),
  B (half weight / sensitivity), X (not scoring: driverless loops, non-FS courses). See `data/tracks/README.md`.

## 4. Step 4: solveline (state at hand-off)
Files: `solveline/*` (`runSolveline`, `solvelineStages`, `stages/stageScore`, `stages/stageNotImplemented`,
`runRecord{Create,Stage,Write,Read,Validate}`, `stageCache`, `submitJob`, `jobStatus`, `cancelJob`,
`worker/mrsolveWorker`, `slHeartbeatLoop`, `stopWorker`, helpers `sl*`), `tests/solveline/test_runSolveline.m`,
`tests/solveline/long/test_stageScore_MR002F.m`, `tests/solveline/toy/*`; `setup.m` excludes `runs/` and `jobs/` from
the path; `.gitignore` block "MRSolve Step 4".

Use: `[run, out] = runSolveline('MR002F', 'derive', struct('stages', {{'score'}}))`. Solvelines: derive | evaluate |
export | visualize. Each stage's output is cached by `code hash (stage file + deps) + input hash`, so a re-run with
unchanged code and inputs is a cache hit (< 60 s, fits one MCP call). Every run writes `runs/<id>/run.json`
(schema `mrsolve.run/1`, tracked in git so results are auditable). Long jobs go through the queue: `submitJob` ->
`mrsolveWorker` (persistent parpool, separate MATLAB) -> `jobStatus` -- this is the answer to the 60 s MCP limit.
Only the `score` stage is implemented; the other stages are `stageNotImplemented` stubs to be filled in Step 2/5.

First verification (before the fix below): 26 pass, 0 fail, 1 incomplete (`testWorkerJobOnRealStage` needs
`data/scoring/FS2027_ctx_v2_legacyFSG26.mat`; now saved by the rerun job). It logged 33 onCleanup warnings:
`runSolveline`'s cleanup was a nested function reading `rec`, which MATLAB has already destroyed when the destructor
runs, so an abnormal exit would never have been marked `interrupted`. **Fixed** this session: the cleanup is now a
local function `markInterruptedOnExit(runDir, tRun)` that re-reads run.json from disk (every stage start/finish is a
forced write, so the disk copy is current). The same bug was in `mrsolveWorker`'s
shutdown guard (shared `isShutDown`, `jobNow`, `inflight`): **fixed** the same way -- local `workerAbnormalExit(d, wid,
stopFile)` requeues this worker's jobs from `jobs/running` and marks their runs interrupted (pool futures of an abnormal
exit are not cancelled; their jobs re-run from stage checkpoints). **Final verification: 27/27, zero onCleanup
warnings** (`tests/results/step4_final.txt`). Committed with this file.

Saved scoring contexts `data/scoring/FS2027_ctx_v2.mat` and `FS2027_ctx_v2_legacyFSG26.mat` (3 MB each) are
gitignored and regenerable: `saveScoringContext(buildScoringContext())` and
`saveScoringContext(buildScoringContext(struct('TminSource','legacy-FSG26-scaled')))` (~30 s each, run in the
background). Jobs reference contexts by name, so the worker needs them on disk.

Gap to close later: no test exercises the `interrupted` path (needs a stage that exits abnormally, e.g. a worker cancel).

## 5. Staged, not installed (next chunks)
Both are in the repo as archives: `docs/refactor/staging/staged_features.tgz`, `staged_dash.tgz` (extract into an
empty scratch folder, NOT the repo root, then copy files over per their VERIFY/DESIGN notes). An older superset
backup is `tests/results/_staging_backup.tgz` (untracked).

### 5.1 Features (textbook-grounded; verified only under Octave so far)
`features/DESIGN.md` (theory, sources) and `features/VERIFY.md` (exact MATLAB steps). Contents:
1. **Clutch-pack (Salisbury/ramp) LSD**: `powertrain/driveline/lsd*.m`; stick/slip lock in the 7-DOF, capacity model
   in QSS (`lsdQssAxle`, `lsdSlipShape`), search space (ramp angles, preload) for the optimiser. Gadola TB 2.448 on /
   6.338 off power reproduced. Note: the Drexler is a plate-type diff, so this is the right model.
2. **Launch + traction control** (ignition cut, MaxxECU-class ECU model with delay and wheel-speed filter):
   `powertrain/control/ecu*.m`, QSS hook `tcQssUtil` used by `tractionUtil` model `'physics'`. Finding: the existing
   "driver limiter" is effectively an oracle TC (3.900 s vs 3.954 s TC+LC on 75 m).
3. **Tyre uncertainty in physical terms** (`tires/tirePhysicalBox.m`, 41-member ensemble, MF 6.1 pressure terms in
   `tireForces`): replaces abstract coefficient noise because there is no TTC data for the Hoosier 20.0x7.5-13 R35B.
   Tyre pressure becomes a setup variable.
4. **Road PSD input** for the 36-state (unsprung DOF) 7-DOF: `vd/road/roadProfilePSD.m`, `roadCoherence.m`.
Patches to existing files are in `features/patches/*.diff`. **MEX rebuild required** (28- and 36-state). VERIFY.md §B
lists the 9 MATLAB steps in order (tests, MEX, regression, speed, physics checks on MR001, tyre box sweep, optimiser
wiring, switching the default diff to clutch-pack). Expected regression shifts are listed there.

### 5.2 Dashboard + static-events app
Design committed (`docs/refactor/dashboard_DESIGN.md`); skeleton drafts in `staged_dash.tgz` (`app/MRSolve.m`,
`app/RunStore.m`, `app/pages/pageLap.m`, `statics/model/staticsDefaults.m`, `viz/app/vizDecisionImpact.m`,
`tests/app/test_viz_readonly.m`, never run). Audit: 11 of 13 old pages solve live; five FSAE-scorer call sites.
Migration M0-M7 (after Step 4): M0 foundation (RunStore, run.json reader, shell), M1 Lap & events + Runs, M2 Robustness
+ Car/spec (decision impact, Monte Carlo, tornado), M3 Corners & kinematics + Export/CAD, M4 Revisions, M5 Structure +
Mass, M6 Setup + Aero map, M7 cut-over (old `FSAE_SimSuite.m` app -> archive). Rule: pages only read run outputs,
never solve. **Static-events app "MRSolve Statics"** (Business Plan, Cost, Design per FS 2027) is §10 of that design.

## 6. Decisions already made by the user (do not re-ask)
- Name **MRSolve**; "solveline" instead of pipeline; **job-queue worker** for long runs.
- Optimiser: **surrogate BO + TuRBO / ATC / CRN** refinements. All 23 textbook-review items adopted.
- Scoring target: **Tmin from FSAA26 CV winners, FSG26 EV as stretch**; Pmax from the event (FSAA CV).
- Frame: **1020 steel** (4130 only if it gives a significant gain only obtainable by switching), large-diameter
  minimum-wall tubes. Fatigue: **gamma_Mf 1.15, NDT every 500 km**; design life **~20 test days + 1-2 events**
  (500-1300 km), no extra scatter factor; minimise weight to target. First-year team, solid manufacturing.
- **Soft freeze gates.** Multi-element wings yes; diff ramp yes (values open); launch + TC yes; ARB to be set up.
- CFD: plan around Ansys Student limits or switch software (open).
- Model one chosen novel concept and test it for time/points (see `Research/FS_aero_ranges_and_novel_concepts.md`).
- Non-scoring tracks (tier X, driverless loops) stay usable for visualisation / understanding / regression.
- Level-2 driver-in-the-loop: later. Japan tracks: the user will send them (reminder set for 9 Nov 18:00 Dubai).
- FSAA endurance: > 23 laps (~22 km, winner 16.34 m/s); keep the ~1 km endurance lap target. (18 laps / 1222 m is FSG.)

## 7. Findings to carry into Step 5 (deviation ledger)
- The old setup chain wrote 187 fields more than once (85 changed value): POSTX env flag never took effect; ClA went
  2.2 -> 4.55 -> 5.447 with the aero map still enabled at 2.2; torsion 2302 N m/deg (MR002E) vs 917 reported for MR002F;
  diff mass 7 -> 8 kg; rear upper leg Z 250 sits below the half-shaft (straddle dropped); 12.5 kg unsprung placeholder;
  non-PC37 gearbox in carDefault. `buildCar` reproduces this car exactly on purpose -- Step 5 corrects it, one ledger
  entry per change, each with its score delta.
- **Sim optimism:** on FSAA26 CV scoring MR002F maxes every dynamic event (575/575 capped, 665.8 uncapped; skidpad
  4.62 s vs the winner's 5.044 s). Causes: raw-CFD ClA, no TTC tyre data, perfect driver. Needs CFD discount
  (0.65-0.91 range from the aero research), driver model, tyre uncertainty (features 3), then correlation to logs.
- `tests/dev` can be archived now that Step 3 is in (fsScoreCar uses library code only). The FSAE scorer can go after
  the app pages move to fsScoreCar (M1-M2).

## 8. Next steps (each needs the user's OK; approximate usage)
1. Start by confirming state: `git log --oneline -10`, `git status --short` (expect only `Claude outputs/` untracked).
2. **Features install + verify + MEX rebuild** per `features/VERIFY.md` §B (medium-large; MATLAB-heavy, mostly
   background runs). Expect small transient re-baselines.
3. **Step 2:** MRSolve rename, archive `tests/dev`, library moves into the MRSolve layout (large; run the full suite
   in the background after each move group).
4. **Step 5:** corrections via the deviation ledger, CFD discount, driver model, tyre uncertainty in scoring (very
   large; several chunks).
5. Dashboard M0-M7, then the Statics app (large, chunked by milestone).
Later: level-2 driver in the loop; FSAE Japan tracks into the library when the user sends them; novel-concept model.
