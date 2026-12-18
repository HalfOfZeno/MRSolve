# Getting started with MRSolve

This guide takes you from a fresh clone to running a lap simulation, scoring a car, running a solveline with a run record, reading the results in the dashboard, and re-checking the MR003 numbers. Read [`THEORY_PRIMER.md`](THEORY_PRIMER.md) alongside it for what each step computes, and [`../AGENTS.md`](../AGENTS.md) before you change code.

---

## 1. Install

1. **MATLAB** with a desktop (the dashboard is a `uifigure` app). Toolboxes:
   - Optimization and Global Optimization (`fmincon`, `particleswarm`, `patternsearch`) for the optimisers;
   - Statistics and Machine Learning (`fitrgp`, Latin hypercube, Sobol) for the surrogates and global sensitivity;
   - Parallel Computing (optional) for the job worker's pool.
2. Clone the repository:
   ```bash
   git clone https://github.com/HalfOfZeno/MRSolve.git
   ```
3. In MATLAB:
   ```matlab
   cd MRSolve
   setup              % adds every source folder to the path (not archive/, runs/, jobs/); safe to re-run
   setup(true)        % same, and prints how many folders were added
   ```
   Add `setup` to your `startup.m` if you use MRSolve every day.
4. Optional: `transientCompile` once, from a fresh MATLAB with no other session open, to build the MEX version of the 7-DOF solver. Without it the MATLAB version runs automatically (slower, same answers).
5. Optional: **AVL 3.52** on the path for the vortex-lattice cross-checks, and **Python 3** with `numpy`, `scipy` (and `cadquery`, `scikit-fem`, `gmsh` for the structures scripts) to re-run the Python tools kept in `design_record/MR003/*/_code`.

---

## 2. Your first simulation (two minutes)

```matlab
car = carDefault();                 % the reference car: every parameter with units, bounds and a source tag
car = carDerive(car);               % solve the suspension kinematics -> car.derived (cached by content hash)

one = runEvent(car, 'Skidpad');     % one event
all = runAllEvents(car);            % Acceleration, Skidpad, Autocross, Endurance -> times and points

rep = checkRules(car); printRules(rep)     % FS 2027 compliance rows, each citing its rule
```

Change anything and re-run: `car.setup.arbFront_NmPerDeg = 300; all2 = runAllEvents(car);`. Every parameter, its units and its meaning are listed in `car/carRegistry.m`.

**Source tags matter.** A parameter tagged `PLACEHOLDER` is a stand-in. Results that depend on it are indicative only until it is replaced with a real value (`REAL`). `DERIVED` values are computed by `carDerive` and must never be typed in.

---

## 3. Score a car against the FS 2027 context

```matlab
L   = load(fullfile('data', 'scoring', 'FS2027_ctx_v2c.mat'));  ctx = L.ctx;   % sealed scoring context
S   = fsScoreCar(car, ctx, 'qss');
S.pointsCapped.total        % competition prediction (A 1.2.8 cap applied)
S.pointsUncapped.total      % what an optimiser sees: gains beyond the benchmark still count
S.stretch.pointsCapped.total   % against the FSG 2026 winners (stretch benchmark)
S.times                     % event times: accel run, skidpad run, mean autocross lap, mean endurance lap
```

`FS2027_ctx_v2c` holds the reference times from the FS Alpe Adria 2026 combustion winners and the 22 scoring courses. To rebuild a context (for example for a new season's reference times), use `buildScoringContext` and `saveScoringContext`; see their headers.

One `fsScoreCar` call takes about two minutes, because it searches the anti-roll bars for the best balance and laps every course.

---

## 4. Solvelines, run records and the job queue

The design work runs as **solvelines**: `derive`, `evaluate`, `export` and `visualize` (`solveline/solvelineStages.m` lists their stages). Each run writes `runs/<runId>/run.json` with the git revision, input hashes, stage outputs, gates and timings, and caches each stage by its input hash, so an interrupted run resumes where it stopped.

```matlab
% short runs, in your session
run = runSolveline('MR002F', 'derive', struct('stages', {{'score'}}));

% long runs: queue them and let a worker in a second MATLAB do the compute
jobId = submitJob('MR002F', 'evaluate', struct('stages', {{'monteCarlo'}}));
%   ... in the other MATLAB, once:   setup; mrsolveWorker()
jobStatus(jobId)            % queued / running (stage, progress) / done / failed
cancelJob(jobId)
```

Car specs are named files in `car/specs/` (`MR002F.m`, `MR002G.m`): a spec lists the decisions for one car and `buildCar(spec)` turns it into a `car` struct. New specs follow the same pattern.

**Never run long jobs inside an interactive tool call** (for example from an AI agent session): they time out. Use `submitJob`.

---

## 5. The dashboard

```matlab
MRSolve                     % newest run in runs/
MRSolve(RunStore(), idA, idB)    % two runs side by side
```

The dashboard is read-only: it never solves or scores, it only reads run records. Its pages cover runs, lap and events (speed traces, g-g diagram, track maps coloured by speed), car, mass, corners, aero, intake and exhaust, structure and export. The older all-in-one app is still available as `MRSolveLegacyApp`.

---

## 6. The main design tools

| Task | Call |
|---|---|
| Solve a suspension corner from kinematic targets | `optimizeCorner(car, 'front', struct('method', 'ranked'))` |
| What each geometry quantity is worth in points | `rankingStudy(car)` (run in the background) |
| Springs, bars, brake bias, camber on event points | `optimizeSetup(car)` |
| Damper clicks on transient manoeuvres | `tuneDampers(car)` |
| Sprockets and chain | `optimizeDriveline(car)` |
| Everything, with a robustness gate | `optimizeCar(car)` / `optimizeEverything(car)` |
| Hold some parameters while the rest are solved | any optimiser with `opts.fixed = {'setup.springRateFront_Npmm', ...}` |
| One-at-a-time tornado / 2-D maps / Sobol | `carSensitivity`, `carSweep2D`, `carGlobalSensitivity` |
| Where more of a lever stops paying | `marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', ...)` |
| Robustness to the tyre uncertainty box | `tyreRobustness({'A', carA; 'B', carB})` |
| Courses the team may meet | `generateRuleTrack('autocross', struct('seed', 7))`, `monteCarloTracks(car)` |
| Stability: yaw-moment diagram, step steer, slalom, trail braking | `stabilitySuite(car)`, `yawMomentDiagram(car, 15)` |
| Hardpoints to and from the team CAD spreadsheet | `hardpointsToXlsx`, `hardpointsFromXlsx` |
| Frame skeleton for the SolidWorks macros | `bfeExportSkeleton` (see `cad/`) |
| Design-review report (Markdown + PNG) | `designReport(car)` |

One-line examples of every function: [`API_QUICK_REFERENCE.md`](API_QUICK_REFERENCE.md).

---

## 7. Re-checking the MR003 numbers

The frozen MR003 state is in [`../design_record/MR003`](../design_record/MR003). Start with its `README.md` and the index `MR003-ADM-DESIGNRECORD-INDEX-r01.csv` (one row per simulation output, with its job ID, inputs, key result and source path).

```matlab
L = load('design_record/MR003/01_lapsim/runs_dev/dash3/MR003_d2_car.mat');  car = L.c2;   % the final car (d2)
C = load('data/scoring/FS2027_ctx_v2c.mat');                                ctx = C.ctx;
S = fsScoreCar(car, ctx, 'qss');
[S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total]
% stored result (job e147, launch model B, 13/52 gearing): 572.07 / 600.40 / 409.19
```

The scripts that produced each stored result are in each subfolder's `_code/` (for example `09_mc_sensitivity/_code/runs_dev/mhb_rad/d2score.m` and `mc_mr003_d2.m`). They were written against development folders on the team laptop (`runs/_dev/...`), so their absolute paths need editing before they run elsewhere. Treat them as the record of exactly what was computed.

Figures and their source data: `design_record/MR003/12_figures/` and its index `MR003-ADM-FIGINDEX-DATA-r01.csv` (214 figures).

---

## 8. Tests

```matlab
runTestsInBackground                         % the whole suite in a second MATLAB; read tests/results/last.txt
run_all_tests('lapsim')                      % one folder, in this session
run_all_tests({'test_ranked', 'test_fixed'}, 'mine')   % chosen test files
runInBackground('tests/dev/<script>.m')      % any long script in a separate MATLAB
```

Test folders: `car kinematics lapsim track tires sweep opt cad app solveline powertrain road`, plus `aero`, `scoring` and `chassis`. Run the folders your change touches before you commit, and the whole suite before a merge to `main`.

---

## 9. Repository conventions

- **One car, one ledger.** Never copy a number from `car` into a solver; read it through the adapters. Never hand-edit a `DERIVED` value.
- **Tag every number** in documents and comments: [S] sourced, [C] computed (with the job ID), [A] assumed (with a reason).
- **FS 2027 rules only** (not FSAE), cited by rule number.
- **Coordinates:** X rearward from the front axle, Y left, Z up, mm. SolidWorks copies mirror Y (`_rh`).
- **File naming** for project files outside the code: `MR003-<SYS>-<ITEM>-<KIND>-r<NN>`; the status lives in the revision register, not in the name. MRSolve's own function names, run folders and `eNNN` job IDs are never renamed; `JOBMAP` maps them to the convention.
- **Solves** are named by axle and number (`F05C`, `RR5`), layout solves with `L`.
- **Archive, don't delete.** Retired code goes to `archive/` (off the path).
- Commit messages say what changed and why; long runs are reproducible from their `run.json`.

---

## 10. Where to go next

| You want to… | Read |
|---|---|
| Understand a model | [`THEORY_PRIMER.md`](THEORY_PRIMER.md), then the full theory document in the design record |
| Change code safely | [`../AGENTS.md`](../AGENTS.md) (architecture, schema, gotchas, status) |
| Follow the refactor | `refactor/STATUS.md`, `refactor/dashboard_DESIGN.md` |
| See what changed when | [`CHANGELOG.md`](CHANGELOG.md) |
| Hand the project to someone | `../design_record/MR003/13_theory/00_admin/MR003-ADM-ONBOARDING-NOTE-r01.md` |
