# MRSolve

**Simulation-led design for the Midnight Racing Formula Student car (RIT Dubai).**

MRSolve is a MATLAB suite that designs a Formula Student combustion car by working backwards from points. A conventional process draws a car and then checks how fast it is. MRSolve scores every candidate design in FS 2027 competition points and solves back for the geometry that earns the most. The suspension hardpoints, frame nodes and tube sizes, the mass layout, the aero targets and the gearing of **MR003**, the team's 2027 car, all came out of this code. The SolidWorks model was then built from its output files.

| | MR003 result (frozen 23 Nov 2026) |
|---|---|
| Predicted dynamic score (capped / uncapped / FSG 2026 benchmark) | 572.07 / 600.40 / 409.19 points |
| Monte Carlo, 20,000 samples (capped) | mean 566.85, P10 552.17, P90 573.14; driver skill carries 83 % of the variance |
| Vehicle mass with 75 kg driver | 315.7 kg |
| Frame torsional stiffness (engine in / out) | 925.0 / 837.4 N·m/deg |
| Worst tube utilisation / worst buckling ratio (14 load cases) | 0.941 / 0.238 |
| Turning circle / Ackermann | 8.94 m (limit 9 m) / 9.11 % |
| Aero (ClA / CdA / front share) | 7.89 / 2.13 m² / 0.44 |

Every number above can be traced to a stored run in [`design_record/MR003`](design_record/MR003).

---

## Contents of this repository

| Path | What it is |
|---|---|
| [`docs/GETTING_STARTED.md`](docs/GETTING_STARTED.md) | **Start here.** Install, run, reproduce the MR003 numbers, read the dashboard, run the tests. |
| [`docs/THEORY_PRIMER.md`](docs/THEORY_PRIMER.md) | The physics and maths of every model in plain language, with equations and analogies, and pointers to the full derivations. |
| [`docs/API_QUICK_REFERENCE.md`](docs/API_QUICK_REFERENCE.md) | One-line examples of every public function (the earlier README). |
| [`AGENTS.md`](AGENTS.md) | The developer and agent orientation: architecture, `car` struct schema, source tags, conventions, status. |
| `docs/*_THEORY_*.md` | Deep theory guides: suspension kinematics, the QSS lap simulator, the 7-DOF transient model and the optimisers. |
| [`design_record/MR003`](design_record/MR003) | The frozen MR003 design record: every simulation, its data, the scripts that made it, 214 figures and the theory and methods document. No CAD. |
| Source folders | `car/ kinematics/ vd/ tires/ lapsim/ aero/ powertrain/ brakes/ track/ scoring/ rules/ mass/ structure/ chassis/ steering/ opt/ sweep/ solveline/ app/ viz/ cad/ report/ util/ tools/ tests/` (map in [`AGENTS.md` §7](AGENTS.md)). |

---

## How MRSolve designs a car

MRSolve is organised as **solvelines**: chains of stages where each stage reads the record written by the stage before it, writes its own, and passes a gate before the next one runs. Every run is stored in `runs/<runId>/run.json` with the git revision, the input hashes and the stage outputs, so any result can be reproduced or questioned later.

```
 FS 2027 rules + benchmark times ──► 1. Spec / car / scoring context (sealed, hashed)
                                          │
                                          ▼
                                     2. Layout + mass  ── Gaussian-process surrogate + Bayesian optimisation
                                          │                 of where the masses go (CG height, weight split)
                                          ▼
                                     3. Corners  ── inverse suspension: hardpoints solved from kinematic
                                          │          targets, ranked by the points each target is worth
                                          ▼
                                     4. Frame topology + sizing  ── nodes on the pickups, members by FS rule
                                          │                           class, beam FE over 14 load cases
                                          ▼
                                     5. Aero + intake/exhaust  ── map family vs ride height, restrictor and
                                          │                        plenum, scored configurations
                                          ▼
                                     6. Score  ── QSS lap on 22 courses ► FS 2027 points (capped / uncapped)
                                          │
                                          ▼
                                     7. Evaluate  ── rules, clearance, Monte Carlo, sensitivities
                                          │
                                          ▼
                                     8. Export  ── frame skeleton CSV ► SolidWorks macros build the weldment
                                          │
                                          ▼
                                     9. Visualize  ── the MRSolve dashboard reads the run records only
```

The four solvelines are `derive`, `evaluate`, `export` and `visualize` (`solveline/solvelineStages.m`).

---

## Quick start

```matlab
cd <path to this repo>
setup                                   % puts MRSolve on the path (everything except archive/, runs/, jobs/)

car = carDefault();                     % the one car definition: every parameter with its source tag
car = carDerive(car);                   % suspension kinematics -> car.derived (cached by content hash)
all = runAllEvents(car);                % Acceleration, Skidpad, Autocross, Endurance -> times and points

run = runSolveline('MR002F', 'derive', struct('stages', {{'score'}}));   % one solveline stage with a run record
MRSolve                                 % the dashboard, reading the run records
```

Long runs go to the job queue instead of blocking MATLAB: `jobId = submitJob('MR002F', 'derive')`, with a worker running `mrsolveWorker()` in a second MATLAB. Full instructions: [`docs/GETTING_STARTED.md`](docs/GETTING_STARTED.md).

**Requirements:** MATLAB with a desktop (for the dashboard); Optimization, Global Optimization and Statistics and Machine Learning toolboxes for the optimisers and the global sensitivity tools. AVL 3.52 for the vortex-lattice cross-checks (optional). Python 3 runs the aero and intake/exhaust toolchains in `design_record/MR003/*/_code` (to be ported to MATLAB).

---

## What is modelled

- **Tyres:** Pacejka MF 5.2 with an asphalt-anchored prior and an explicit uncertainty box (no TTC data), plus a thermal model (off by default).
- **Suspension kinematics:** closed-loop double-wishbone solver (Rodrigues rotation, bracketed 1-D roots that refuse to return a wrong pose), camber and toe curves, roll centres, anti-geometry, motion ratios, steer authority, packaging clearances.
- **Vehicle dynamics:** three-term load transfer (Milliken), LLTD from roll stiffness, a quasi-steady-state g-g-V lap simulator, and a 7-DOF two-track transient model with Milliken Moment Method diagrams and step-steer, slalom and trail-braking manoeuvres.
- **Powertrain:** Honda CBR600RR (PC37) dyno curve through the 20 mm restrictor (compressible choked flow), plenum and runner sizing, gearing and fuel.
- **Aero:** low-order wing and floor model with ground effect, a map family against ride height, cross-checked with AVL.
- **Structures:** 3-D beam FE of the frame (inertia relief, 14 load cases, buckling, EN 1993 welds, fatigue and lugs), SIMP topology optimisation for machined and laminated parts.
- **Scoring and uncertainty:** FS 2027 formulas against reference times from FS Alpe Adria 2026, central composite design, quadratic response surfaces, Monte Carlo, tornado and Sobol sensitivity, marginal-returns analysis.
- **Rules:** `checkRules` checks the car against FS 2027 v1.0; every row cites its rule.

Each model's theory is explained in [`docs/THEORY_PRIMER.md`](docs/THEORY_PRIMER.md).

---

## Status

MR003 was frozen on 23 Nov 2026 and is going into manufacture. The refactor from the earlier FSAE_SimSuite into MRSolve is in progress: the spec, scoring, layout-mass, corners, Monte Carlo, sensitivities, aero package and intake/exhaust stages run as solveline stages; setup, package, loads-and-sizing, pick and export still run as libraries (`docs/refactor/STATUS.md`). The open engineering items are listed in [`AGENTS.md` §11](AGENTS.md) and `design_record/MR003/11_compliance`.

Source tags used throughout: **[S]** sourced (rules, datasheets, measured), **[C]** computed by MRSolve, **[A]** assumed. A number without a tag is a bug in the documentation.

## Team

Midnight Racing, Rochester Institute of Technology Dubai. MRSolve was written by Yogesh Mata with AI assistance (Claude). Built for Formula Student 2027.
