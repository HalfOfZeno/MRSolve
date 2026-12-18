# MR003-ADM-CODEMAP-NOTE-r01: how FSAE_SimSuite (MRSolve) runs map to the naming convention (PROPOSAL: waiting for lead approval)

22 Nov 2026, CAD integrator. **Nothing in `C:\Users\yoges\Documents\FSAE_SimSuite` was renamed or moved.** MATLAB function names, `runs\_dev\<study>\` folders and job IDs stay exactly as they are, because the code calls them by name.

## Proposal
1. **No renames inside the repo.** The convention applies to the *deliverables we export* from a run, not to the run's own files.
2. **Add an alias table:** `00_admin\MR003-ADM-JOBMAP-DATA-r01.csv`. Each row is one job or study, mapped to a convention name `MR003-<SYS>-<ITEM>-<KIND>-<jobID>`.
   - Example: `e147` → `MR003-PERF-LAPSIM-SIM-e147`.
   - Example: `rearact5\RR5p_seed.mat` (e128) → `MR003-SUS-ACTR-KIN-e128`.
   - The job ID replaces rNN, because a job is immutable: a re-run gets a new ID.
3. **Export rule:** when a run produces something the team uses (a figure, a table, a setup sheet), copy it into the tree under its convention name, for example `04_sim\lapsim\MR003-PERF-LAPSIM-FIG-e147-floor.png`. Record its job ID in the FILEMAP / JOBMAP.
4. **New job IDs** keep the existing `eNNN` counter (global, never reused). New studies keep short folder names. The JOBMAP row gives each its SYS / ITEM.

## Study folder → SYS / ITEM (draft, to confirm with the lead)
| runs\_dev folder | Content (from the files) | SYS-ITEM | KIND |
|---|---|---|---|
| dash, dash2, dash3 | car scoring / lap-sim dashboards; job scripts e133–e147 (dash3) | PERF-LAPSIM, PERF-SCORE | SIM |
| mhb | frame FE queue (mhbR63e2.m, mhbFrameFE.m, final\, lap-belt cases) | FRM-FRAME | FEA |
| frame, frame2, tube125, tube125b, hosts … hosts11 | frame layout / tube sizing / host-tube studies | FRM-FRAME, FRM-TABS | SIM / FEA |
| rearact, rearact4, rearact5 | rear actuation studies (RR5 = e128) | SUS-ACTR | KIN |
| pullrod, pushup | actuation concept studies | SUS-ACTF / SUS-ACTR | KIN |
| steer | steering geometry (r1c / r1d) | STR-STEER | KIN |
| body, mrq | vehicle body kinematics / MRSolve queue outputs (b004 static camber) | SUS-KIN, ADM-QUEUE | KIN / DATA |
| aero_revA, aero2, aeroP1, aero_r3, aero_r4, a2, avl | aero maps, AVL cross-checks | AER-FW, AER-RW, AER-MAP | CFD / SIM |
| ie2, turbo | intake / exhaust and turbo studies | IE-PLEN, IE-EXH, ENG-TURBO | SIM |
| mass | mass / CG roll-ups | PERF-MASS | DATA |
| cadpack, sw | CAD export packs / SolidWorks helpers | ADM-CADPACK | CODE |
| mex, novel, amr, revC | compiled helpers / exploratory studies | ADM-CODE, PERF-NOVEL | CODE / SIM |

## Job IDs referenced in the handoffs (to seed the JOBMAP)
- **Frame FE:** e062 (r6.3e).
- **Rear actuation:** e128 (RR5 accept).
- **Kinematics / dynamic clearance:** e133 (FW dynamic clearance), e135 (rear MR).
- **Performance:** e137–e147 (perf close-out: e141 fuel, e146 d2, e147 floor / model B).
- **mhb:** jobs mhbR63e2 etc.

Seeding the JOBMAP needs a read of `runs\_dev\dash3\e*.m` headers, which is quick once approved.

**Decision needed (lead):** approve (1)–(4), or keep the repo out of the convention entirely.
