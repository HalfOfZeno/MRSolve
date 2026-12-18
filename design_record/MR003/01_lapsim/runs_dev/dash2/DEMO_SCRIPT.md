# MRSolve live demo: MR003A for the mentor (6-8 min)

**Before the mentor arrives.** Open the dashboard window the build opened ("MRSolve demo MR003A"). Or, in MATLAB:
`cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; app = MRSolve;`. This opens the newest run.
Check that the run drop-down shows the MR003A **import2** run (its id is in `runs\_dev\dash2\mr003a_demo_run_id.txt`). Leave run B empty.

**One line to open with.** "MRSolve is our simulation suite. Every number on these pages comes from a stored run record. The dashboard only reads; it never solves while we watch."

| # | page | time | show | say |
|---|---|---|---|---|
| 1 | **Runs / jobs** | 0:30 | The banner (run id, MR003A, status done, the score). The stage table: layoutMass, score, aero, intake / exhaust, frame, corners, CAD package, lap traces, design records. | "One run is one car. Each row is a stage: a gate, a cache key from the input files, and a summary." |
| 2 | **Lap & events**, tab *Points per event* | 1:00 | Bars per event against Pmax and the FSG stretch. Table: the r6.3b + RB totals (read them from g001.txt before the demo). | "Capped is the competition prediction against FS Alpe Adria 2026 winners. Uncapped is what the optimiser ranks on. The stretch is FSG 2026 EV winners." |
| 3 | same, tab *Per course* | 0:30 | Real and generated autocross / endurance layouts. | "We score many layouts, so one track does not decide the design." |
| 4 | same, tab **Telemetry** | 1:30 | Lap drop-down on an autocross course: track map coloured by speed, speed vs distance with the gear underneath, the g-g diagram, the lap summary. Then switch to **accel** and **endurance**. | "These are the scorer's own QSS laps, re-run with the exact score bars and calibration. Each lap time equals the scored time." |
| 5 | **Car / spec** | 1:00 | The record list (file, date, hash). Pick *frame r6.3b tasks*: tabs table, engine-mount loads table, flags tab. Then *corners CAD parts list* and *cockpit*. | "Design notes enter the run word for word: tables and flags, never retyped." |
| 6 | **Structure** | 1:00 | 3-D frame coloured by utilisation (colour drop-down: tube size, role, buckling). Member table, load cases, torsional stiffness, tabs and pickup loads. | "14 load cases. 305 MPa with 1.5 / 1.15. Gussets where an end is overstressed." |
| 7 | **Corners** | 0:45 | 3-D hardpoints of F04G + R05B; Actuation tab (motion ratio 0.900 / 0.968); Clearances. | |
| 8 | **Aero map** / **Intake & exhaust** | 0:45 | Map family with ride height; capsules vs frame, rules rows (CV 1.3.1 / 1.3.2). | "Low fidelity, and we say so on the page." |
| 9 | **Export / CAD** | 0:20 | The package files, all equal to their working copy; the numbered flags. | |
| 10 | **Robustness** | 0:10 | Empty, with a note. | "Monte Carlo is next, on the MR003A spec." |

**Say it straight if asked:**
- **Score basis:** aero rev B RB on the **final frame r6.3b** mass and stiffness (frame 31.91 kg against 31.48 kg in r6.2; K 923 / 831 N m/deg, engine in / out). This is a new score; the build log g001.txt has the totals. The two reference scores (r6.2 rev A 574.96 / 604.69, r6.2 RB 575.00 / 605.76) were reproduced first.
- **Structure page:** shows the final **r6.3b** record (`runs\_dev\frame2\r6p3b_final.mat`) on the issued r6.3b skeleton, with the r6.3b tabs. Per-case pickup loads are not in the r6.3b tab pack, so the pickup-load matrix is empty.
- **Mass & layout page:** shows the MR002G layout L04B that MR003A was built on, with its own gate FAIL (3 rows). It is not MR003A's final mass.
- **Aero:** strip VLM / panel data. Nothing is CFD- or test-validated.
- **Intake / exhaust:** rev H capsules, using the frame stations of r6.2. The engine model is not validated in the lap rpm band.
- **Doubler credit on the tabs:** an assumption (fully welded saddle). It needs a shell FE or a test piece.

**If something goes wrong.** A page with a problem shows a note in its status line and never crashes the window. Switch pages and carry on. Do not close the window: reopening takes about a minute.
