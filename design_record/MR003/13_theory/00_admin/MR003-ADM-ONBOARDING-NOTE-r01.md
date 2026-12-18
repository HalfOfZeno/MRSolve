# MR003-ADM-ONBOARDING-NOTE-r01: agent onboarding and handoff for MR003 (design FROZEN 23 Nov 2026)

Midnight Racing (RIT Dubai), Formula Student. Lead: Yogesh. Car MR003, spec MR003A, combustion (Honda CBR600RR PC37). **Rules: FS Rules 2027 v1.0 only** (not FSAE 2027).

Written for a NEW Claude agent on a DIFFERENT claude.ai account on the same laptop. You do not have the old account's claude.ai Project "FSAE", its memory or its chat history. This file stands alone: it says what the car is, where every file is on disk, how the tools run and what is still open. Copies: `C:\MR003_CAD\MR003\00_admin\MR003-ADM-ONBOARDING-NOTE-r01.md` (master) and `C:\MR003_CAD\README_AGENT_ONBOARDING.md` (copy). It supersedes `C:\MR003_CAD\MR003_AGENT_ONBOARDING_DRAFT.md` (r0, 22 Nov).

Tags used everywhere: **[S]** sourced (file, rule, datasheet or textbook named), **[C]** computed (MRSolve or a named script), **[A]** assumed (flagged, to be replaced).

---

## 1. Read-first summary

- **The design is FROZEN (23 Nov 2026).** Work from here is close-out: verification, re-scoring (d3), release blockers, renders and the deck. Do not redesign unless the lead asks.
- **The frame is NOT released for manufacture.** Blockers in §7.
- **SolidWorks top assembly:** `C:\MR003_CAD\MR003A_release\MR003A_ASM_001_CarIssue.SLDASM` (combined swap done 23 Nov). Frame part `MR003-FRM-FRAME-CAD-r6.3g8_SW.SLDPRT` in the same folder. `C:\MR003_CAD\MR003_Car.SLDASM` is legacy: do not use it.
- **Revision truth:** the register `C:\MR003_CAD\MR003\00_admin\MR003-ADM-REGISTER-DATA-r05.csv` (96 rows; columns `new_name, current_rev, status, superseded_by, asm_now, asm_should, swap_action, native_tree, lead_decision, open_items, current_copy` …). Where this note and the register disagree on a revision, the register wins.
- **Open items (master list):** `C:\MR003_CAD\MR003\00_admin\MR003-ADM-OPENITEMS-DATA-r04.csv`.
- **Scores (car d2, model B basis):** **572.07 / 600.40 / 409.19** (capped / uncapped / FSG), final drive 13/52 [C e147]. A **d3 re-score is pending** (SolidWorks masses, ±27 mm rack stops, new CGs).
- **Frame FE (r6.3g8):** torsional stiffness **925.0 / 837.4 N·m/deg** (engine in / out); worst utilization **0.941** [C] — *weld basis 305 assumed; T 3.2.4 180 MPa open* (at 180 MPa, 21 members exceed 1).
- **Compliance workbook:** `C:\MR003_CAD\MR003\00_admin\MR003-ADM-COMPLIANCE-DATA-r01.xlsx`: 459 rows, **1 FAIL (T 4.8)**, 310 OPEN. An r02 with a Frame sheet is being added.
- **Theory companion (do not duplicate it, read it when you need the why):** `C:\MR003_CAD\MR003_THEORY_AND_METHODS.md` (copy `C:\MR003_CAD\MR003\06_docs\MR003-ADM-THEORY-RPT-r01.md`). Sections: 1 frames of reference, 2 tyres without TTC, 3 load transfer / ARB, 4 kinematics, 5 springs/dampers, 6 QSS lap sim + launch floor, 7 FS 2027 scoring maths, 8 MC / surrogates / sensitivity, 9 aero, 10 powertrain, 11 structures, 12 packaging and rules, 13 CAD pipeline, 14 rendering, 15 what is weakest, 16 validation register, 17 references.

**First ten minutes**
1. Read §3 (conventions and the lead's rules) and §9 (gotchas) before touching anything.
2. `get_device_info`: confirm the device and the four mounts in §2.
3. Check what is running before anything heavy: `C:\MR003_CAD\ram_lock.txt`; `FSAE_SimSuite\runs\_dev\mhb\mrq\heartbeat.txt` (read `stopped 22-Nov-2026 14:34:58 pid 41248 done 15` at hand-over [S]); whether SolidWorks / Blender / MATLAB are open; free RAM.
4. Read §7 and ask the lead which owed decisions he has taken. Do not assume.

---

## 2. Where everything is

### 2.1 Laptop mounts (device_bash: `$HOME/mnt/<name>`; load `mcp__remote-devices__device_bash` with ToolSearch)
| Mount | Windows path | What |
|---|---|---|
| `MR003_CAD` | `C:\MR003_CAD` | CAD, release folder, convention tree `MR003\`, workstream folders, macros, logs, handoffs |
| `FSAE_SimSuite` | `C:\Users\yoges\Documents\FSAE_SimSuite` | MRSolve MATLAB repo (branch `refactor/mrsolve`) |
| `MR003_render` | `E:\MR003_render` | Blender scenes, meshes (`ply4\`, `ply5\`), render scripts, frames |
| `ReferenceComponents` | `C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents` | Reference CAD (CBR600RR, DVT diff, old wheels); `_claude_view\` holds aero-map zips, the macro control folder and old status packs |

Not mounted (request with `device_request_folder_access` if needed): MATLAB R2026a `E:\MATLAB\R2026a\bin\matlab.exe`; Blender 5.3 `E:\Blender\blender-5.3.0-windows-x64\blender.exe`; SolidWorks weldment profiles `C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2025\weldment profiles\FSAE\MR003\`; old CAD `C:\Users\yoges\OneDrive\FSAE_Old\`.

### 2.2 The convention tree `C:\MR003_CAD\MR003\`
| Folder | Content |
|---|---|
| `00_admin` | REGISTER r05 (+ `MR003-ADM-REGISTER-NOTE-r01.md`), OPENITEMS r04, FILEMAP (`MR003-ADM-FILEMAP-DATA-r01.csv`, 4172 rows old→new path; `-SIM-` variant for the repo), JOBMAP (`MR003-ADM-JOBMAP-DATA-r01.csv`), CODEMAP note, COMPLIANCE xlsx + note + refresh script + `compliance_figs\`, `phase2\` (swap runbook, build list, strip macro), `handoffs\`, `logs\`, `progress\`, `sw_tools\`, this note |
| `01_rules` | CAD audit `MR003-ADM-CADAUDIT-RPT-r03.md` (+ r02 `.csv`), `compliance_r3\` (rules audit r3 / r3b), `closeout\`, `systems\`, `figs\` |
| `02_cad\current` | one copy of every current part (126 files), car frame + `_SW`, new names, its own `README.md`. Includes the frame skeleton `MR003-FRM-FRAME-SKEL-r6.3g8-METAFIX.csv` (the macro input) |
| `02_cad\wip`, `02_cad\archive` | work in progress (e.g. plenum r02b, oil filter r03, swirl r04 `_SW` STEPs); archive incl. `asm_backup_22nov_1500\` |
| `03_analysis` | `fe`, `topo`, `kin`, `cfd` |
| `04_sim` | `lapsim`, `mc`, `setup`, `gearing` (exported job outputs, JOBMAP names) |
| `05_render` | pointer `README.md` to `E:\MR003_render`, plus `detail_views_r1`, `render_21nov`, `screens_22nov`, `stills_20nov` |
| `06_docs` | theory report copy |
| `07_deck` | `deck_figs\` |

Everything in the tree is a **copy**; the workstream folders at `C:\MR003_CAD\` root (`structures_r2\`, `susp_r2\`, `uprights_r2\`, `closeout\`, `compliance_r3\`, `systems\`, `ie\`, `aero\`, `cfd\`, `radiator\`, `bodywork\`, `native\`) remain the working originals, each with a `PROGRESS.md` or design note. The root also holds many SUPERSEDED files (frame r6p3b–e, tabs r6p3b–f, IE H1, aero revB/r2, rockers r1): being at the root does not make a file current.

### 2.3 Key documents
- Start: `C:\MR003_CAD\README_START_HERE.md` (22 Nov; its "assembly NOT up to date" section is now out of date — the swap ran 23 Nov).
- Last pause handoff: `C:\MR003_CAD\MR003_handoff_r2_22nov.md`. Long-form history: `C:\MR003_CAD\MR003_master_handoff_r1.md` (copies in `00_admin\handoffs\`). Plan: `C:\MR003_CAD\MR003_final_pass_plan_r0.md`.
- Swap runbook: `MR003\00_admin\phase2\MR003-ADM-SWAP-NOTE-r01.md`. Compliance method: `MR003\00_admin\MR003-ADM-COMPLIANCE-NOTE-r01.md`. CAD audit: `MR003\01_rules\MR003-ADM-CADAUDIT-RPT-r03.md`.
- Release index / mass props (22 Nov): `MR003A_release\MR003A_ASM_000_Index.csv`, `MR003A_sw_massprops_r2.csv`.
- SolidWorks logs: `C:\MR003_CAD\sw_status_22nov.txt`, `rel22_log.txt`, `swap23_strip_log.txt`, `appear25_log.txt`, `mac\*.swb.run.txt`.

### 2.4 Deck and render
- **Mentor deck:** claude.ai artifact https://claude.ai/artifact/5VRaHoxprGhoRkwx5dcSSb, **owned by the lead's OTHER account**. You cannot edit it. You can only rebuild it from content (ask the lead for a share link or an export; figures are in `MR003\07_deck\deck_figs\` and `FSAE_SimSuite\runs\_dev\dash3\deck_figs\`, `perf\`). It is on model A numbers in places and must move to d3 / model B.
- **Render:** `E:\MR003_render\`. See `README_RENDER_23nov.md` there once written (not present at time of writing). Turntable + exploded sets exist on old geometry; the showcase preview was stopped at frame 158 (`frames_showcase_preview_22nov_stopped\`). Pipeline: `tess.py` (STEP → `ply5\`), `build_all.py -- normal|exploded`, `build_showcase.py`, `render_showcase.bat` (EEVEE, 960 frames), `render_all.bat` (Cycles, GTX 1650).

---

## 3. Conventions

### 3.1 Coordinates
- Origin at the front-axle centre on the ground. **X rearward from the front axle, Y LEFT, Z up, millimetres.** Left corner by default; right = mirror (Y → −Y). Wheelbase 1550; tracks 1250 F / 1210 R [S skeleton PARAM].
- **`_SW` and `_rh` files are Y-flipped for SolidWorks** (Y_sw = −Y_car; made with cadquery `.mirror('XZ')`). Mirror Y back before measuring in the car frame. CFD STLs and render meshes are in the car frame.
- Camber SAE (negative = top inboard); toe-out positive. An old MR001-era "+Y = right" note is obsolete.

### 3.2 Names and revisions
- **Convention:** `MR003-<SYS>-<ITEM>-<KIND>-r<NN>[letter][-case][_SW]`, e.g. `MR003-SUS-ROCKF-CAD-r02a`, `MR003-COL-RAD-CAD-r02a-A`, `MR003-FRM-FRAME-SKEL-r6.3g8`. SYS codes include FRM, TAB, SUS, STR, WHL, BRK, DRV, ENG, IE, FUE, COL, ELE, AER, BOD, SAF, ERG, PED, PERF, ADM. KIND: CAD, SKEL, DATA, NOTE, RPT, FEA, KIN, SIM, FIG, CODE.
- Older release names `MR003A_<CODE>_<NNN>_<WhatWasFixed>` still exist inside the assembly; FILEMAP maps every old path to the new one.
- **CODEMAP rule:** nothing inside `FSAE_SimSuite` is renamed (code calls things by name). Exported deliverables get convention names; jobs keep `eNNN` IDs. The JOBMAP aliases each job as `MR003-<SYS>-<ITEM>-<KIND>-eNNN` (e.g. e147 → `MR003-PERF-GEARING-SIM-e147`, e062 → `MR003-FRM-FRAME-FEA-e062`). The `eNNN` counter is global and never reused (next free: e148 at hand-over).
- Car score states: (b), (c), (d), (d1), **(d2)**, (d2b); next **(d3)**. Solves: corner F/R + number + letter (F05C, R05B / RR5), layout L (L04B).

### 3.3 The lead's standing rules (follow literally)
- **No arbitrary numbers.** Every value carries its source; tag **[S] / [C] / [A]**. [A] only when flagged and explained. Don't trust any source blindly; cross-check.
- **FS Rules 2027 v1.0 only.** MRSolve `checkFrameRules` defaults to FS2027.
- **Longest levers first.** **Don't compromise solves** (no reduced starts, relaxed tolerances, shortcut seeds). If too slow, say so and propose a schedule.
- **Report scores capped / uncapped / FSG**, and say which model (model B is the basis since 22 Nov).
- **Every frame utilization carries the weld-basis tag:** `weld basis 305 assumed; T 3.2.4 180 MPa open`.
- **Mentor deck: positives only, never reference past versions** (no "r6.3d was…", "we fixed…").
- **Ask before editing tracked repo files** (develop in shadow copies under `FSAE_SimSuite\runs\_dev\<topic>\`). **Ask before killing processes.** **Commit only when asked** (git via MATLAB `system('git …')`; no remote, never push).
- **Code bug fixes as copy-paste text** (corrected lines + where), not whole new files.
- **Status during long runs** (short note about every 10–15 min).
- Spelling in his voice: **-ize** (optimize, utilization), **-our** (colour, behaviour), **"program"**. Indian English is fine.
- **RAM (≈16 GB):** no new MATLAB instances, **no parpool**; **one SolidWorks at a time**; **never render while SolidWorks is heavy**. Use `ram_lock.txt` as the soft lock note.
- **Keep usage lean** ("MTT:" at the start of a prompt = minimal tokens and time).
- Teach while doing, but finish the task first. He decides; you recommend with numbers (capped / uncapped / FSG deltas, mass, risk). He calls MRSolve pipelines "solvelines". Anything added to MRSolve must be visible in the MRSolve dashboard.

---

## 4. MRSolve overview

MRSolve (repo `FSAE_SimSuite`) is one MATLAB suite for the whole car: kinematics → vehicle dynamics → QSS lap sim → FS 2027 points → sensitivity / Monte Carlo → optimizers, plus frame beam FE, rules checks, packaging and CAD export (skeleton CSV for the SolidWorks macros).

**Orientation in the repo:** `README.md` (API tour), `AGENTS.md` (conventions, module map; there is no `CLAUDE.md`), `docs/refactor/STATUS.md`, `docs/refactor/DEVIATION_LEDGER.md`, `docs/MR005_Handoff.md` (function map, scoring bases that must never be compared), theory guides in `docs/`.

**Run:**
```matlab
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup     % path: all but archive/, .git, runs/, jobs/
app = MRSolve([], '<run id>')                           % dashboard on a run record
```
`setup` leaves `runs\` off the path: shadow code under `runs\_dev\<topic>\` is only active when a job `addpath`s it (feature and trap, §9).

**Solvelines and stages** (`solveline/solvelineStages.m`): *derive* (spec → car → context → layoutMass → corners → setup → package → loads + sizing → score → pick), *evaluate* (rules, clearance, structure, monteCarlo, sensitivities, aeroPackage, intakeExhaust), *export / visualize* (cadPackage, cornersPack, designRecords, lapTraces, import stages incl. `stageFrameStructure`). Each stage `out = stageX(spec, in, rc)` has a gate; a gate failure stops downstream stages.

**Key functions:** `fsScoreCar(car, ctx, 'qss')` (the one scorer; returns capped / uncapped / stretch=FSG; ARBs solved inside by `bestArbMMM` over `ctx.barSearch.box_NmPerDeg`; ≈120–130 s per call); context `data/scoring/FS2027_ctx_v2c.mat` (hashed); model B lives in `scoring/private/fsEventTimesQSS.m` (`car.sim.launchFloorAllEvents = true` restores model A); frame FE `structure/bfe/*` with MR003 shadows `runs\_dev\mhb\mhbTorsion.m`, `mhbStrength.m` (14 load cases from `frameLoadCasesFE`). Theory: THEORY_AND_METHODS §6–§8, §11.

**MR003 cars are built in shadow jobs:** mass roll-ups `runs\_dev\mhb\rad\mass_r6p3e*.m` → `mass_r6p3e_r3_d2.mat` (d2); dashboard copy `runs\_dev\dash3\MR003_d2_car.mat`. Known mismatch: 315.71 kg / CG Z 320.3 (scored) vs 320.76 kg / CG Z 306.7 (`.mat`) — settle from SolidWorks masses in d3.

**Heavy jobs: the file-queue server "mrq"** (`FSAE_SimSuite\runs\_dev\mhb\mrq\`: `in\`, `out\`, `done\`, `parked\`, `held\`, `heartbeat.txt`, `launch_mrq.bat`, `mrq_server.m`, `server.log`). It is single-worker by design.
- Launch only when the heartbeat reads `stopped`, RAM allows, and the lead agrees (it is a new MATLAB process): `[~,~]=system('start "MRQ" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mrq\launch_mrq.bat"')` from the shared MCP MATLAB.
- Submit `in\e148.m` (next ID). Jobs share one base workspace (clear what you rely on). Read `out\eNNN.txt` (ends `[mrq eNNN: <s> s, finished …]`; errors `MRQ ERROR:`). Stop with a job setting `mrqStop = true`.
- The shared MCP MATLAB (`mcp__remote-devices__MATLAB__*`) is for **light checks only** (`which -all`, `checkcode`, heartbeat reads). Warnings are off globally there. Never run a score, MC or FE through it; never close its "Agent Connected" window.

**JOBMAP (selected)** [S `MR003-ADM-JOBMAP-DATA-r01.csv`]: e062 frame r6.3e final FE (loads basis); e128 RR5 rear actuation; e133 d2 score + dynamic clearance; e134 MC d2; e135 d2 data tables; e136 sensitivity / tornado; e137 deck figures; e139 d2b; e140 gear / wing sweeps; e141 setup sheet, event setups, fuel; e142 dashboard import (failed at gate, fix applied, re-run pending); e146 d2 315.71 kg basis; **e147 floor study = model B score basis**. Scripts in `runs\_dev\dash3\`.

---

## 5. CAD pipeline and macros

- **SolidWorks 2025 (Student), MMGS units** (templates `C:\MR003_CAD\templates\MR003_MMGS.*`). CAM add-in disabled. **FeatureWorks is NOT installed**, so imported STEPs cannot be auto-recognized into feature trees; native trees come from the recipe macros `C:\MR003_CAD\native\macros\MR003_N01_Tabs … N10_Wings.swb` + `*_native.csv` recipes (written, not run; recipes are r1 / r6.3e and need refreshing to final geometry).
- **Runner:** `cscript //nologo C:\MR003_CAD\mac\runmac.vbs <macro.swb full path> [doc to activate]`. It attaches to the running SolidWorks, runs `main`, and writes `<macro>.swb.run.txt`. The Linux VM cannot launch it: it is started from MATLAB `system(...)` or through computer use, with the lead's approval.
- **Frame chain (frame from the skeleton):**
  1. Control file `C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\cad_test\rh\ctl\MR003_csv.txt` names the skeleton. **It now reads `MR003\02_cad\current\MR003-FRM-FRAME-SKEL-r6.3g8-METAFIX.csv`** [S, read 23 Nov]; m1k resolves it under `C:\MR003_CAD\`.
  2. `mac\m1k.swb` (3D sketches from the skeleton), `mac\m2k.swb` (weldment members, OD × wall per MEMBER row, MR003 profiles), `mac\m3e.swb` (trim, with the collinear-butt fix). Reports `MR003_1_skeleton_report.txt`, `MR003_2_weldment_report.txt`, `MR003_3_trim_report.txt`.
  3. Output: `C:\MR003_CAD\MR003A_release\MR003-FRM-FRAME-CAD-r6.3g8_SW.SLDPRT`.
- **`mac\rel22.swb`: build-list swaps.** Reads `MR003A_release\MR003A_build_list.txt` (rows `REMOVE|…`, `STEP|path|name`, `PART|…`). **The build list must be CRLF** (§9). Imports STEP → SLDPRT/SLDASM, removes / adds components, saves; logs to `C:\MR003_CAD\rel22_log.txt`. Lists used: `_build_list_batch1/2/3/5.txt`, `_build_list_swap23.txt`, `_build_list_swap24.txt` (the last rel22 runs at 00:10 and 00:20 on 23 Nov added fuel lines r03, oil filter r03, swirl r04, plenum r02b, brake lines r02, LV harness r03; all saved e 0 w 0 [S rel22_log]).
- **`MR003\00_admin\phase2\swap23_strip.swb`:** deletes duplicate bodies by volume ±1 % / CG ±2 mm from `MR003-ADM-SWAP-STRIP-DATA-r01.csv`. 23 Nov result [S swap23_strip_log.txt]: 6 bodies deleted in `MR003A_SUS_002_FrontActuationF05C`, 6 in `MR003A_DRV_002_DiffCarrier`; **`MR003-AER-FWMNT-CAD-r03` failed to open (e 2), so the duplicate F1 tab (audit P11) is still there.**
- **`mac\appear25.swb`:** appearances. **The API failed** (every `set False … rb -1`, [S appear25_log.txt]); the lead applies appearances manually.
- Other macros in `C:\MR003_CAD\mac\`: `listcomp.vbs` (component list → `listcomp_out.txt`), `mp23.swb` (mass properties, slow), `shots23.swb` (screenshots), `units23*.swb`, `wh23.swb` (wheel insert), `swdocs.vbs`, `savecl.vbs`, `rr5_asm.py` (cloud build-list generator). Interference checks `check_int*`, `check_dist*`.
- **Masses in the assembly are at the default density.** Do not use SolidWorks mass properties as-is: d3 must use the register masses (per-part material / mass basis).
- **The wheels part has 8 bodies** (all four corners in one part); the lead is splitting it per corner.

---

## 6. Current state per subsystem (23 Nov, frozen)

| Subsystem | Revision in CAD | Notes |
|---|---|---|
| Frame | **r6.3g8** (`MR003-FRM-FRAME-CAD-r6.3g8_SW.SLDPRT`, from `…SKEL-r6.3g8-METAFIX.csv`) | bulkhead −6, re-centred RR5 ears, PB–PM 31.75 × 2.108. FE: K 925.0 / 837.4 N·m/deg; worst U 0.941 [C] (weld basis 305 assumed; T 3.2.4 180 MPa open; 21 members > 1 at 180). T 3.17.2 margin 2.80 mm true static, 1.58 mm with IA angle tolerance [C compliance note]. NOT released |
| Tabs | **g8** (`MR003-TAB-TABS-CAD-r6.3g8`, PROVISIONAL) | ear 2 to rocker root 3.4 mm; tab check only scaled; missing tabs (firewall, seat, plenum clamps, line clips) |
| Steering | **r1e** = `MR003-STR-STEER-CAD-r05` | 6.04 mm to the cambered rim (T 2.6.4 ≥ 5) [S]; rack stops ±27 mm; NARRco rack is a placeholder body |
| Front suspension | ROCKF **r02a** (PROV), pushrod F05C, TTX25 dampers, ARB **r01a** (PROV) | front ARB clearance 0.14 mm + fatigue open |
| Rear suspension | ROCKR **r03b**, WISHR **r02**, TOELINK **r01**, ARB r01a, RR5 | rear pushrod lug single shear as drawn (T 10.2.5) |
| Uprights / hubs | **r02a PROVISIONAL** (CORNERF/R incl. GP200 + disc, left only) | FE/pocketing not finished; upright r02b not in CAD; right-hand brakes not in CAD |
| Wheels | r02, Hoosier 43167 20.0×7.5-13 on Keizer 13×8 | one 8-body part (being split per corner); 0° camber vs cambered bore |
| Carrier plates | **CP r02** | 0.427 kg/plate, min FoS 1.52 [C] |
| IA / AIP | **IA r02**: FSAE-IA-12 + 1.5 mm welded steel AIP | adhesive ≥ 24 MPa TDS open |
| Rear-wing mounts | swan neck **S1 r2k** | +0.18 kg/neck, provisional |
| Front-wing mount | AER-FWMNT r03 (F1 arm r3) | duplicate F1 tab not stripped |
| Intake | plenum **r2b side box** (lead's final choice) | CV 1.3.1 42.4 / 23.7 mm, T 2.1.3 15.0 mm [S] |
| Exhaust | H2a (`MR003-IE-EXH-CAD-r03`) + straps r01 | oil filter r03 touches the exhaust (P17) |
| Engine / oil | engine **r02**, oil filter **r03**, shifter r03 | |
| Fuel | tank **r04**, fuel lines **r03** | lines r03 overlap F8–M1 lower tubes (N1) |
| Cooling | radiators **COL-RAD r02a-A** (twin sidepods, Config A), swirl **r04** | coolant header vs CT_L–CU_L (N2) |
| Electrics | LV battery **r02**, LV harness **r03** | |
| Brakes | brake lines **r02**; GP200 + disc in left corners only | right-hand brakes missing |
| Pedal box | **placeholder r02** | |
| Bodywork | **r01-A concept** | excluded from pass/fail; intersects internals |
| Firewall | only the **r1 reference** in CAD (cuts the 95M driver) | **firewall r02 not in CAD** |
| Aero | FW r4 hole L, RW r3.1 (concept) | |
| Appearances | manual (API failed) | |
| Masses | default density in SolidWorks | use register masses for d3 |

**Not in CAD:** firewall r02, right-hand brakes, upright r02b, the rocker ear-2 relief.

**Scores:** model B, car d2, 13/52: **572.07 / 600.40 / 409.19** (capped / uncapped / FSG) [C e147]. d3 pending.

**Compliance:** `MR003-ADM-COMPLIANCE-DATA-r01.xlsx`, 459 rows, 1 FAIL (**T 4.8**), 310 OPEN (mostly T 11 LV, T 6 brakes, T 9 compressed gas, T 13 equipment, CV 1/2 detail: rows with no evidence yet). Earlier audit `compliance_r3\MR003_rules_audit_r3b.md` (84 rows, lap/anti-sub T 4.5.3/4.5.4 parked FAIL).

---

## 7. Open items, ranked (longest levers first; full list in OPENITEMS r04)

1. **Weld basis (T 3.2.4)** — 305 MPa assumed vs 180 MPa welded; at 180, 21 members exceed 1 (ear-1 weld 1.61). Lead decision + either a weld-procedure qualification or member/gusset upsizing. *Biggest structural risk; blocks frame release.* (REG-03, G8-03, RULES_004-H6)
2. **T 4.8 FAIL** in the compliance workbook — read the row, fix, re-check.
3. **Frame release blockers:** real tab check (G8-02); ear 2 at 3.4 mm (G8-01, rocker relief); front ARB 0.14 mm + fatigue (REG-10); missing tabs (firewall, seat, plenum clamps, line clips); **SES / SE3D not filed**; mill certificates (H7); **no cut list, jig or weld map**; gusset-credited ends CU_L–PM_L 1.04, PM_L–DHa 1.03 (G8-04).
4. **d3 re-score** (REG-02): register masses (not SW default density), ±27 rack stops, new CGs, rear ARB box widened (≥ 750), model B; plus checkcode on the 3 fixed files, `which -all`, re-run e142 and e062.
5. **Firewall r02 into CAD** (P04/P05: r1 reference cuts the 95M driver, belts, FL1 sleeve).
6. **Right-hand corner assemblies / brakes** (PH2-03), upright r02b, upright FE + pocketing (REG-09), rear pushrod lug double shear (SUS-01).
7. **Packaging clashes:** oil filter r03 vs exhaust contact (P17, hot surface); fuel lines r03 vs F8–M1 (N1); coolant header vs CT_L–CU_L (N2); fuel rail vs coolant hoses (P06); radiator corners vs pod skin (R1b / REG-11); duplicate F1 tab in FWMNT (P11).
8. **Lead decisions owed:** IA adhesive TDS (REG-04); NARRco clevis M8 vs HXAM-5T 5/16 (REG-08); CP r2 overrun bound (REG-05); S1 r2k acceptance (REG-06); BT–FB / BT–F8 24.9° weld access (REG-07); Nord-Lock vs T 10.2.2 positive locking.
9. **Measurements / officials:** NARRco rack, pedal box, PC37 coolant ports, Lifeline QR, clutch, Keizer rim radius and offset (H3, G2); rules questions (H4); noise (H8).
10. **Close-out:** deck to d3 (rebuild; positives only), dashboard import, renders, git commit (only when asked), split the wheels part, appearances.

11. **Suspension (found 23 Nov by the real-kinematics solve on r6.3g8, `E:\MR003_render\README_SUSP_23nov.md`, `susp_kin.csv`) - solve before suspension release:
   - **SUS-DAMP-01 damper droop / stroke:** the TTX25 (143-200 mm eye-to-eye, 57 mm stroke) tops out at -22.0 mm wheel travel front / -20.9 mm rear against the -25 mm design droop, so the damper is the real droop stop. The rear needs 59.6 mm stroke for -25…+32.7 mm against 57 available. Options: accept ~-21 mm droop (re-run the scorer / setup with it), change the rocker geometry / motion ratio, or use a longer-stroke damper. Lead decision.
   - **SUS-MR-01 motion ratio drift:** r6.3g8 hardpoints give MR 0.888 F / 1.016 R; the scorer, setup sheet and spring rates still use 0.900 / 0.968 (correct only for the older F04G / R05B points). Update the car definition before the d3 re-score and the setup sheet.
   - Both rows are in `00_admin\_openitems_add_23nov.csv`; appending them to OPENITEMS r04 was blocked for the agent, so check whether the lead has added them.

---

## 8. Next steps with effort (estimates [A], from the 22 Nov plan scaled to what remains)

| # | Step | Effort | Machine / owner |
|---|---|---|---|
| 1 | Verify the assembly: `listcomp.vbs` vs register `asm_should`; open/fix FWMNT r03 and re-run the strip for P11 | 0.5 h | laptop SolidWorks (lead approval) |
| 2 | Weld-basis decision and, if 180 MPa, re-size / gusset the 21 members in MRSolve FE (mrq) | 2–6 h | lead + laptop MATLAB |
| 3 | Fix T 4.8; triage the 310 OPEN rows by risk; build compliance r02 (Frame sheet) | 2–4 h | cloud + docs |
| 4 | d3 car + re-score (score, MC, sensitivity, setup, gearing, fuel in one mrq queue) | 1–2 h | laptop MATLAB |
| 5 | Firewall r02, RH brakes, upright r02b, ear-2 relief, missing tabs into CAD via rel22 | 2–3 h | cloud STEPs + laptop SolidWorks |
| 6 | Real tab check, ARB clearance/fatigue, frame FE re-run on final tabs | 2–3 h | cloud + mrq |
| 7 | SES / SE3D filing (SES xlsx needed from the lead), cut list, jig spec, weld map | 4–8 h | cloud + lead |
| 8 | Renders: re-tessellate final STEPs to ply5, showcase + stills (SolidWorks closed first) | 2–3 h | laptop GPU |
| 9 | Deck rebuild on d3 / model B (positives only) | 1–2 h | cloud |
| 10 | Native trees (refresh N01–N10 recipes; FeatureWorks absent) | 2–4 h | cloud + laptop |

---

## 9. Gotchas learned

- **CRLF build lists.** `rel22.swb` splits lines on CRLF; an LF-only `MR003A_build_list.txt` parses as one line and silently does nothing useful. Write with `\r\n` (e.g. `sed -i 's/$/\r/'` on an LF file, or `unix2dos`) and check with `file`.
- **Lightweight components and the appearance API.** The assembly opens lightweight; component-level appearance calls (`appear24/25`) returned False with `rb -1` for every component. Don't burn time on it: the lead applies appearances manually. Resolve components before any API that reads bodies.
- **SolidWorks crashes on big imports** and leaks memory (13.5 GB commit on 22 Nov). Import large STEPs (bodywork, wheels, harness: hundreds of bodies) one per rel22 batch, save between, restart SolidWorks above ~8 GB commit. Never render or run a big MATLAB job at the same time. One SolidWorks instance only (a second one was opened by accident once; kills are often classifier-blocked: ask the lead to use Task Manager).
- **Y-flip.** `_SW` / `_rh` = Y_sw = −Y_car. Mixing them gives mirrored clashes and wrong-side parts. Check before measuring.
- **FeatureWorks is absent.** No auto feature recognition; use the N-recipe macros or leave bought parts as imported bodies.
- **Shadow copies patched with `.bak_22nov`, NOT committed.** Applied 22 Nov with lead approval; backups beside each: `scoring\private\fsEventTimesQSS.m` (model B default), `solveline\stages\stageFrameStructure.m` **and** its shadow `runs\_dev\dash2\code\stageFrameStructure.m` (leadingNumber quote fix), `runs\_dev\mhb\mhbStrength.m` (removes 53 kg phantom engine mass in inertia relief). Nothing since commit `67f1362` (17 Nov) is committed. If `dash2\code` is on the path ahead of `solveline\stages`, a tracked fix is invisible: print `which <fn> -all` in every job. Rollback: `copy /Y <name>.bak_22nov <name>`.
- **META tag:** skeletons r6.3g6/g7/g8 still say `r6.3e` in the META row; use the `-METAFIX.csv` copy (geometry rows byte-identical).
- **mrq:** never move or rename a picked-up job file (crashed the server); never `exportapp` hidden figures (hung MATLAB); variables persist between jobs.
- **Device tools:** deletes are off in mounted folders (ask once with `device_request_delete_permission`, or move to `_to_delete\`); git from device_bash leaves `.lock` files (run git only via MATLAB, only when asked); `device_commit_files` fails above ~50 MB (zip and split); the network allowlist blocks most hosts.
- **Mass bases:** check every mass row's basis (CFRP once modelled solid, sandwich blades as solid aluminium, LV battery dropped once). SolidWorks masses are default density.
- **Model A vs model B** moves the headline up to 3.7 points; e139–e141 and e145 ran on model A (deltas valid, absolutes offset).
- Pack and Go via the API fails (error 449); CAM add-in dialogs block saves (keep it off); computer-use approval for SolidWorks can lapse and must be re-approved by the lead.

---

## 10. Missing Project context (old account's claude.ai Project "FSAE")

The new account cannot see the Project docs, memory or chat history. Local copies found on the laptop (searched 23 Nov):

| Project item | Local copy |
|---|---|
| `cbr600rr_dyno.csv` | `FSAE_SimSuite\powertrain\engine\cbr600rr_dyno.csv` |
| TTX25 dyno PDFs (`_TTX25 MkII Dyno N vs mmps.pdf`, `TTX_25 Dyno_M.pdf`) | PDFs not found; digitized curves in `FSAE_SimSuite\kinematics\data\TTX25MkII_C12R12_*.csv`, `runs\_dev\dash3\perf\ttx25_C12R12_digitised.csv`, `chassis\data\OhlinsTTX25_frame.csv` |
| `fl255.pdf`, `db_springs.pdf` | not found |
| SES xlsx (`2026-FSAE-Structural-Equivalency-Spreadsheet_Steel-Tube_v1.3 1.xlsx`) | not found |
| FS Rules 2027 v1.0 text | not found on the laptop (was in the cloud container / Project `Rules/`) |
| Rules audit (Project `MR003_rules_audit_r1.md`) | only later versions: `C:\MR003_CAD\compliance_r3\MR003_rules_audit_r3.md` / `r3b.md` (+ copies in `MR003\01_rules\compliance_r3\`) |
| Aero map revA (`aero_map_MR003_revA.md`) | zip `ReferenceComponents\_claude_view\aero_map_MR003_revA.zip` (+ r3, r4 zips; r3 CSVs in `FSAE_SimSuite\runs\_dev\aero_r3\r3\`) |
| AVL crosscheck (`MR003_aero_avl_crosscheck_r0.md`) | not found (AVL runs under `runs\_dev\avl\`) |
| IE envelopes revD–revG | not found; revA CSV `FSAE_SimSuite\data\car\MR003\…revA.csv`, revB/revC md in `FSAE_SimSuite\proposals\ie_revB\`, `ie_revC\` |
| Handoffs (master r0/r1) | `C:\MR003_CAD\MR003_master_handoff_r0.md`, `r1.md` (+ `00_admin\handoffs\`) |
| Other handoffs (status 21 Nov, pauses 17/18/20 Nov, decisions 17 Nov, MRSolve session handoff r1, unify status) | not found |
| `MR003_CAD_package_index_r0.md`, `cadpack\*` | not found |
| Aero toolchain `make_family.py.txt`, `mapgen.py.txt`, `wings3d.py.txt`, `nlfast.py.txt` | only `make_family_r3.py` / `make_family_r4.py` under `FSAE_SimSuite\runs\_dev\aero_r3\r3map\`, `aero_r4\r4\r4scripts\`; mapgen / wings3d / nlfast not found |
| `MR005_Handoff.md` | `FSAE_SimSuite\docs\MR005_Handoff.md` |
| Textbooks (Milliken RCVD, Guiggiani, Heißing & Ersoy, Smith, Katz, Hucho, Shigley, EN 1993) | not on the laptop mounts |
| Memory (project files fsae-simsuite, mr003-chassis/aero/cooling/intake-exhaust, preferences) | not transferable; its preferences are in §3.3 |

**Ask the lead to export and upload** (to the new Project, or into `C:\MR003_CAD\MR003\06_docs\project_export\`): FS_Rules_2027_v1.0.txt; the SES xlsx; fl255.pdf; db_springs.pdf; the two TTX25 dyno PDFs; MR003_aero_avl_crosscheck_r0.md; aero_map_MR003_revA.md; IE envelopes revD–revG; MR003_CAD_package_index_r0.md and `cadpack\*`; the four aero toolchain `.py.txt` files; the handoffs not listed above; and the textbooks he wants cited. Also ask for a share link or export of the mentor deck.

---

*r01, 23 Nov 2026. Built from the laptop files named above; Project-only documents are referenced, not summarized. Updates r0 (`C:\MR003_CAD\MR003_AGENT_ONBOARDING_DRAFT.md`), which still holds longer background (team, car spec, module map, scoring and FE detail).*

---

## 11. Rendering (Blender, E:\MR003_render)

- **Blender:** portable 5.3 at `E:\Blender\blender-5.3.0-windows-x64\` (not installed, so no Start menu entry or .blend association; use `blender-launcher.exe`). Run ONE Blender at a time; never with SolidWorks or MATLAB heavy (RAM / GPU).
- **Meshes:** `ply4\` (21 Nov) < `ply5\` (22 Nov) < `ply6\` (23 Nov, the frozen CAD, 52 meshes about 3.0M triangles). The build scripts load them in that order; a sub present in ply6 replaces all its ply4/ply5 files. `tess.py` (cloud, cadquery/OCP) tessellates STEP to `<sub>__<mat>.ply` in metres, car frame; use car-frame STEPs, or `--rh` for `_SW`. `materials.py` holds the materials. Details: `README_RENDER_23nov.md`.
- **Fast renderer:** `render_fast.py` (EEVEE, forces EEVEE on Cycles-built scenes; `fast` = 24 samples, half-res ray tracing, no motion blur, 1920x1080; `draft` = 12 samples, no ray tracing, 1600x900). It never overwrites existing frames, so each run gets a new output folder.
- **Jobs (all .bat files in E:\MR003_render):**
  | bat | what | frames | output | notes |
  |---|---|---|---|---|
  | `render_showcase_fast.bat` | 40 s subsystem showcase | 960 | `frames_showcase_23nov\` | rendered 23 Nov by the lead |
  | `run_all_fast.bat` | turntable + exploded | 96 + 168 | `frames_normal_23nov\`, `frames_exploded_23nov\` | scenes lit for Cycles; may need a light-strength tweak in EEVEE |
  | `render_drive_fast.bat` | representative driving lap (synthetic 676 m course, QSS speed profile [A], 42-108 km/h, HUD) | 734 | `frames_drive_23nov\` | `build_drive.py`, `README_DRIVE_23nov.md`; not an MRSolve lap; suspension arms roll with the body |
  | `render_susp_fast.bat` | suspension showcase from the real kinematics (orbit, heave, roll, FL bump with ARB, steer lock -24.65 / +23.68 deg, close-up) | 720 | `frames_susp_23nov\` | `build_susp.py`, `susp_bake.json`, `ply_susp\` (77 part meshes); droop baked to -20.8 mm so the dampers stay inside 200 mm; lower column static |
- **To video:** `ffmpeg -framerate 24 -i <folder>\s_%04d.jpg -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p <name>.mp4`.
- **Known render flaws:** the bent hoop tops in the ply6 frame are segments + spheres and look ribbed in close-ups (rebuild as a swept tube); old ply4 hub meshes may overlap the new hubs inside the wheel groups; the rear dampers in ply4 act_R predate the 21 mm rocker ear shift; `systems__alu_dark` decimated 485k to 250k triangles.
- **Deck:** the CAD slide still shows the pre-swap SolidWorks screenshots; replace them with stills from the new renders.
