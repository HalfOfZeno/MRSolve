# MR003 master handoff for the next agent (r1 FINAL, written Sun 22 Nov 2026)

This is the one document to read first. It replaces `MR003_master_handoff_r0.md`. The conversation that produced MR003 was compacted many times, and the lead is now moving the work to a new session. Everything a fresh agent needs is here or linked from here. Where this file and an older handoff disagree, **this file wins**, except for numbers an agent re-derives from the current files.

**What r1 adds over r0:**
- §5A: the full intake, plenum and exhaust design (rev H2), with geometry, tuning, rules and open items.
- §5B: a register of every part, marked frozen, provisional, placeholder or not designed.
- §5C: the photoreal and exploded turntable renders (done), with the pipeline to re-run them.
- Small corrections in §5, §7 and §8.

**State at handover:**
- No agents, MATLAB queue servers or render jobs are running.
- SolidWorks may still be open with `MR003_CP-L_topo_r1.SLDPRT` unsaved, and computer-use approval for it has lapsed.
- Nothing from this week is committed to git.

---

## 0. Who, what, and how to behave

- **Lead:** Yogesh Mata, mechanical engineering student at RIT Dubai, lead of **Midnight Racing** (Formula Student). First-year team with good manufacturing ability (3-axis CNC in-house; 5-axis is hard).
- **Car:** **MR003** (spec MR003A). Combustion, Honda CBR600RR PC37 (2006), Drexler/DVT LSD, Hoosier 20.0×7.5-13 R35B on Keizer 13" (Slepen) rims, NARRco Mk II 11.4 T15 rack, Öhlins TTX25 MkII dampers, Wilwood GP200 calipers, MaxxECU + LCD dash, BS BSLi-04/06 LV battery, pneumatic shifter, expanding-foam seat.
- **Rules:** **FS 2027 v1.0 only** (not FSAE). Text for agents: `/home/claude/rules/FS_Rules_2027_v1.0.txt` (copy of project doc `Rules/FS_Rules_2027_v1.0.txt`).
- **Theory:** base it on the project textbooks (Milliken RCVD, Smith *Tune/Engineer to Win*, Katz, Guiggiani, Hucho, Shigley, EN 1993). Teach while doing, but finish the task first.
- **Standing working rules (from the lead):**
  - "Design/Optimize" = derive the value with MRSolve or cited research; don't ask him for it.
  - No arbitrary numbers. Source everything (FS 2027, successful FSAE teams, textbooks, MRSolve). Label assumptions `[A]`, computed `[C]`, sourced `[S]`.
  - Don't trust sources blindly, including project docs; cross-check.
  - Longest levers first. Don't compromise solves (no reduced starts or relaxed tolerances to save time). Check and score finished work before discarding it.
  - Scoring must account for steering (a human drives).
  - **"MTT:"** before a prompt = answer with minimal tokens and time. MTT mode has been ON all week.
  - Status every **15 minutes** during long runs (scheduled task "MR003 15-min status"; re-schedule it each time).
  - Ask before editing tracked repo files; ask before killing processes; commit only when asked.
  - For macro/code bug fixes give copy-paste corrected text, not whole new files.
  - Mentor deck: **positives only, never reference past versions**.
  - When stuck, research what other FSAE teams do.
  - Spelling in the lead's own writing style: -ize, -our, "program".

---

## 1. Conventions

- **Car frame:** origin front-axle centre on the ground, **X rearward, Y LEFT, Z up, mm**. Left side listed by default.
- **SolidWorks copies:** right-handed, **Y_sw = −Y_car**, file suffix `_rh` (cadquery `.mirror('XZ')`). To bring an `_rh` STEP back to car frame, mirror Y again.
- **Scores:** always quoted **capped / uncapped / FSG**.
- **Weld basis:** **305 MPa assumed**, with the **180 MPa** utilisation alongside, tagged `weld basis 305 assumed; T 3.2.4 180 MPa open`.
- **Naming** (agreed 17 Nov):
  - Car: `MR` + number + letter.
  - Corner solves: `F`/`R` + number + letter (e.g. F05C front actuation, R05B rear).
  - Layout solves: `L` + number + letter (L04B = the station freeze).
  - Revisions: `_r0`, `_r1`… Frame revisions r6.2 → r6.3 → r6.3c/d/e; tab packs follow (r6.3f is current).
  - MATLAB queue jobs: `e###`.
- **Suite word:** the lead calls pipelines **"solvelines"**.

---

## 2. Environment and access

| Thing | Where / how |
|---|---|
| MRSolve repo | `C:\Users\yoges\Documents\FSAE_SimSuite` (branch `refactor/mrsolve`). MATLAB R2026a `E:\MATLAB\R2026a\bin\matlab.exe` |
| SolidWorks CAD folder | `C:\MR003_CAD\` (assembly `MR003_Car.SLDASM`, frame parts, tabs, subfolders `aero\`, `aero_mounts\`, `bodywork\`, `details\`, `systems\`, `uprights\`, `radiator\`, `ie\`, `native\`, `mac\` macros, `PackAndGo\`, `superseded\`) |
| OneDrive work area | `C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\` (connected; `_claude_view\` holds the aero map zips, macro folders, status packs). Old CAD in `C:\Users\yoges\OneDrive\FSAE_Old\` (not connected) |
| Connected device folders | `ReferenceComponents`, `FSAE_SimSuite\cad\parts`, `C:\MR003_CAD`, `Downloads`, `runs\_dev\dash2\lap\csv`. Others need `device_request_folder_access` |
| Cloud workspace | `/home/claude/` (scripts per workstream), outputs `/mnt/user-data/outputs/` (everything delivered), uploads/staged files `/mnt/user-data/uploads/` |
| claude.ai Project "FSAE" | Docs under `Handoffs/`, `MR003/…`, `Rules/`, textbooks. Space is tight; big things go to OneDrive/outputs |
| Mentor deck | https://claude.ai/artifact/5VRaHoxprGhoRkwx5dcSSb (slug `245c8641-db6a-4847-a896-6f414649e048`), 39 slides. **Still shows 575.00 / 605.79 / 413.57 and the r6.3d frame: needs updating** |

**Tool limits learned the hard way:**
- The device shell **cannot delete** files (ask for permission or move files to `_to_delete\`).
- Process kills are often **blocked by the safety classifier** even with permission. Then ask the lead to do it in Task Manager. Never route around the block.
- Network allowlist: no curl/wget to normal sites. Ask the lead to attach files.
- `device_commit_files` fails on files over about 50 MB ("HTTP 400"); zip them and unzip on the laptop.
- SolidWorks is driven by **computer use** plus `.swb` text macros run through COM `RunMacro`.
  - Never press single-letter keys.
  - Watch RAM.
  - Pack and Go via the API fails (error 449); use flattened copies instead.
  - **Computer-use approval can lapse** (it did today at 18:45 laptop time after a rate-limit pause). The lead must re-approve "SOLIDWORKS 2025".
- Elevated windows (Task Manager) and the "Agent Connected" MATLAB window block clicks. Ask the lead to minimise them; never close the MATLAB one.
- Usage limit: all agents died at about 09:40 UTC today (5-hour limit). Resume agents with SendMessage after the reset; resume, don't respawn.

---

## 3. How to use MRSolve

### 3.1 Two MATLAB routes
1. **Shared MCP MATLAB** (`mcp__remote-devices__MATLAB__evaluate_matlab_code`). Light checks only: file listing, heartbeat, small scripts. It is shared with other chats and has warnings off globally, so `verifyWarning` tests fail there.
2. **File queue** for anything heavy. One server instance at a time.
   - Layout: `runs\_dev\<name>\mrq\` with `in\`, `out\`, `heartbeat.txt`, and `parked\` for jobs pulled from the queue. Current queue is `runs\_dev\mhb\mrq` (next job number **e130**).
   - Launch only when the heartbeat reads `stopped` and free RAM is at least 2 GB:
     ```matlab
     [~,~]=system('start "MRQ" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mrq\launch_mrq.bat"')
     ```
   - A job is a `.m` file dropped in `in\`. A job that sets `mrqStop=true` stops the server. The server stops itself after 10 h idle.
   - **Never move or rename a job file once the server has picked it up**; that crashed the server today.
   - **Never use `exportapp` on hidden figures**; it hung MATLAB.
3. **Old batch route** (still works for one-off jobs):
   ```matlab
   system('start "<name>" /min "E:\MATLAB\R2026a\bin\matlab.exe" -batch "cd(''C:\Users\yoges\Documents\FSAE_SimSuite''); setup; try, run(''<job>.m''); catch e, disp(getReport(e)); end"')
   ```

### 3.2 Code rules
- Never edit a tracked repo file without the lead's approval. Never edit a file a running job uses. Develop in **shadow copies under `runs\_dev\<topic>\`**.
- Commit only when asked, through `system('git ...')` from MATLAB. Message trailers:
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>` and `Claude-Session: https://claude.ai/code/session_01BF8X3kpBs5WfuMps7ExAy7`.
- **Nothing from this week is committed.**
- **Uncommitted tracked edits, all lead-approved, each with a backup:**
  - `structure\aeroMountLoads.m`: pitch-moment sign fix. Backup `runs\_dev\amr\backup_20261120T185657`. `test_frameMR003` fails 2 tests (`testRulesReproduceMR002ECAD`, `testTractionUtil`), both pre-existing.
  - Dashboard install: `app\MRSolve.m`, `app\pages\pageLap.m`, `solveline\stageViews.m`, `solvelineStages.m` plus 8 new files. Backup `runs\_dev\dash2\backup_20261120T152347`.
  - Mass page fix: `pageMass.m`, `viewLayoutMass.m`, `test_page_mass.m`, `importStages.m`, `test_import_stages.m`, plus new `stageImportCarMass.m`. Backup `backup_20261120T160535`.
  - Body-aero models (new tracked files): `aero\aeroVlmGround, aeroFloor, aeroFloorDefaults, aeroFloorShape, aeroFloorRules, aeroBodyDrag, aeroBodyDefaults, aeroCoolingCore, aeroCoolingDuct, aeroCoolingDefaults, aeroCoolingDesign, aeroMapParts`, `tests\aero\test_aero_body_floor_cooling.m`, `data\car\MR003\MR003_body_aero_r0.mat`.

### 3.3 Main building blocks (names as used by the agents)
- **Scoring:** `fsScoreCar` (FS points against CV-class reference times from FS Alpe Adria 2026, FSG 2026 as stretch). Lap sim is QSS (`qss…`) alongside the 7-DOF transient model.
- **Aero maps:** `aeroMapFamily(<index csv>)`, then `aeroMapSelect(fam, cfg, hFW, 'M','M')`.
  - Family files: rev A, rev B, **r3** (`aero_map_MR003_r3.zip`), **r4** (`aero_map_MR003_r4.zip`).
  - The map family carries the old rev B undertray/body constants. For a like-for-like score, **swap the wing parts into the BA1 body-aero car** (`runs\_dev\mhb\rad\r3score.m` pattern), don't use the plain family score.
  - Map reference hF 35: true static FW height on the raised car = h + 15.4.
- **Body aero:** component CdA build-up, ε-NTU cooling core plus duct momentum drag, 1-D floor channel calibrated to Senior & Zhang, VLM with ground image.
- **Sensitivities** (older, use as a guide): −1.25 to −1.53 pts/kg; −11.4 pts/m² CdA; +16.6 pts/m² ClA. CoP (front-axle share of downforce) forward is a gain up to about 0.42 (capped) / 0.45 (uncapped).
- **Layout:** `layoutMass` (station solves L…).
- **Corners:** ranked `lexOptimize`, `evaluateCornerR` (row order documented in `Handoffs/MR003_MRSolve_session_handoff_r1.md` §3), `evaluateActuationR`, `cornerConstraints`. Shadows in `runs\_dev\hosts\`, `runs\_dev\steer\`, `runs\_dev\rearact*\`.
- **Frame:** beam FE, 14 load cases, inertia relief, 305 MPa ÷ 1.5 / ÷ 1.15, buckling SF 2, gussets at hot ends. Scripts in `runs\_dev\frame2\`, `runs\_dev\mhb\` (`mhbR63e2.m` = tab pack plus host FE pattern). Skeleton export `cad/bfeExportSkeleton`.
- **Mass roll-ups:** `runs\_dev\mhb\rad\mass_r2.m` → `mass_r3.m` → cars `(b)`, `(d)`, `(d1)` as `.mat` files.
- **Monte Carlo:** `runs\_dev\mhb\rad\mc_mr003.m`. `mcApply` was fixed in the shadow so the CdA factor really scales the map CdA tables, and a pre-test aborts if the CdA lo/hi runs score the same. The tracked `mcApply` still has the bug.
- **Dashboard:**
  ```matlab
  cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; app = MRSolve([], '<run id>')
  ```
  - Last import run: `20261120T120549_01dd3f`.
  - It does **not** yet contain r6.3e, the F05C/R05B/RR5 actuation, body aero r1, H2, the MC, or car (d1).
  - The lead wants everything added to MRSolve shown in this dashboard: no separate pages.
- **CAD macro chain:** macros `MR003_1` (skeleton), `_2` (weldment), `_3` (trim), plus tab and pictures macros in `C:\MR003_CAD\mac\` and `OD\MR003_SW_macros\`. Logs are `C:\MR003_CAD\*_log.txt`.
  - Native parametric part macros: `C:\MR003_CAD\native\macros\MR003_N01_Tabs … N10_Wings.swb` (10 families, 122 recipes, replay-checked, **not yet run**). README in `/mnt/user-data/outputs/MR003_native_cad_r0/`.

### 3.4 Python toolchains (cloud; to be ported to MATLAB after the freeze)
- **Aero:** `/home/claude/aero2/` (`revb.py`, `mapgenB.py`, `r3map/`), wing CAD `/home/claude/aero_cad_r1/build_r3.py` (r3.1 fixes in). FW r4 scripts by its agent.
- **Intake/exhaust:** `/home/claude/ieH2b/` (H2), rev H1 in `MR003_ie_revH1`.
- **Tabs:** `/home/claude/tabs3f/tabs_r6p3f.py`.
- **Ergonomics:** `/home/claude/detail/ergo*.py`.
- **Systems:** `/home/claude/sys_r1/` and later.
- **Steering r1:** `/home/claude/steer_r1/` (re-place by editing `params.json` and running `run_all.sh`).

---

## 4. History (condensed)

- **Oct 2026:** FSAE_SimSuite revived. MR001 started from scratch (25 Oct): every input confirmed with the lead, optimised geometry, marginal-returns, Monte Carlo, tornado. Then MR002F/MR002G chassis work, and a beam-FE re-check of the old 2004 chassis for compliance docs.
- **7–15 Nov:** big refactor into **MRSolve**: one car spec, solvelines, a connected dashboard layer, ~164 dead scripts archived. Renamed MRSolve on 15 Nov.
- **16–17 Nov:**
  - The aero, frame and intake/exhaust chats were merged into the MRSolve chat as workstreams, with `Handoffs/MR003_SSOT_r0.md` as the single source of truth.
  - Car named MR003. Stations frozen at **L04B**. Rack confirmed as NARRco T15, and the steer-sense bug found and fixed (`67f1362`).
  - 1¼" tube family adopted. Torsion target cut to about 800 N·m/deg.
- **18–19 Nov:**
  - Frame r4 → r6, with a mass study and load audit.
  - Aero rev A → rev B: cut-flap front wing, rear-wing chord cut.
  - Intake/exhaust rev D → H.
  - Rules audit r1/r2.
  - Dashboard work.
  - The SolidWorks macro chain was built (weldment bugs fixed). CAD freeze target was Thursday 19 Nov.
- **20 Nov:**
  - **Frames:** r6.2 defect (front hoop brace node 41 mm off the bent hoop) → r6.3 → r6.3c/d.
  - **Actuation:** F05C front actuation adopted (pushrod, MR 0.888, 250 lb/in kept); pullrod infeasible at the front.
  - **CAD:** full SolidWorks assembly: native Drexler diff, real CBR600RR solid, OZ wheel visual (Keizer 4×100 chosen), Öhlins, rockers r1, tank, BSLi battery, pedal box placeholder, wings r2.
  - **Analysis and software:** load-sign fix in `aeroMountLoads.m`; dashboard installed (Mass page fixed); body aero in MRSolve (component drag, cooling, floor BA1); rules audit r2 (84 PASS / 9 FAIL / 113 not verifiable).
  - **Deliverables:** mentor deck to 39 slides; exploded views.
  - **Lead decisions:** removable bolted main-hoop braces; tabs bolt normal to the wishbone plane; no novel concepts.
- **21 Nov (today):** see `Handoffs/MR003_status_21nov_r0.md` in the Project for the full list. Summary in §5–§7 below.

---

## 5. Car status now (end of 21 Nov)

| Item | State |
|---|---|
| **Score (car (d1))** | **571.07 / 594.34 / 404.83** (`runs\_dev\mhb\rad\mass_r6p3e_r3_d1.mat`) |
| Monte Carlo on (d1) | capped mean 564.85 (P10 546.1, P50 570.9, P90 574.3); uncapped mean 594.15 (P10 559.3, P90 628.8). Variance: driver 0.79, aero 0.21, drag 0.01 |
| Mass / CG | car (d) 315.11 kg, CG (899.2, 3.0, 320.6), front share 0.420 |
| Frame | **r6.3e** issued: 31.93 kg (tubes 29.93, gussets 2.00), K 925.3 / 839.6 N·m/deg (engine in/out), 0 FAIL, worst 0.959 (F1–FL1), buckling 0.239. Skeleton `/home/claude/sw/out/MR003_frame_r6p3e_skeleton.csv`, `C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv`. SolidWorks part still r6.3d |
| Tabs | **r6.3f** issued (`C:\MR003_CAD\MR003_tabs_r6p3f*`, outputs `MR003_tabs_r6p3f/`): 52 plates 2.10 kg + 18 doublers 1.01 kg, true tube sizes, no overlaps, RR5 ears and front rocker-ear saddles in |
| Front actuation | F05C pushrod, rocker r1, ears saddled to BX-PU (r6.3e fix). Saddle needs a shell FE |
| Rear actuation | **RR5 accepted:** front ear on a 5 mm 4130 bridge plate at node PM, rear ear on PB-PM with a saddle block, 2 mm wrap doubler on PB-PM. Points (L): p1 (1744.4, 298.1, 304.9), p2 (1707.7, 286.1, 326.1), RP (1736.0, 335.0, 327.2), RD (1791.1, 216.4, 338.7), eye (1718.8, 226.1, 175.0). Accepted deviations about 0.34 (travel 50.86 vs 51.2, out-of-plane 8.34°, load line 18.34). Frame FE passes. Rear rocker part must be redesigned around RR5. Issue package being written to `MR003_rear_actuation_RR5/` |
| Steering | Geometry **NOT issued**. Adopted variant TRI [-122.72, 144.75, 309.14], TRO [-104.82, 554.83, 340.33]: Ack 10.0 %, bump 0.281° RMS, tie 10.0°. Front upright loads in `runs\_dev\steer\issue\variant144\`. Waiting on rack measurements. Wheel/QR/mount r1b (D220, Lifeline 8-pin, 25×2.5 4130 column, 2× 6005, struts off the FB node) provisional at (240, 0, 605), 20° tilt. Yoke phase 29.9°, same sense |
| Cockpit | r6.3e kept. Pose B for the 95th male (knee 107°, ankle 119°, trunk-thigh 80°). Team pedals at ankle 90° don't fit the 95th male (forefoot into the rack clamps). Fix: top-hung rack clamps (about 18.7 mm static clearance on the real solid, needs measured rack), adjustable pedals (about 150 mm) for small drivers |
| Ride height / aero setup | Front springs ×1.5, front static +10 mm, packers on all four corners at 25 mm wheel travel (clearance only), FW **true static 80 mm** (T 2.1.4: nothing ahead of the front tyres below 75 mm). Dynamic minima: floor front 6.3, skid 6.4, fences 8.2 mm |
| Wings | Rear r3.1 (aero endplates, 30 mm front footplate, adjusters, mounts). Front: r3.1 in the car; **r4 proposal** delivered (CAD + map, validation report pending). r4 candidates on (d1): fw.M +0.95 / +11.35 / +8.91 (CoP 0.448), fw.L +1.36 / +10.15 / +7.89, fw.H +0.66 / +11.32 / +8.90. Keep the r3 rear wing |
| Radiators / bodywork | **Config A locked:** twin 330×350×32 double-pass cores, series, SPAL 10" puller (left), exit 0.056 m², 25.17 kW. Bodywork r1 Config A 15.0 kg, BA1 floor (Nomex, 11 mm overhang), 71 mounts. Bin Jumah BJ 16170 (team's old unit) fails |
| Intake / exhaust | rev **H2** (full detail in §5A): transverse muffler behind the rear bay, out of T 2.1.3 by at least 28 mm, vented two-layer shield, +0.71 kg. Checked on frame r6.3d, **not yet re-checked on r6.3e**. Muffler straps not designed. Primary 1 is 2.1 mm into the oil-cooler keep-out (fix at the next primary re-route). OpenWAM run on tail length (port to can 1421 mm) still to do. The SolidWorks assembly still holds rev **H1** |
| Systems | r3: brakes MC 0.70 / 15/16 in at ratio 4.60, **bias hard stop 69 %** (205 bar at 2 kN); lidded fuel collector + in-collector pump; remote oil filter at (1390, 190, 190); swirl pot at (1330, 230, 500) as fill/bleed high point; shoulder tabs at (1194, ±102.5, 678); harness routed low; tank mounts at X 865. Low-CG air-tank/fuse moves failed, so the lead said leave as is |
| Carrier plates | CP-L/R r1 pass on r6.3e loads (40 mm bottom strip needed). Topology (traction, 12 mm min member, FoS 1.5) gives 0.528 kg with a twin-leg ring-to-FL truss of about 45 mm. Other load cases still to run |
| Renders | **Done** (§5C): 720p photoreal turntable (4 s) and exploded turntable (7 s), rendered on the laptop GPU |
| SolidWorks assembly | **Last saved 20 Nov 21:07 UTC (r6.3d).** No swaps today. SolidWorks open with `MR003_CP-L_topo_r1.SLDPRT` unsaved. **Computer-use approval lapsed** |

---

## 5A. Intake, plenum and exhaust: rev H2 in detail

**Engine:** Honda CBR600RR PC37 (2006), naturally aspirated, 599 cc, bore 67.0, stroke 42.5, CR 12.0 (Mohamad 2020 gives 12.2; confirm from the manual), firing order 1-2-4-3.

**Where the numbers come from:**
- Current geometry: `MR003_ie_revH2/` and `MR003_ie_capsules_revH2.csv`.
- Tuning: `MR003_ie_revH/MR003_ie_revH_status.md`.
- Header routing: `MR003_ie_revH1/`.
- Design intent and its reasoning: Project `MR003/ie/MR003_intake_exhaust_envelopes_revA…G.md`.

**Status tags:** F = frozen (rule or measured), P = provisional (design intent, model-based), O = open.

### 5A.1 Air path, upstream to the valve

| # | Item | Geometry (car frame, mm) | Basis | Status |
|---|---|---|---|---|
| 1 | **Filter F1** | Ø110 × 120 cone, axis vertical, centre line (1312, −108, 814 → 934), behind the main hoop on the right; capsule r 55 | ΔP ≤ 250 Pa at 65 L/s. A remote filter was the only legal spot: every filter carried on the stack broke the surface envelope, the T 2.1.3 rear keep-out or the head-restraint bars (revB §3.1) | P |
| 2 | Inlet air | cold feed to F1 (shroud to a scoop); avoid under-cover air | Lap sim: intake air 25 → 40 °C costs **−1.94 uncapped / −0.25 capped** | P |
| 3 | Duct spigot | 30 mm, capsule r 40, top of the stack | | P |
| 4 | **Throttle body** | Ø48 cable butterfly, 65 mm, capsule r 45. Upstream of the restrictor (CV 1.7.1 order: throttle → restrictor → engine) | CV 1.7.1; throttle cable on the side away from the exhaust (CV 1.5.5) | P |
| 5 | **Restrictor** | **20.0 mm throat** (machine 19.95 ± 0.02). ISO 9300 toroidal-throat nozzle, inlet radius 2d = 40 mm; throat + nozzle 52 mm, capsule r 32 | CV 1.7.2. Cd = 0.9959 − 2.720 Re^−0.5 ≈ **0.990** at Re 2.6e5 (ISO coefficients quoted from memory: **confirm in the standard**). Choked flow 74.5 g/s at 25 °C, 72.7 g/s at 40 °C (Cd 1) | F (throat) / P (Cd) |
| 6 | **Diffuser** | conical, **4.0° half-angle, Ø20 → Ø42, 157 mm**, area ratio 4.40 (ideal Cp 0.948), **inside the plenum** | 3–6° is the range FS restrictor CFD favours (Raj 2016: 4° best; Singhal 2013: 6°). It fits the plenum's 170 mm depth. Alternative: 3.5° × 170 mm | P (η_rec not computed; needs CFD) |
| 7 | Stack position | on the plenum upper face, mid-depth, **Y +12** (bank centre), tilted **15° forward of vertical**. Runner-200 position: X 1368–1406, Z 769–911. Reserve runner-230 position: X 1393–1431, Z 787–929 | Top entry gives the most even cylinder-to-cylinder flow (Claywell et al.). Side entry and rev A's outboard filter broke T 2.1.3 | P |
| 8 | **Plenum** | box 140 (along the runner axis) × 170 × 330 (along Y, −153 … +177), filleted. **6.0 L net** reserved (hull 7.88 L); the hull covers both runner positions: X 1349–1547, Y −178 … +202, Z 590–799. CFRP wet layup or SLS PA12-CF, about 0.55 kg. Build it with a removable spacer to test **4.8 vs 6.0 L** | Hamilton & Lee (SAE 2008-01-3007, 600 cc four, 20 mm restrictor): gains rise beyond 8 × Vd. MRSolve 0-D filling-and-emptying model: mean restrictor flow is 0.996 of steady at 1.2 L, 0.999 at 2 L, 1.000 at 4 L and above, so **above 2 L the volume buys no steady flow in 0-D**. Cost is throttle lag: refill about 91 ms at 6.0 L, 73 ms at 4.8 L. The 6 L envelope is held until OpenWAM decides | P / O |
| 9 | **Runners** (×4) | ID **38.6** (port exit, no step), **200 mm** (reserve 230), capsule r 22.5. Y = +123 / +48 / −25 / −100. They leave the head face along the port axis from about (1263, Y, 546), bend on R 50 to a **55° lean from vertical**, and run straight into the plenum under and behind the shoulder-harness bar. Elliptical bellmouths, about 10 mm lip, protruding 20 mm into the plenum | Engelman / Helmholtz (K 2.0–2.2, port 70 ± 20 mm, c at 40 °C): 200 mm tunes **10,552–11,608 rpm**; 230 mm tunes 10,032–11,035; 150 mm tunes 11,636–12,800. Dyno bracket 150 / 200 / 230 | P |
| 10 | Flange, injectors | manifold flange bolted to the head, stock rubber insulators replaced (CV 1.3.3); injectors and fuel rail on the runners near the flange | CV 1.3.3 / 1.3.4 | to detail in CAD |

**Why the runners are shorter than the published CBR600RR numbers (250–300 mm):** those studies tune for 5,000–11,000 rpm. The MRSolve lap sim spends its full-throttle time at **10,250–14,250 rpm** (mean 11,434 autocross, 11,682 endurance). If the real band turns out lower, the 230 mm reserve is the hedge.

### 5A.2 Exhaust, engine-fixed part (headers, rigid at the head)

| Item | Geometry | Basis |
|---|---|---|
| Layout | **4-2-1, pairs 1-4 and 2-3**. Each pair fires 360° apart with order 1-2-4-3 | Junction reflection (linear acoustics): 4-2-1 gives −0.41 / −0.40 at two speeds; 4-1 gives one stronger −0.66. The choice between them is left to OpenWAM |
| Primaries | 38.1 × 0.9 SS304 (ID 36.3), **344.7 / 344.8 / 345.2 / 344.7 mm**, first 45 mm along the port axis. Two layers in X ahead of the crankcase: front layer pipes 2 and 3 (X about 1100–1127), back layer pipes 1 and 4 (X about 1131–1160) | Bell, P = 850 (180 + EVO)/N − 3, EVO 40°: 345 mm → **11,277 rpm**. ±5 mm costs nothing; ±10 mm costs about 0.1 points at most |
| 4-2 merges | **A (1-4) at (1221.9, 19.8, 165.0)**, **B (2-3) at (1172.6, 12.5, 129.2)**. Two 38.1 tubes run parallel over the last 25 mm, axes 39.2 apart, into a 2 × 38.1 → 44.45 collector | rev H1 |
| Secondaries | 44.45 tube, **94.3 / 95.3 mm**, so port → 2-1 is 439–440 mm | 2nd reflection at about 9,230 rpm, below the lap band (not priced) |
| 2-1 merge C | **(1235.2, −63.8, 152.1)**, into the 50.8 collector | |
| Collector R2a | 50.8 tube, rising to the **slip joint at (1240.9, −178.0, 227.0)** | The slip joint decouples the engine-fixed headers from the frame-hung tail |
| Bends | true arcs at **1.5 D**: R 57.15 (38.1), 66.7 (44.45), 76.2 (50.8) | standard mandrel-bend size |
| Tube gaps | at least 5.7 mm between tube surfaces (outside the 45 mm merge zone) | coordinator's 5 mm rule |

### 5A.3 Exhaust, frame-hung part (tail, can, outlet, shield)

| Item | Geometry | Basis |
|---|---|---|
| **Tail R2c** | 50.8 × 0.9, **842 mm**. Leaves the slip joint, exits the right side bay (M1-M8-CU), corners at C1 (1316.2, −357.3, 315.9) and C2 (1358.0, −331.0, 409.8) over the upper-wishbone front leg, runs straight to C3 (1770.6, −384.6, 442.0) and C4 (1849.1, −379.1, 458.8), then turns inboard into the can end at (1849.1, −301.5, 458.8). All bends R 76.2 | The H1 tail and can sat inside the T 2.1.3 keep-out (248 cm³ inside) |
| **Muffler** | 125 × 300 can, **axis transverse (+Y)** at X 1849.1, Z 458.75, Y −301.5 → −1.5. It sits behind the rear frame bay (the frame ends at X 1729), above the rockers and dampers | The first concept that met every requirement. The outboard, below-tyre-top cans were at best −9 mm short |
| **Outlet** | 50.8 stub from the can's rear face, 45 mm from the inboard end, straight rearward. **Tip (1931.6, −46.5, 458.8)** | CV 3.1.1 / 3.1.2 |
| **Heat shield** (CV 3.1.3) | Two layers on the tail from X 1279 to 1574. Layer 1: 0.5 mm polished Al reflector, 12 mm off the pipe. Layer 2: 1.0 mm perforated Al guard, 11.5 mm further out (OD 100.8), black outer face, **open (vented) ends**. Both are notched 6 mm around M8_R-CU_R, M1_R-CU_R and the main hoop | 1-D heat model `shield_heat2.py` (pipe wall 550 °C assumed, ambient 35 °C). The vented guard runs at **44 °C** (car stopped), under the 55 °C / 10 s touch limit (BS EN 13202). **Sealed, it runs at 100–107 °C and fails.** Ventilation is what matters; the gap size barely does |

### 5A.4 Rules check (FS 2027 v1.0)

| Rule | Value | Margin / state |
|---|---|---|
| CV 1.7.1 / 1.7.2 throttle → restrictor → engine, 20.0 mm | as drawn | meets |
| CV 1.8.3 / 1.8.4 nothing upstream of the throttle except the duct | duct capsule r 40 | meets as drawn |
| CV 1.3.1 surface envelope | | **NOT re-run** on r6.2 or later frames |
| CV 1.3.2 intake height | lowest intake part Z 526 (rev B), limit 350 | meets |
| CV 2.2.3 exhaust ≥ 50 mm from fuel | nearest tank part 60.4 mm (primary 3); exhaust to fuel rail 109.8 | meets. Tank must stay at X ≤ about 1032 at Z 140–340 |
| **T 2.1.3 rear keep-out** | tail 28.4, can 34.0, guard 34.7 mm (conservative tyre); 31.0 mm (CAD tyre) | min **28.4 mm** |
| CV 3.1.2 outlet ≤ 450 mm behind the rear axle (X ≤ 2000) | 1931.6 | **68.4 mm** |
| CV 3.1.2 outlet ≤ 600 mm high | top 484.2 | **115.8 mm** |
| CV 3.1.3 shield ahead of the rear axle | the guard covers X 1233–1581; the bare tail runs X 1279–1575 | covered, **only if vented** |
| CV 3.1.4 no fibrous wrap | rigid sheet | meets |
| CV 3.2.1 noise 110 dB(C) at 11,000 rpm (15.25 m/s piston speed), idle 103 | can size only; internals not designed | **O** |
| T 4.6.2 firewall at the cam cover | 40.4 mm from the template back line | depends on the seat and firewall design |

### 5A.5 Clearances (H2 against the frame r6.3d STEP; moving parts swept over dz −25 … +32.7)
- **Tail:** engine **22.3**, frame M8_R-CU_R 26.6, upper wishbone RU_R at full bump 32.4, cockpit surround 34.3 mm.
- **Can:** S1 pylon and heat shield **33.7**, rocker r1 at full droop 34.5, RW clevis 34.9, damper eye 35.3 mm.
- **Guard:** frame at the notch **6.0** (fit a grommet or clip; no contact), engine 8.4, wishbone 17.8 mm.
- **Headers:** primary 1 to ME_L-EB 39.6 mm. Engine surface gap 19.5 mm at primary 4 (below the rev B wish of 24). Lowest surface Z 105.2 (needs ≥ 100).
- **Driver template:** 177.3 mm.

### 5A.6 Performance and what the points say
- **Torque model:**
  - Source curve: `cbr600rr_dyno.csv`, stock bike, origin not recorded.
  - Restrictor: isentropic, choked at Mach 1. Cd 0.97, η_rec 0.85, pulse 0.92 and β 0.86 are **placeholders**.
  - β was fitted to a digitised restricted pull that is only valid **4,200–9,600 rpm**, which does **not** overlap the lap band.
  - Suite base: 66.2 kW at 12,950 rpm, choke onset about 13,050–13,250 rpm, 0.0665 kg/s.
- **Tuned lengths as a set:** 53.5 → 57.4 N·m at 11,000 rpm. Lap sim: **+2.03 uncapped, +0.04 capped, +1.48 FSG** at nominal amplitudes; +1.09 uncapped at low amplitudes.
- **Sensitivities (uncapped):**
  - η_rec 0.85 → 0.70 / 0.90: −5.4 / +1.0.
  - Pulse 0.92 → 0.88 / 0.95: −3.8 / +1.8.
  - Cd 0.97 → 0.99: +1.4.
  - β 0.86 → 0.82: −4.5.
- **Takeaway:** the capped score is at its ceiling, so engine work only shows on the uncapped and FSG scales. There the **nozzle, diffuser recovery and intake air temperature** outweigh any length change. Protect reliability and mass first.
- **H2 tail effect:** port → can went from 1214 to 1421 mm. Bell puts the 3rd-order reflection at about 9,520 rpm, out of the lap band. The model has no tail term, so **the sign of the torque effect is unknown**. Run it in OpenWAM.
- **Mass:**
  - H2 is +0.71 kg over H1 (tail +0.23, reflector 0.13, guard 0.33 as solid sheet; about 0.20 if 40 % open).
  - Plenum about 0.55 kg.
  - Can brackets not estimated.

### 5A.7 Intake/exhaust open items
1. **Re-check H2 on frame r6.3e** (H2 was checked on r6.3d). Re-run `ieH2b/checks_h2b.py` with the r6.3e skeleton.
2. **CV 1.3.1 surface-envelope check:** run `stageIntakeExhaust` with the r6.3e skeleton and the H2 capsules.
3. **h005 lap-sim cases** (G_hi, H_r180, H_r180_p320, G_cd, G_cd_eta80/90, G_cd_T313, flat_cd).
   - Results are in `runs\_dev\ie2\h005_revH_cases.csv`, `h005_revH_curves.csv` and `runs\_dev\mex\mrq\out\h005.txt`.
   - They have never been read. That folder isn't connected, so request access.
4. **OpenWAM model:** inputs listed in revH status §4.
   - Validate first against the stock bike curve.
   - Then decide tail length, 4-1 vs 4-2-1, and 4.8 vs 6.0 L.
   - **Needed from the team:** cam lift curves (dial gauge plus degree wheel, every 5°), port length and areas, and the service-manual valve timing.
5. **Restrictor CFD** (2-D axisymmetric; Ansys licence requested): Cd and η_rec. Plenum CFD: cylinder-to-cylinder mass flow within ±2 %.
6. **Design (no input needed):**
   - Muffler isolated straps: two straps to DHb / PM_R, about 100 mm cantilever.
   - Muffler internals for 110 dB(C).
   - Guard grommet at the 6 mm notch.
   - Reflective patch on the S1 pylon rear edge, if it is CFRP.
   - Delete the bodywork placeholder EXHAUST_SHIELD_R, or keep it as a closeout.
7. **Primary 1** is 2.1 mm into the oil-cooler keep-out. Fix it at the next primary re-route.
8. **Rear tyre definition:** the team must fix one value (485.5 / 261.5 vs 509.75 / 255.83). H2 clears both.
9. **CAD:** H2 is in the swap batch; the assembly still holds H1. Also to model in CAD: flange, injectors and rail, plenum spacer, and the stack and filter brackets.

---

## 5B. Parts register (what is final)

"Frozen" means issued: change it only through a new revision. "Provisional" means geometry exists but waits on an input or a study.

| Subsystem | Part / package | Rev | State | Where |
|---|---|---|---|---|
| Frame | Tube skeleton, 1¼" family | **r6.3e** | **Frozen** (SolidWorks part is still r6.3d) | `MR003_frame_r6p3e_skeleton.csv` |
| Frame | Tabs and doublers (52 + 18) | **r6.3f** | **Frozen** | `MR003_tabs_r6p3f*` |
| Frame | Removable bolted main-hoop braces | r6.3 | Frozen | frame pack |
| Frame | T 7.3.1 rear diagonal DLa–DHb | proposal r0 | Provisional | `details\` |
| Front suspension | Wishbones, tie rods | r1 | Frozen | `details\MR003_wishbones_r1_rh.step`, `front_tierods_r1` |
| Front suspension | F05C pushrod actuation, rocker r1, saddled ears | F05C / r1 | **Frozen** (saddle shell FE open) | `MR003_actuation_front_F05C*`, `MR003_rockers_r1_rh.step` |
| Rear suspension | **RR5** actuation points, PM bridge plate, PB-PM saddle and doubler | RR5 | **Frozen (accepted)** | `runs\_dev\rearact5\`, `MR003_rear_actuation_RR5/` |
| Rear suspension | Rear rocker | r1 | **Not redesigned for RR5** | — |
| Dampers | Öhlins TTX25 MkII | bought-in | Frozen | `MR003_dampers_TTX25_real_rh.step` |
| Uprights | Front and rear | design space r1 + placeholder | **Provisional** (topology waits on the steering issue and RR5 loads) | `uprights\` |
| Carrier plates | CP-L / CP-R | r1 | Pass on r6.3e loads; **topology r2 outline in progress** | `MR003_CP_L/R_car_coords_rh.*`, `details\topo\` |
| Drivetrain | DVT diff (bought-in), diff carrier r1, drivetrain r1 (Keizer 4×100) | r1 | Frozen (chain width open) | `details\` |
| Steering | Geometry variant144 (Ack 10 %, TRI Y 144.75) | — | **Provisional, not issued** (needs rack measurements) | `runs\_dev\steer\issue\variant144\` |
| Steering | Wheel D220, Lifeline QR, 25 × 2.5 column, 2 × 6005, mount | r1b | Provisional | `systems\steering_r1\`, `steering_wheel\` |
| Steering | NARRco rack | bought-in | Placeholder solid (measure it) | `MR003_steering_rack_NARRco_r0_rh` |
| Cockpit | Pose B (95th M / 5th F), seat (foam), top-hung rack clamps, adjustable pedals | r3 | Provisional | `MR003_ergonomics_r3/` |
| Pedals | Team pedal box | placeholder | **Placeholder** (measure it) | `MR003_pedal_box_PLACEHOLDER_r0_rh` |
| Brakes | MC 0.70 / 15/16 in, ratio 4.60, bias stop 69 %, Wilwood GP200, lines | systems r3 | **Frozen** (vendor proof pressures open) | `MR003_systems_r3/` |
| Fuel | Tank r3, lidded collector + in-collector pump, mounts at X 865 | r3 | Frozen | `systems\r3\` |
| Oil | Remote filter at (1390, 190, 190); no oil cooler (log, add above 125 °C) | r2 | Frozen | `systems\r2\` |
| Cooling | **Config A** twin 330 × 350 × 32 cores, series, SPAL 10" puller, swirl pot (1330, 230, 500) | r1 | **Frozen** | `radiator\MR003_radiator_A_r1_rh.step` |
| Bodywork | Config A shell 15.0 kg incl. BA1 floor (Nomex), 71 mounts | r1 | **Frozen** | `bodywork\r1\` |
| Aero | Rear wing + endplates + adjusters | **r3.1** | **Frozen** | `aero\` |
| Aero | Front wing | r3.1 in the car; **r4 fw.M or fw.L** | **Lead to pick** | `MR003_aero_cad_r4/` |
| Aero | FW mount F1, RW swan neck S1 | r1 | Frozen (FEA of S1 blade open) | `details\`, `aero_mounts\` |
| Intake / exhaust | Full system | **H2** | **Frozen geometry**; checks on r6.3e and OpenWAM open (§5A.7) | `ie\` |
| Electrical | BSLi-04/06 LV battery, harness, MaxxECU, dash | r0 / r3 | Frozen (BSLi bought-in) | `systems\` |
| Shifter | Pneumatic, air tank | r3 | Frozen (low-CG move rejected) | `systems\r3\` |
| Safety | Impact attenuator, firewall r1, shoulder tabs (1194, ±102.5, 678) | r1 | Frozen (lap belt T 4.5.3 parked) | root of `C:\MR003_CAD\` |
| Engine | CBR600RR PC37 | bought-in | Frozen (coolant ports to measure) | `MR003_Engine_rh` |
| Native CAD | All made-in-house parts as parametric SLDPRT: N01–N10, 122 recipes | r0 | **Macros written, not run** | `native\macros\` |

---

## 5C. Renders (done 22 Nov)

**Outputs:**
- `MR003_turntable_720p.mp4` and `.gif`: 96 frames, 4 s loop.
- Stills: front three-quarter and rear three-quarter.
- `MR003_exploded_turntable_720p.mp4` and `.gif`: 168 frames, 7 s. Subsystems fly apart, the car turns 360°, then reassembles.
- `MR003_exploded_still.jpg`.
- Locations: `/mnt/user-data/outputs/MR003_render_r0/` and `C:\MR003_CAD\render\` (with frame zips).

**Geometry rendered:**
- From the issued STEPs, not the SolidWorks assembly: frame r6.3e (true torus bends, rebuilt from the skeleton), tabs r6.3f, wishbones and tie rods r1, F05C rockers r1, TTX25s, placeholder uprights, drivetrain and carrier r1, rear wing r3, **front wing r4**, bodywork r1 Config A, radiator A r1, IE H2, systems r2/r3, steering r1, engine.
- **Not in:** topology outputs (CP-L r2, uprights), the RR5 rear rocker, and the native SLDPRT parts. They don't exist as final CAD yet.

**Pipeline:**
1. Cloud: `/home/claude/render_r0/tess3.py`. cadquery/OCP tessellation, angular deflection 0.12 rad.
2. `decim.py`: quadric decimation to ≤ 250k triangles per (subsystem, material) group, written to `ply4/`.
3. `build_all.py -- normal|exploded`: builds the Blender scene. Uses `materials.py` and `stage.py`; explode offsets are in the `EXP` dict.
4. `render_gpu.py`: Cycles, CUDA on the laptop GTX 1650, 720p, 64 samples, adaptive sampling, OIDN, about 17–22 s per frame.
5. Encode in the cloud with ffmpeg.

**Re-run on the laptop:**
- Blender is portable at `E:\Blender\blender-5.3.0-windows-x64\blender.exe`. Scenes, meshes and scripts are in `E:\MR003_render\`.
- Run `run_all.bat` (build) or `render_all.bat` (render).
- Scripts read `ROOT` from the env var `MR3_ROOT` (default `E:/MR003_render/`).
- To send new meshes to the laptop, split the zip under about 50 MB per part (`device_commit_files` limit), then check the MD5.

**Known issues:**
- In the fully exploded pose, the intake plenum goes off the top of the frame, and the front wing and nose reach the edge on some angles.
- Fix: in `build_all.py` exploded mode, move `cam.location` further back and cut `EXP['intake']` (now 1.55). About 1 h on the GPU.
- The lead asked about openings in the rendered bodywork. Check them against the bodywork r1 STEP: intended radiator exits and mount cut-outs, or tessellation gaps. If they are gaps, re-tessellate the bodywork at a finer tolerance (it was meshed at 1.0).
- Re-render after the SolidWorks swap batch and the topology parts.

---

## 6. Decisions register (latest; supersedes older docs)

| Area | Decision |
|---|---|
| Radiators | Config A twin cores; Config B (Bin Jumah) and C (out of the pods) dropped |
| Brakes | MC bores 0.70 / 15/16 in; bias stop 69 % front |
| Fuel / oil | Lidded collector + in-tank pump; remote oil filter on the left; no air-oil cooler (log oil temp, add a cooler above about 125 °C) |
| Steering | Front steer, ~10 % Ackermann, TRI Y 144.75 (no rack-end extensions), column 25 × 2.5 + 6005 |
| Cockpit | Keep r6.3e (A2 stretch rejected, −4.1 pts); rear-steer and compact rack infeasible |
| Actuation | Pushrods on the wishbones at both axles; front F05C; rear RR5 PM bridge plate (accepted with about 0.34 deviations) |
| Ride height | Front springs ×1.5, front +10, 4-corner packers, FW true static ≥ 80 mm; design a bigger FW r4 |
| Frame | r6.3e; removable bolted main-hoop braces (+about 1.8 kg, designed 19–20 Nov); lowered-brace + short swan neck rejected (T 3.8.7); S1 swan neck kept; no tube fairings |
| CG | Leave layout as is |
| CAD | All made-in-house parts native parametric SLDPRT; bought-in parts stay STEP |
| Weld basis | 305 assumed, flagged |
| Parked by the lead | Lap belt (T 4.5.3), weld basis final, novel concepts (none) |

---

## 7. Open items (priority order)

**Needs the lead:**
1. **Re-approve SOLIDWORKS 2025 for computer use.** Everything SolidWorks is blocked.
2. **Pick FW r4:** fw.M (best uncapped/FSG) or fw.L (best capped), after its validation report lands (`/mnt/user-data/outputs/MR003_aero_cad_r4/`). Also add an M/M map at the 65 mm nominal clearance if a family re-score is wanted.
3. **Measure:**
   - NARRco rack: housing OD and cross-section, clamp outline, pinion tower.
   - Team pedal box: face angle at rest, heel cup X/Z/depth, pivot, pad length, fore-aft adjustment.
   - PC37: coolant outlet and pump inlet positions.
   - Lifeline QR drawing.
   - PC37 clutch cable travel and force.
4. **Rules questions to officials:**
   - T 4.2.3: knees above the upper SIS in side view.
   - T 3.8.7 (if wing loads ever go to MH braces).
   - Tube fairings.
   - Bolted 7075 carrier plates as triangulation.
   - LVMS height.
5. **Parked:**
   - Lap belt fix (C3 ready).
   - Weld basis.
   - Vendor proof pressures: Wilwood GP200, Tilton MCs.
   - DVT inboard joint.
   - Chain width.
   - Keizer CAD.
   - Honda torques.
   - Seat buck checks: gloved QR, button and clutch reach.
   - Git commit.
   - Rear tyre definition: two in the project disagree, 485.5/261.5 vs 509.75/255.83.

**No input needed (do these):**
6. **SolidWorks, once approved:**
   - Save CP-L; run the remaining CP-L topology cases (LATL/LATR/BUMPRL/BUMPRR) and the S1 cases.
   - Build the combined r2 CP outline, then buckling (SF ≥ 2) and static checks.
   - FEA: CP-L r1, S1 blade, front rocker ear + saddle.
   - The **swap batch** (back up the assembly first): r6.3e frame part (build with the macro chain from the r6.3e skeleton), r6.3f tabs, wings r3.1 rear + chosen FW, H2, bodywork r1 A with its fix-ups and the systems r3 edits, radiator A r1, systems r2/r3, Öhlins, rockers r1, tank r3 + firewall r1, details r0, RR5 rear actuation. Steering r1 waits.
   - Then run the native macros N01–N10 and report `native_results.csv`.
   - Fresh assembly screenshots.
7. **Upright topology** (front and rear), once the steering issue and RR5 loads are final. Configs are ready in `C:\MR003_CAD\uprights\topo\`; use the blended 6/1.5 mm mesh and Intel Direct Sparse set in the study dialog.
8. **Redesign the rear rocker** around the RR5 points (HK1516 bearings, span 44). Refine the 147 g rear-ear saddle block in CAD.
9. **Intake/exhaust (see §5A.7 for the full list):**
   - Re-run the H2 clearance checks on frame r6.3e.
   - Run the CV 1.3.1 surface-envelope check.
   - Read the unread h005 lap-sim cases.
   - Design the muffler isolated straps and add a reflective patch on the swan-neck pylon edge facing the muffler (if CF).
   - Build the OpenWAM model.
10. **Mentor deck update:** new score, r6.3e/r6.3f, RR5, bodywork r1 Config A, radiators, H2, systems r3, ride-height package, wings r3/r4, MC. Positives only, no past versions.
11. **Dashboard update:** new import run with r6.3e, F05C/RR5, body-aero page, H2, car (d1), MC, per-case pickup loads.
12. **Post-freeze:** finish the refactor; port the aero and IE toolchains to MATLAB with parity tests; merge the shadows (fixed `mcApply`, T 2.1.4 FW check in `aeroFloorRules`, packer in QSS heave travel); OpenWAM; ask before committing.

---

## 8. Key file index

| What | Path |
|---|---|
| Today's status | Project `Handoffs/MR003_status_21nov_r0.md` |
| Older handoffs | `Handoffs/MR003_MRSolve_session_handoff_r1.md` (MRSolve usage, row order), `Handoffs/MR003_SSOT_r0.md`, `Handoffs/MR003_session_pause_20nov_r0.md`, `MR003/MR003_CAD_package_index_r0.md` |
| Frame | `MR003_frame_r6p3e_skeleton.csv`; `runs\_dev\frame2\r6p3e_final.mat`; r6.3e engine end forces `/mnt/user-data/outputs/MR003_details_r0/r6p3e_engine_end_forces.csv`; pickup loads `runs\_dev\mhb\final\r6p3e_pickup_loads_by_case.csv` |
| Tabs | `MR003_tabs_r6p3f/` (outputs) and `C:\MR003_CAD\MR003_tabs_r6p3f*` |
| Rear actuation | `runs\_dev\rearact5\` (RR5, FE report `RR5_fe_report.txt`); issue pack `MR003_rear_actuation_RR5/` |
| Steering | `runs\_dev\steer\issue\` (variant144, rear-steer screen, J1–J4 report); `MR003_steering_r1/` |
| Ergonomics | `MR003_ergonomics_r1/`, `_r2/`, `_r3/` (95th / 5th driver STEPs, wheel windows, knee keep-outs, footwell capsules) |
| Aero | `MR003_aero_cad_r3/`, `aero_map_MR003_r3.zip`, `MR003_aero_cad_r4/` (+ `aero_map_MR003_r4.zip`), `runs\_dev\mhb\rad\r3score.m`, `r4score.txt`, `aero_cop_r1.txt`, `rh1/rh2/rh3.txt` |
| Bodywork / radiator | `MR003_bodywork_r1/` (report, configA/B, mounts CSV), `C:\MR003_CAD\bodywork\r1\`, `C:\MR003_CAD\radiator\` |
| Intake / exhaust | `MR003_ie_revH2/` (current: note, STEP + `_rh`, capsules CSV, renders, scripts zip); `MR003_ie_revH1/` (header re-route note); `MR003_ie_revH/MR003_ie_revH_status.md` (tuning study, OpenWAM input list); Project `MR003/ie/MR003_intake_exhaust_envelopes_revA…revG.md`, `Handoffs/unify/MR003_ie_state_r0.md`; cloud scripts `/home/claude/ie2/`, `/home/claude/ieH2b/`; laptop `C:\MR003_CAD\ie\MR003_intake_exhaust_revH2_rh.step`, `C:\MR003_CAD\MR003_IE_revH1_rh.SLDASM` (in the assembly) |
| Systems | `MR003_systems_r0/` … `_r3/` (reports, mass rows, keep-outs) |
| Details / mounts / rockers / dampers | `MR003_details_r0/`, `MR003_aero_mounts_r0/`, `MR003_rockers_r1/`, `MR003_dampers_r0/`, `MR003_uprights_r1/` |
| Studies | `MR003_mhb_post_and_fairings_r0/` (lowered brace, fairings), `MR003_detail_views_r0/` (39 sheets) |
| Mass / score cars | `runs\_dev\mhb\rad\mass_r6p3e_r2.mat` (b), `_r2lowCG.mat` (c, superseded), `_r3.mat` (d), `_r3_d1.mat` (**d1, current**), `_d1_h80.mat`, `_d1_FW50.mat` (illegal FW) |
| Native CAD | `MR003_native_cad_r0/` (README, verification CSV, recipes, generators) and `C:\MR003_CAD\native\` |
| Topology | `C:\MR003_CAD\details\topo\`, `C:\MR003_CAD\uprights\topo\`; screenshots in `MR003_car_cad/progress/` |
| Renders | `/mnt/user-data/outputs/MR003_render_r0/` (cloud), `C:\MR003_CAD\render\` (MP4, GIF, frames zips), `E:\MR003_render\` (scenes, meshes, scripts, frames) |
| Final handoff | Project `Handoffs/MR003_master_handoff_r1.md` (this file), copy at `C:\MR003_CAD\MR003_master_handoff_r1.md` |

---

## 9. Lessons and pitfalls

- **Masses:** check the basis of every mass row.
  - The bodywork r0 CFRP was modelled 2 mm solid, so it was 3.4× heavy.
  - The S1 detail-view mass counted sandwich blades as solid aluminium (10.5 vs 2.3 kg).
  - The LV battery once dropped out of the roll-up.
  - The seat-shell CG used an old row.
- **Rules apply to every part, not just the one the code checks:** T 2.1.4 was only coded for the floor leading edge, so a 50 mm front wing looked legal until checked by hand.
- **Dynamic ground clearance** (T 2.2.1) needs a check at peak lap-sim corner loads. At stock springs the floor would have touched.
- **Topology:** a stiffness-to-weight study ignores buckling. Always add a minimum member size, an FoS constraint, and a buckling check on the redrawn part.
- **SolidWorks topology** is only practical with Intel Direct Sparse set in the study Properties dialog and run from the UI. The Load Case Manager fails after the static pre-run. The API call that sets the iteration limit crashes SolidWorks 2025.
- **Ergonomics:** use sourced anthropometry (ANSUR II), not guessed limb lengths. The rules template fixes only the torso and head.
- **Agents:** brief sub-agents with exact paths and hard rules. They have no Projects tool and no access to this chat's context. Resume them with SendMessage rather than respawning. When an agent runs out of context, start a fresh one with a full brief.

---

## 10. Opener for the next session

> Continue MR003 (Midnight Racing, FS 2027 v1.0). Read `Handoffs/MR003_master_handoff_r1.md` first (it overrides every older handoff), then `Handoffs/MR003_status_21nov_r0.md`. Ask the lead to re-approve SOLIDWORKS for computer use and to pick FW r4 (fw.M or fw.L). Then run §7 items 6–11 in order, keeping the 15-minute status cadence and MTT mode. The renders are done (§5C); re-run them only after the SolidWorks swap batch, or if the lead asks.
