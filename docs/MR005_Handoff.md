# MR005 handoff: SimSuite review, decisions and compute history

Midnight Racing, RIT Dubai · Formula Student 2027 (`Rules/FS_Rules_2027_v1.0.txt`) · written 4 Nov 2026, ~19:45 Dubai, at the end of the MR005 sprint.
This is the live state. `MR003/MR003_Handoff.md` and `MR003/MR003_Resume.md` remain useful background (MR002E facts, SolidWorks macro playbook) but are superseded wherever they differ.
Times are Dubai local (UTC+4), as the batch logs print them, unless marked UTC.
Paths starting `/home/claude/` refer to the cloud workspace this review ran in (a read-only repo snapshot at `/home/claude/repo`, taken 4 Nov 19:08 Dubai). They are provenance only and won't exist in a later session. Repo-relative paths refer to `C:\Users\yoges\Documents\FSAE_SimSuite`.
The main body (§0–§8) was fact-checked against the logs, CSVs and code by a separate agent, and the corrections were applied. Numbers marked *session* were computed interactively and are not in any log; re-run them before relying on them.

**Contents.** §0 read first · §1 working with this user · §2 where things live, tooling · §3 the car today · §4 what the suite can do · §5 the optimisation procedure: audit and the recommended pipeline · §6 discussions and conclusions · §7 compute history · §8 open issues, decisions owed, next steps · Appendix A capabilities (full) · Appendix B pipeline audit (full) · Appendix C engineering and compute history (full).

---

## 0. Read this first (two minutes)

1. **The car.** The latest exported package (`reports/MR005/`) is **MR005 design A**: 336.12 FS 2027 dynamic points (QSS, like-for-like), 328.1 kg with a 75 kg driver, 40.8 kg of frame tubes in 5 metric sizes, wheelbase 1595 mm. On QSS it ties MR004 (337.43) within ~1.5 pt. That 1.5 is the one bar-search discrepancy observed, not a measured σ.
   - **On the 7-DOF, like-for-like, MR005 is behind.** With no frame feedback in either car, MR005 scores 201.23 against MR004's 217.87, which is 16.6 pts worse. The MR005 front sits outside most of its own bands (RC 169 mm vs 25–50; §3.1) and is the prime suspect. Design A's compliant frame (216.99) partly masks it.
   - The **final car was decided but never built**: MR005 front + MR004's `solve_rear_carC` (shifted +45.3 mm; not the benchmarked MR004 rear `genericC`). It scores 339.88 QSS / 218.24 7-DOF, but only on design A's frame, and its rear bar sits on the 500 box ceiling. Its own frame, on the relaxed basis, was never sized or exported.
2. **Nothing is running.** The final chain and the node-constrained actuation solves were killed at ~18:53, for the reason in item 3. Since commit `10969d3` (17:46), several scripts are uncommitted (§2).
3. **The biggest technical finding: the frame model is template-first; the team's CAD practice is pickup-first.**
   - `frameMacroModel` builds a fixed MR002-lineage template: posts at each pickup's X, laterals at fixed heights. The pickups hang on it as tab feet.
   - 16 of 37 load points sit 83–227 mm off a joint or hang on 289–382 mm diff-carrier arms. They sit on 7 host members, and 5 of those are stuck: rear post, rear upper rail, engine mounts B/C/D.
   - The other 7 stuck members are the two hoops (joint fatigue) and five members carrying high loads at 30–60 mm offsets or under the lateral peaks: FBHS upper, FLFAI post, damper and rocker laterals, rear base lateral.
   - The mount-brace generator offered 8 candidates (`R.braceCandidates` in `MR005_frame.mat`, read on the device) and adopted 0. The engine is held by 4 single tubes, which is a mechanism.
   - **Agreed fix, not built:** a pickup-first ground structure, with FS T 1.1.11 node-to-node triangulation enforced only in the views the rules name (§5.3).
4. **The process finding: there is no single pipeline.** Each sprint is its own set of `tests/dev` scripts, chained by PowerShell polling and environment variables (~15 per sprint, ~40 across MR003–MR005). The specific problems:
   - The library orchestrators are unused.
   - Three scorers coexist.
   - The frame is decided last and never fed back.
   - The frame-in-the-loop pick ignores the stuck count.
   - QSS and 7-DOF disagree in sign on the no-frame-feedback case. K and mass changed together there, so stiffness was never isolated.
   - Only one structural basis was ever exported (FAT 45). Three sensitivities and a planned "relaxed" basis that never ran came on top of it.

   The recommended pipeline is §5.2.
5. **Never compare points across scoring bases.** The bases B0–B6 are defined in §7.1, and every number in this file should be traceable to a log or CSV.
6. **Corrections to numbers I gave in chat on 4 Nov:**
   - The frame floor is **28.7 kg**, not 29.8. The higher figure counted the engine's rigid tie as a tube.
   - The "rigid-frame" 7-DOF case was really **no frame feedback**: stage-1 K ≈ 2241 N·m/deg and 7.4 kg lighter. It also ran on different anti-roll bars from the QSS.
   - The **+13 pt Endurance rev-limit gain** was scored at 13/54, which fails chain wrap (118.0° < 120°). It also sits on the edge of the scan, and 13/52 at 10 500 rpm was never scored.
   - Design A's frame-in-the-loop pick chose a 12-stuck frame over an 8-stuck one, by 1.8 pts. That margin is inside the noise.

---

## 1. Working with this user

- **Tone.** Casual but eloquent and direct, with depth only when asked. Always give the engineering context, the theory, what changed and the logic. Analogies help. Teach while doing, but prioritise finishing the task.
- **"Design/Optimize X"** means derive X from the SimSuite or the project textbooks (Smith *Tune to Win*, Guiggiani, Katz); don't ask for it. Derived values must be optimal, with their assumptions checked.
- **No arbitrary numbers.** Source every limit from the FS 2027 rules, successful-team practice, the textbooks, team CAD or part spec sheets, or the SimSuite, and write the source next to it.
- **Working rhythm.**
  - Optimise the longest levers first.
  - A prompt starting "MTT:" means minimal tokens and time.
  - On long runs, send a short progress note about every 10 minutes.
  - Ask only when a wrong guess is expensive.
  - Honour conditional instructions literally.
- **Rules and scoring.**
  - **FS 2027 only**, from 4 Nov. FSAE 2027 sits behind `ruleset 'FSAE2027'`. The project instructions still say FSAE 2027, but the user's 4 Nov instruction overrides them for MR005 onward.
  - Objective: FS Alpe Adria scoring, FS 2027 D 9.1.1, full aero (no-aero only as a robustness check), Tmin from the FSG26 results.
- **Design basis.**
  - One season is enough (first-year team): 1100 km, FAT 45 plain joints, γMf 1.15, 25 mm kerb.
  - For the final frame, the user said "relax all the knobs": FAT 71 gusseted nodes, 550 km, γMf 1.0, 15 mm kerb, 1.0 kg gusset allowance, with dye-penetrant checks in service. **This was recorded as a team decision.**
  - `MR005_design_basis.csv` labels γMf 1.0 "not justified". Keep that tension visible in any package.
- **Frame CAD convention (user, 4 Nov).**
  - Nodes are created at the pickups. Some pickups are constrained to the hoops or the upper side-impact tube (USIS) to save tubing.
  - Every other pickup gets its own node, placed where tube length is optimised, with tubes from the stations, and the bay is then triangulated. The same applies to engine, diff and actuation mounts.
  - Draw one side and mirror it; draw the engine and diff as given.
  - One variables file drives SolidWorks.
  - When packaging fights the suspension, re-solve the affected corner rather than bend the frame.
- **Other standing decisions.**
  - Rack 1.2 turns lock-to-lock. Main hoop lean 8°. Tube sizes minimised: the fewest sizes within 0.25 pts of the best.
  - The tab window is derived, not user-set: 17.1–23 mm for the MM-5 rod ends.
  - Tyre: Hoosier 20.0×7.5-13 R35B on 13" rims, with no TTC data, so it's a prior with an uncertainty box.
  - Engine: 2006 CBR600RR, 14 400 rpm limiter (the dyno data ends there).
- **Hard constraints on the agent.**
  - No scheduled tasks or persistence on the user's PC (schtasks was denied).
  - Do not touch the Windows Application Control policy, which blocks `transientStep_mex.mexw64`. The user's IT admin can allow-list it.
  - Deletes in connected folders need `device_request_delete_permission`.
  - Run git through MATLAB `system()` on Windows. End commit messages with the Co-Authored-By and Claude-Session trailers. Do not push; there is no remote.
  - The user's email is for identification only.

## 2. Where things live, and tooling

| What | Where |
|---|---|
| Repo | `C:\Users\yoges\Documents\FSAE_SimSuite`, git `main`, last commit `10969d3` (4 Nov 17:46), no remote |
| MATLAB | `E:\MATLAB\R2026a\bin\matlab.exe` (`-batch`) |
| MR005 outputs (design A) | `reports/MR005/`: `MR005_variables.txt`, `MR005_summary.json`, `MR005_benchmark.csv`, `MR005_tube_schedule.csv` / `_tube_order.csv` / `_SES_tubes.csv` / `_sku_sweep.csv`, `MR005_mount_flags.csv`, `MR005_FEA_hotspots.csv`, `MR005_design_basis.csv`, `MR005_fatigue_detail_sensitivity.csv`, `MR005_frame_rules.csv`, `MR005_tab_lengths.csv`, `MR005_mounting_points.csv`, `MR005_mass_table.csv`, `MR005_gearing_scan.csv`, `MR005_endurance_map_scan.csv` |
| CAD macros | `cad/MR005_build_car_F.bas`, `cad/MR005_weldment_F.bas` (rev F = rev E topology). The rev D base macros are in the claude.ai project under `MR002E/` |
| Design A package text (draft) | Only in this session's cloud workspace (`/home/claude/docs/MR005_CAD_Package.md`), which is lost when the session ends. Its content is folded into §3 here |
| Uncommitted since `10969d3` | `tests/dev/dev_mr005_{nodes,final,lfl45,frontB,rear4,designbasis,fatsens,trail,variantB}.m`, `tests/dev/chain_mr005_final.ps1`, their `job_*.bat`, the `rp.actuationNodes` additions (`opt/ranked/evaluateActuationR.m`, `rankedParams.m`), `tests/results/kill_nodes.ps1` |
| Review snapshot | `tests/results/_handoff_snap/` (code/tests/reports tarballs + `gitlog.txt`, written for this review; safe to delete) |
| Project docs | `MR003/*` (handoff, resume, CAD packages v1–v3, brakes and pedal box), `MR002E/*` (macros, README, simulation guide), `Rules/`, three textbooks, spec sheets (`db_springs.pdf`, `fl255.pdf`, TTX25 dyno PDFs, `cbr600rr_dyno.csv`, SES spreadsheet) |

**Tooling gotchas (all hit this sprint):**
- **Long jobs.** The MATLAB MCP call times out at about 60 s. Anything longer goes in a `.bat` with `matlab -batch "setup; run('tests/dev/<script>.m')" > tests\results\<name>.log 2>&1`, started with `system('start "" /min cmd /c tests\dev\job_<name>.bat')`. Chains run via `Start-Process powershell -File`.
- **Logs** are UTF-16: strip NULs with `tr -d '\000'` before grepping.
- **The device shell is a Linux VM, not Windows.** It mounts the repo at `$HOME/mnt/FSAE_SimSuite` and has no PowerShell or `tasklist`. Run Windows commands through MATLAB `system()`.
  - Kill jobs with `Get-CimInstance Win32_Process | Where-Object CommandLine -like '*<script>*' | Stop-Process`.
  - Keep device-shell calls under 180 s; the mount is slow for big recursive scans.
- **Memory:** 15.9 GB of RAM holds about 7–8 MATLAB processes; parpool runs at 3–6 workers.
- **`parfor`** cannot call script-local functions; put them in function files (`mr005SetGeo`, `mr005ParSave`).
- **The MCP MATLAB session can lose its path.** Run `cd` to the repo, then `run('setup.m')`.
- **The transient MEX is blocked** by Application Control, so the 7-DOF runs on the MATLAB fallback at about 2–3 min per event.
- **`checkFrameRules`** takes 1.4 s per call with the CAD-surface clearance row. Use `opts.fast` inside searches; the pick re-checks with the full layer.

---

## 3. The car today (MR005)

### 3.1 Design A: exported (`reports/MR005/MR005_summary.json` unless noted)

| Quantity | Value |
|---|---|
| FS 2027 dynamic points (QSS, like-for-like, own frame) | **336.12** = accel 31.50 + skidpad 48.03 + autocross 69.62 + endurance 186.97; times 3.885 / 4.712 / 65.873 / 69.437 s |
| Without the frame feedback (stage-1 frame model) | 346.94 |
| Stations | wheelbase **1595.3 mm**; FH X 361.4; MH base X 1264.7, lean 8.0°; rear post X 1754.8; bulkhead X −427.3; diff X 1726.3 |
| Mass | **328.1 kg with a 75 kg driver** (≈ 253 kg without), 38.2 % front, CG 309 mm |
| Frame | **40.8 kg of tubes, 5 metric sizes** (16×1.0, 20×1.0, 25×1.5, 30×1.5, 30×2.0); K 1290 N·m/deg (free-free FE); 12 stuck members; 0 braces; 0 rule failures; FAT 45 / 1100 km / γMf 1.15 / 25 mm kerb |
| Springs / ride / LLTD | 43.8 / 43.8 N/mm (DBB2.25, 250 lb/in); 2.72 / 2.86 Hz; LLTD front 0.50; RC 169 / 53 mm; bars 350 / 250 |
| Front corner (`MR005_corner_metrics.csv`) | bump steer 0.085°, trail **57 mm**, Ackermann **−14 %**, caster 5.4°, KPI 8.25°, scrub 32.8 mm, anti-dive 19 %, motion ratio 0.62, transmission angle ≥ 40.2° |
| Rear corner | bump steer 0.020°, RC 53 mm, anti-squat 21 %, motion ratio 0.88, transmission angle ≥ 40.1° |
| Exchange rates | 1.208 pts/kg; 0.109 pts per 100 N·m/deg (QSS finite differences at the MR005 *seed* car, i.e. MR004 corners on the MR005 stations, `mr005_ctx.log`) |

**Out of its own bands.** The front corner misses most of the suite's target bands (`opt/kinematicTargets.m`):
- RC 169 mm vs 25–50;
- trail 57 vs 10–20 mm;
- Ackermann −14 vs 50–100 %;
- scrub 32.8 vs 0–20 mm;
- KPI 8.25 vs 4–8°;
- anti-dive 19 vs 20–30 %;
- motion ratio 0.62 (front) / 0.88 (rear) vs 0.9–1.3.

The ranked solver held bump steer and roll camber first and let the rest slide. Both front seeds converged to the same kinematics, though their actuation and frames differ, so it is the constrained optimum inside the current pickup boxes, not an optimum against those bands. Together with the 7-DOF deficit (§0, item 1), this is the strongest reason to revisit the front before CAD.

### 3.2 Decided after design A (not exported)
- **Final car = MR005 front + MR004 rear `solve_rear_carC`, shifted +45.3 mm** (`dev_mr005_rear4.m`, saved as `solve_rear_MR004.mat`; `mr005_rear4.log`): QSS 339.88 [31.50 48.85 70.58 189.0] with bars [656 500], the rear bar on its ceiling; 7-DOF 218.24.
  - Both scores are on design A's frame.
  - The 7-DOF number is not like-for-like with the earlier cars' 7-DOF runs, which had no frame feedback.
- **Relaxed design basis** (§1), sensitivity on design A's geometry (`MR005_design_basis.csv`; design A itself is 40.81 kg at FAT 45):
  - All design-basis rows are the **metric** family. FAT 71 alone gives 38.35 kg; the imperial FAT 71 run gave 37.27 kg (`MR005_fatigue_detail_sensitivity.csv`).
  - FAT 71 + 550 km + 15 mm kerb gives **37.58 kg**, with 6 stuck members: FBHS upper, damper lateral, rocker lateral, rear post, rear upper rail, engine mount B. γMf stayed at 1.15 in that row.
  - γMf 1.0 on its own saved exactly what halving the life saved (37.98 kg each). That is expected: with Miner damage and m = 5, 1.15⁵ ≈ 2.0, so the two knobs spend the same margin.
  - The full relaxed basis (all four knobs) was never run.
  - Kerb factors: 25 mm gives 3.33 / 2.73 g, 15 mm gives 2.29 / 2.05 g.
- **MR005-B rejected.** MR004's front wishbones on the MR005 stations gave +1.5 pts before the frame and +0.5 with it, but:
  - the hairpin lock comes up 0.62° short;
  - the rockers sit 21 mm off the tubes;
  - extra rack travel alone doesn't fix it;
  - the held-wishbone actuation re-solve was at 0.63–0.68° of bump steer (stage 1) when it was killed.
- **Trail fix for CAD.** Move both outer ball joints 37 mm rearward relative to the hub bore. Trail goes 57 → 20 mm with caster, KPI and scrub unchanged (`dev_mr005_trail.m` header); RC +3 mm and roll camber 0.598 → 0.574 (`CHANGELOG`). The toe-link load ratio 0.56 → 0.20 is a *session* number. The trail-fix job was killed at stage 1, so re-run it.
  - The tie-rod outer point then sits 20 mm outside the rim envelope. Re-place the steering arm and re-solve it with the rack-end height for bump steer, and use that re-solve to make Ackermann positive.
- **Driveline and brakes.**
  - Keep 13/52: 13/54 fails chain wrap.
  - The Endurance rev limit still has to be re-scored at 13/52 (item 6 of §0).
  - The brakes need 10" rotors (*session* capacity calculation; not in a log).
- **Stage 4 setup** was killed (front A obsolete). The chain logged "4 done" anyway, because it never checks outputs. Re-run setup after CAD.

### 3.3 The frame: why it is heavy and what was agreed
- **Floor.** Every tube at its lightest legal imperial size on this template gives **28.7 kg**.
  - **87 % of that (24.9 kg, 26.4 m of tube) is template-mandatory** at the FS Table 2 minimum. That figure includes the 3.4 kg rear box, which FS only partly requires (T 3.11.5), so the strictly FS-required share is somewhat lower. Hoops and shoulder bar (class A, 1.37 kg/m): 6.6 kg. SIS (class B, 0.94 kg/m): 5.4 kg. FBHS (class C, 0.74 kg/m): 3.7 kg. Rear box (C): 3.4 kg. Roll-hoop braces: 2.8 kg. Harness attachment: 1.9 kg. Bulkhead: 1.3 kg.
  - The template's own extras are only 3.7 kg, already at 0.625×0.035.
  - The lightest legal sizes sit right on the limits: class B 119.3 vs 119 mm², class A 174.3 vs 173 mm².
- **Excess over the floor.** Design A is 12.1 kg above it. About 60 % of that is bending from off-node loads: the rear box ~3.8 kg, the front pickup posts and laterals plus the FBHS upper ~2.8 kg, the engine runs ~0.7 kg. The rest is rule tubes under fatigue and the lateral peaks.
- **Mount flags** (`MR005_mount_flags.csv`):

  | Load point | Distance to a joint | Load |
  |---|---|---|
  | RLRAI / RURAI on the rear post | 113 / 197 mm | — |
  | RTLI | 83 mm | — |
  | RBCP on the rear upper rail | 227 mm | 4.8 kN |
  | ENG_A–D | 122–203 mm | — |
  | DIFF carriers | 289–382 mm arms to the post nodes | — |

  `OPT_DIFF_NODES` moves the diff load in the FE without any member that delivers it, so the CAD must design the carrier plates to the two post nodes.
- **Agreed redesign, not built** (§5.3): pickup-first ground structure; mandatory members set by FS clause; T 1.1.11 view triangulation as the admissibility test; actuation left unconstrained and made into nodes.
- **Estimate, not run:** 33.5–35.5 kg of tubes + 1.0 kg gussets; car ≈ 322–324 kg; QSS ≈ 345–347. Hold K near the validated 1290–1390 N·m/deg until the 7-DOF sign question (§5.1, item 6) is settled. Getting below 30 kg would need a smaller layout, not a better optimiser (§6, items 12–13).

### 3.4 CAD instructions carried forward
- **Gussets** at the hotspot nodes (`MR005_FEA_hotspots.csv`). Run SolidWorks Simulation there before ordering tube.
- **Nodes.**
  - Put every off-node pickup, the actuation points and the engine bosses on nodes the pickup-first way: two tubes per engine boss.
  - Diff carrier plates to the post nodes.
- **Tabs.** The RBCP tab is 31.7 mm and is flagged "pass" in `MR005_tab_lengths.csv`, but the exporter never evaluates actuation or rack tabs (`cad/exportFrameVariables.m:100-101`, `onY = false`). 31.7 mm is outside the 16–23 mm actuation window (`car/carMR004.m:22-23`), so fix it in CAD or re-solve.
- **Checks the suite does only approximately or as info rows** (verify in CAD):
  - FS T 4.6.1: the seat shell is taken as 0 mm.
  - FS T 5.7.2: pad room is checked, but the 150×150 pad is info only.
  - FS T 4.2.1: only the front actuation is passed as an obstacle for the centre band.
  - Ride: 30 mm static ground clearance, 25 mm jounce.
  - FS T 3.8.3, T 3.14.1, T 3.2.6.
  - FS T 5.5.4: shoulder-harness points 180–230 mm apart.
  - Spring fit (DBB2.25 ID 36.3 mm on the TTX25 MkII perch) and coil-bind margin.

---

## 4. What the suite can do (summary; full inventory in Appendix A)

- **Car definitions.** One `car` struct, about 370 library files, and a 13-page app. The definitions form a chain: `carDefault` (test fixture) → `carMR001` (ledger) → `carMR002` → `carMR002Eref` → `carMR003` → `carMR004` → `carMR005` (FS 2027).
- **Physics.** Closed-form double-wishbone kinematics. A QSS GGV lap sim, calibrated to the yaw-moment-diagram trimmed limit. A 7-DOF two-track transient (28 states, or 36 with wheel hop). An MF5.2-style tyre prior with an uncertainty box. The restricted CBR600RR. A 3-term load transfer.
- **Structure.** Suspension loads and link sizing. Two frame FE models: `frameTorsionFE` on the stations and `frameMacroModel` + `frameFE` on the CAD variables. Kerb strike from the 36-state model; lap-spectrum fatigue (EN 1993-1-9, rainflow + Miner). `optimizeFrameMembers` handles sizing, braces, removal and SKU merge.
- **Rules and scoring.** FS 2027 (default since 4 Nov) or FSAE 2027 for vehicle and frame rows, cockpit templates and SES classes. Three scorers: FSAE `scoring/`, FSAE-style `robustPoints` (the library optimisers), and FS `rules/fsScore2027` (the sprint scorer in `tests/dev`, plus the app's Design page and `vizFsPoints`).
- **Optimisers.**
  - Ranked lexicographic corners and the station layout search on a GP surrogate.
  - Setup, dampers, driveline, mass layout and CoP.
  - `optimizeEverything` (unused since MR001).
  - Sweeps, Monte Carlo, the tyre box, marginal returns.
- **CAD round trip.** `exportFrameVariables` → `MR00x_variables.txt` → rev E/F `.bas` macros, which are untested in SolidWorks by the agent.
- **Tests.** 348 test functions. The last full run was 24 Oct: 312 pass / 1 fail (the stale MEX) / 2 incomplete, and 53 commits have landed since. `tests/chassis` and `tests/viz` are not in the default run. The frame FE, fatigue, kerb and member optimiser have **no unit tests**. The FS scorer is tested only through the app and viz tests.

---

## 5. The optimisation procedure: audit and the recommended pipeline (full audit in Appendix B)

### 5.1 Where it got muddled (verified in code and logs)
1. **No single pipeline.** Every sprint is a new set of `tests/dev/dev_mr00x_*.m` scripts, run by `job_*.bat` and `chain_*.ps1` files that poll for files and log strings.
   - About 15 environment variables per sprint (~40 across MR003–MR005) steer behaviour, file renames switch modes, and outputs are overwritten in place. None of this is recorded in the outputs.
   - The library orchestrators (`optimizeEverything`, `optimizeSetup`, `tuneDampers`, `optimizeDriveline`, `transientGate`, `tyreRobustness`) were never called in MR003–MR005.
2. **The production scorer is a dev script.** `mr003FsDirect` / `mr005Score` load a frozen context (courses, Vc, Tmin) from `reports/MR003/*.mat`. Two library functions do the same: `kerbStrikeLoads` and `frameFatigueSpectrum`.
   - The app and library optimisers score FSAE-style.
   - The scorer's resolution is about ±1.5 pts, because the coarse bar search may stall: MR005's bars [350 250] are exactly the box centre.
3. **Wrong stage order.** Stations → corners → frame, and the frame is never fed back.
   - Stage 1 assumed K ≈ 2241 and the pre-frame mass. The sized frame came out at K 1290, below the stage-1 surrogate's own box (1500–5000), and added 7.4 kg. Together that is −10.8 QSS pts: the mass is worth ≈ 8.9 and the K ≈ 1.0 at the ctx rates.
   - That is larger than any station decision MR005 made (≤ 2.7 pts).
4. **The frame is a template**, with pickups as tab feet, against the team's pickup-first practice (§0, item 3).
   - The whole rear box is hard-coded mandatory: rear post, lower rail, upper rail, diagonal, top lateral. FS T 3.11.5 needs only a side-view-triangulated support, and two members (e.g. PT–M8 and PT–M1) would do.
   - Topology removal removed nothing in any MR004 stage-3 or MR005 run. Only the MR004 dry run removed anything: the two head-restraint bars.
   - The SKU cap can't bind: merges that add a stuck member are refused, so 8 sweep configurations gave 2 distinct frames.
   - Brace synthesis adopted 0 braces in MR005 (4 in MR004).
5. **The pick rewards under-designed frames.** The stage-3a pick maximises points and ignores the stuck count. MR005 picked the 12-stuck combination over the 8-stuck one by 1.8 pts, and MR004 did the same.
6. **QSS and 7-DOF disagree in sign.** No frame feedback scores +10.8 pts on QSS but −15.8 on 7-DOF. K and mass change together in that comparison. The 7-DOF runs also use different bars (`bestArbMMM` defaults) from the QSS scorer, and Endurance on the 7-DOF is extrapolated from the autocross ratio.
   - Hypothesis (unverified): frame compliance is acting as a balance trim for a front that sits outside its bands. The test is a 2×2 run, {K 1290, 2241} × {QSS bars, 7-DOF-retuned bars}, about 1.5 h.
   - Exchange rates are measured on QSS at the seed car and then used to trade mass against K everywhere, and K is never checked against the suite's own handling criterion: K ≥ 3–5 × (Kf + Kr).
7. **The basis drifted.**
   - One basis was exported (FAT 45).
   - FAT 71 / 90 and the design-basis table are sensitivities, run in the metric family.
   - The planned "relaxed" final basis exists only in `dev_mr005_final.m`, whose header still describes the older basis, and it never ran.
   - The benchmark labels and the committed CSV no longer match the script that writes them.
8. **Half-wired features.**
   - Node-constrained actuation has never produced a feasible solve: the MR004 front was infeasible and the MR005 rear had an error of 2.0. The MR005 front was on track (error 0.007 at stage 1) when it was killed.
   - `OPT_DIFF_NODES` changes the FE with no member behind it.
   - The pedal tray is applied after the station search.
   - Actuation clearance and node constraints are not persisted on the car, so later re-checks are weaker than the solve.
9. **Bugs.**
   - Stage 5 keeps a gearing that fails chain wrap (it only warns).
   - The rev-limit optimum is unbracketed.
   - The chain marks stages done without checking their outputs (stage 4 was logged "done" after being killed).
   - `dev_mr005_final.m` overwrites `stage3a.mat`.
   - `MR005_layout.mat` saves B and S that disagree on the pedal clearance.
   - `dev_mr005_stage3c` appends to the variables file, so it isn't idempotent.
   - `frameMacroModel` doesn't read `N_BRACE` / `SKU_*`.
   - `OPT_*` defaults differ between the exporter and the FE/macro.
10. **Stale documentation.** `AGENTS.md` and `README.md` stop at 25 Oct. The CHANGELOG has no MR004 entry. The registry's source tags describe `carDefault` only.

### 5.2 Recommended pipeline ("the most optimised car")
**Principles.**
- One scorer object with an explicit fidelity (`qss`, `qss-fine`, `qss-tyrebox`, `7dof`) and a measured noise σ. Bars are solved once per car and reused by every fidelity.
- Never rank on differences under 2σ. Below that, decide on rule margin, load or manufacturability.
- Search on QSS; accept on 7-DOF plus the tyre box.
- Rules decide only what the rules name; loads decide the rest.
- Pickups come before the frame.
- Every pick is lexicographic: rule failures first, then stuck members, then points.
- Close the loop once: frame mass and K go back to the station stage.

| # | Stage | Free | Objective / fidelity | Gate |
|---|---|---|---|---|
| 0 | Context and regression | — | re-score MR002E…MR005 at `qss-fine` and `7dof` on the same bars; measure σ | bench reproduces within σ |
| 1 | Package / stations | stations, wheelbase, free components (pedal tray included) | GP proposes, direct `qss-fine` ranks; frame mass and K from the previous pass's frame model (box K 1000–5000) | full rules; beat the reference by > 2σ, else keep it |
| 2 | Corners | hardpoints in packaging volumes (inboard pickups free along their bays) | ranked targets **plus** hard bands for RC, trail, Ackermann (or a signed waiver); a low-priority frame proxy Σ\|F\|·d(pickup, nearest rule node) | feasible; bands met; constraints persisted on the car |
| 3 | Frame synthesis (§5.3) | members (ground structure) + sizes | min mass subject to ratios ≤ 1 on the declared basis, K ≥ 3 × (Kf + Kr) | **zero stuck**; T 1.1.11 view checks; T 3.2.1 classes |
| 4 | Pick | front × rear combinations, each with its own frame | lexicographic (fails, stuck, points) | top two within 2σ go to 7-DOF |
| 5 | Close the loop | — | if \|Δm\| > 2 kg or K is off by > 25 %, back to stage 1 | stable pick (about 2 passes) |
| 6 | Setup | bars / camber / toe per event, then dampers on 7-DOF (`tuneDampers`) | QSS + MMM, then 7-DOF | `transientGate` no worse |
| 7 | Driveline / efficiency | sprocket, Endurance map | QSS + fuel model (FS incl. D 9.4) | packaging rows as **constraints**; optimum bracketed |
| 8 | Acceptance | — | like-for-like vs MR004/MR005 at `qss-fine`, `7dof`, `qss-tyrebox` | wins by > 2σ on QSS; not worse than −2σ on 7-DOF; tyre-box win rate ≥ 80 %; compliance budget met |

**Budget** on the user's PC: about 12–14 h wall clock (one night and a morning), against about 5 h for MR005, which had no closing pass and no gates. The frame-synthesis cost is a guess until prototyped.

### 5.3 Frame synthesis: pickup-first ground structure, rules only where the rules speak
- **Nodes.**
  - Rule nodes from the stations: bulkhead corners, FH base / USIS / brace attach / top, MH base / USIS / brace attach, brace foot PT, harness-bar ends.
  - One node per load point at its tab foot: wishbone pickups, toe link, rack, rocker pivot, damper eye, engine bosses, diff-carrier points, seat and harness points.
- **Mandatory (named by the rules).** Hoops (T 3.9, T 3.10). Bulkhead (T 3.13). FBHS upper / lower / diagonal (T 3.14.1). SIS upper / lower / diagonal (T 3.15.1). MH braces (T 3.11.1–4). FH bracing (T 3.12.1). Shoulder-harness bar and its bracing (T 5.5). Harness attachment tubes.
- **The T 1.1.11 test is a constraint, not a template.** Node-to-node triangulation means a planar pin-jointed truss with no mechanism in the projected plane.
  - Apply it to the main-hoop bracing support in side view (T 3.11.5: PT supported back to the two SIS nodes on the main hoop; two members suffice).
  - Apply it to the FBHS (T 3.14.1) and SIS (T 3.15.1) in side view as regression checks.
  - Implementation: project the bay, pin the support nodes, assemble the 2-D truss stiffness. A bay node is triangulated when its rows of the stiffness null space are zero; that is basis-independent, and collinear split nodes don't trip it.
  - T 3.11.5 doesn't name its plane. Side view is the natural reading, but send an FS rules query.
  - Also in the admissibility set:
    - T 3.8.1: both roll hoops integrated by node-to-node triangulation or equivalent.
    - T 3.14.1: triangulated bracing to the main hoop if the upper FBHS is > 100 mm above the USIS.
    - T 3.15.2 via CV 1.3.2: if any intake part is < 350 mm above the ground.
- **Free (loads-only, non-structural T 3.2.5 tubing allowed).** The floor, the roof, the rear view, all posts and laterals.
- **Candidates.**
  - Node pairs 80–600 mm long, at least 30° weld angle, clear of keep-outs. The first ~45–50 mm from a foot is the bracket's own, so it's exempt from keep-outs.
  - Include the engine bosses (two tubes each) and left–right laterals.
  - Reuse `placeable`, `tubeAngle` and the keep-out sets from `addBraceCandidates`.
- **Optimiser.**
  - Start from the mandatory set plus, for each pickup, the two shortest candidates that triangulate it in its principal load plane.
  - Run greedy add/remove with the existing fully-stressed sizing, SKU merge and fatigue.
  - Removal is admissible only if the view test still passes and K stays ≥ Kmin.
- **Export and CAD.** The existing support covers it: a removed member exports `SKU_<MEMBER> = 0` (the macro skips it) and an added member exports as `BRACE<k>_*`. Longer term, generalise this to `NODE<k>` / `MEMBER<k>` rows, keep the `OPT_*` template only for hoops and bulkhead, and make `frameMacroModel` read the same rows.

### 5.4 Minimal refactor, in order
1. Move the scorer and its context into the library (`scoring/fsScoreCar.m`, `data/scoring/`). Make `kerbStrikeLoads` and `frameFatigueSpectrum` take their tracks explicitly.
2. Move the helpers out of `tests/dev`: `mr005Frame` → `structure/sizeFrame.m`, with single copies of `translateCorner`, `setGeo`, `withKerbFactors`, `appendCadVariables` and the actuation sets.
3. Write one declarative car spec (e.g. `car/specs/MR006.m`) carrying the layout, variant flags, every frame switch, the design basis, the ruleset and the scorer. The exporter writes every `OPT_*`, and the FE and macro error on a missing one.
4. Persist the actuation clearance and node constraints on the car.
5. Turn the stages into functions with a run manifest (input hashes, commit, config, gate results) under one MATLAB driver `runPipeline(spec)` using `parfeval`. Retire the chains, env vars, renames and appends.
6. Use the lexicographic comparator everywhere, treat packaging rows as constraints, and add output-existence checks.
7. Build `structure/frameGroundStructure.m` and the triangulation test in `checkFrameRules`.
8. Rewire `optimizeEverything` to the new stages, or mark it legacy.

---

## 6. Discussions and conclusions

### 6.1 The MR005 sprint (4 Nov): brief, questions and conclusions

Times are Dubai local (UTC+4), as the batch logs print them. Sprint clock: 13:35 → cap 19:35 (09:35–15:35 UTC).

#### The brief (user, verbatim)
"Stop all optimization runs. Run MR005 from scratch, optimize everything. I want the closest to a winning car the SimSuite can produce. Run through all the stages, aim to AT THE LEAST tie with the best computed car config from earlier. Minimize number of tube sizes. Only follow FS regulations, not FSAE (2027). Inform the SimSuite of any information from part spec sheets (already uploaded, just check)." + "This will be the last optimization sprint. After this it's straight to CAD. Plan for a 6 hour timeline to export the CAD package (at most, earlier is better). Make a new Percy template if required, but use the current as reference."

#### What was built and run (design A)
| Step | What | Result |
|---|---|---|
| Spec-sheet audit | DBB2.25 springs 250–750 lb/in (43.8–131.3 N/mm, `car/carDefault.m`, `carRegistry.m`); TTX25 MkII anchors 715/614 N, LS:HS 0.10, 11 C12/R12 curves digitised (`kinematics/data/`); Hoosier 20.0×7.5-13 R35B 5.44 kg in `mass/unsprungModel.m`; rotor effective radius 0.872 R_o (FL255 pad) | engine dyno and SES steel unchanged |
| FS-only rules | `rules/checkFrameRules, sesTubeCheck, cockpitTemplates, checkRules`, `structure/tubeCatalogue, frameMacroModel`, `chassis/frameStations, frameCornerBoxes, buildTolerance`; FSAE behind `ruleset 'FSAE2027'` | T 3.2.1 Table 2 classes with no OD minimum and no rounding tolerance; harness-bar struts class B |
| Stage 1 (stations, wheelbase free) | GP surrogate + `optimizeFrameLayout` from seeds L 1530 / 1585 / 1650 + MR003 v3 stations; ranked on the **direct** sim (surrogate hold-out R² 0.76–0.78 mis-ranked) | L 1568.3 → 347.34; L 1585 → 347.85 but infeasible (engine 8.1 mm from a tube, limit 15); **L 1595.3 → 349.12, picked**; reference 1550 → 346.45 |
| Stage 2 (corners) | ranked solves, packaging inside the solve (transmission angle ≥ 40°, 15 mm actuation-to-tube clearance, FLFAI post, pedal tray, bump steer first, real spring catalogue); seeds MR004 corners and generic | both front seeds converged to the same corner |
| Stage 3 (frame in the loop) | every front×rear pick gets its own sized frame (FS classes, 1100 km fatigue FAT 45), but on the *seed* car's kerb factors, fatigue spectrum and exchange rates; then a direct score and the SKU sweep | pick front_car + rear_car: 346.94 without frame, 336.12 with the 5-size metric frame (40.8 kg tubes, K 1290 N·m/deg, 12 stuck members, 0 braces); imperial stays at 7 sizes for every k (40.84 kg, 337.58) |
| Realism (7-DOF) | MATLAB fallback transient, ~2–3 min per event | MR005 216.99 (QSS 336.12); MR004 217.87; MR005 without frame feedback ("nf": stage-1 K ≈ 2241, 7.4 kg lighter) 201.23 vs its QSS 346.94; the 7-DOF runs used `bestArbMMM` default bars, not the QSS scorer's; autocross QSS→transient +9–12 % (MR002E +0.1 %) |
| Stage 4 setup | per-event setup + damper picks | killed: front A obsolete (the chain still logged "4 done"); re-run after CAD |
| Stage 5 driveline | gearing + endurance map scan, FS incl. D 9.4 Efficiency (EFmin assumed) | baseline 13/52 387.28; 13/54 387.37 fails chain wrap (118.0° < 120°) but the script kept it anyway; 13/54 + Endurance rev limit 10 500 rpm 400.44 (+13). The +13 is at the wrong ratio and sits on the scan edge: re-run at 13/52 with a wider scan before using it |
| Brakes | capacity on the GP200 + pedal box | 10" rotor needed (*session* calculation, not in a log) |
| Commit | `10969d3` "MR005: final pre-CAD sprint …" (98 files) | later scripts not committed (list in §Handoff state) |

Benchmark, one scorer (`tests/dev/mr005Score.m`, FS 2027 D 9.1.1, full aero, MR003 ctx, FSG26 Tmin), like-for-like = each car's own frame by the MR005 method: MR005 336.12 · MR004 337.43 · MR003 v3 332.66 · MR002E 207.55 (QSS collapse: ayScale 0.81, stability-bound MMM limit). MR005 vs MR004 is a tie: scorer noise is ±1.5 pts from the coarse anti-roll-bar search (two frames with equal optimiser points differed by 1.5 pts).

#### Questions asked and conclusions (chronological)
1. **Reduce trail without touching the rest of the geometry?** Move both outer ball joints rearward relative to the hub bore (an upright change; pickups stay). 37 mm rearward: trail 57 → 20 mm one-for-one; caster/KPI/scrub unchanged; RC +3 mm; roll camber 0.598 → 0.574; bump steer 0.085 → 0.082°. Anti 19.0 → 18.6 % and toe-link load ratio 0.56 → 0.20 are *session* numbers, not in any log. Catch: the tie-rod outer point then sits 20 mm outside the rim envelope → re-place the steering arm and re-solve it with the rack-end height for bump steer (use it to make Ackermann positive). A trail-fix job was started and killed when the final-car plan changed.
2. **Will weight drop / is the steering trade worth it? Could another optimisation instance find a faster car?** Yes in principle: local multistart optima, a surrogate with R² ≈ 0.77, and ±1.5 pts scorer noise mean a re-run can land elsewhere. Remedies discussed: rank on the direct sim, more seeds, frame in the loop, decide ties on load/manufacturability.
3. **How is MR005 faster despite being heavier; is the front final?** Decision: **final car = MR005 front + MR004 rear `solve_rear_carC` (+45.3 mm)** (`solve_rear_MR004.mat`): QSS 339.88 (vs 336.12), 7-DOF 218.24 (vs 216.99), both on design A's frame. Not like-for-like with the earlier cars' 7-DOF: with no frame feedback, MR005 is 201.23 vs MR004 217.87.
4. **MR005-B (MR004 front wishbones on MR005 stations) + cut weight + extensive suspension search.** +1.5 pts before the frame, +0.5 with it, better steering (Ackermann +100 %, trail 47 mm), but infeasible: hairpin lock 0.62° short at L 1595, rockers 21 mm off the tubes, rack travel alone fails, and the held-wishbone actuation re-solve was at 0.63–0.68° bump steer (stage 1) when killed. **Rejected**; jobs killed.
5. **Lower the fatigue class / design load?** Design-basis sensitivity (`MR005_design_basis.csv`, design A geometry, **metric** family; imperial FAT 71 gave 37.27 kg): FAT 71 (gusseted nodes) 38.35 kg; +550 km life 37.98; +15 mm kerb 38.05; γMf 1.0 37.98 (labelled "not justified" in the file); FAT 71 + 550 km + 15 mm kerb 37.58 kg, 6 stuck. Kerb factors: 25 mm → 3.33 / 2.73 g, 15 mm → 2.29 / 2.05 g. **Team decision ("relax all the knobs"): FAT 71 + 550 km + γMf 1.0 + 15 mm kerb, gussets with a 1.0 kg allowance, dye-penetrant checks in service.** One season is enough for a first-year team.
6. **Constrain the damper and rocker axis to a node?** Built the node-window actuation constraint (`rp.actuationNodes`: pivot/damper eye within a window of 3-D joints of the host rail; windows 25.4 then 50.8 mm, 10 starts) and launched front + rear solves at 18:30. After 14 min the front was at stage 1 (motion ratio 0.624, error 0.007), the rear at motion ratio −1.11, error 2.0 (only two candidate nodes). **Killed at ~18:53**, because the user's convention (below) is to create nodes at the actuation points, not move actuation onto existing joints.
7. **What gets the frame to the late 20s?** "Let's do all, and also consider the topology change." Chain `chain_mr005_final.ps1` (node solves → final export on the relaxed basis → FAT 45 like-for-like → imperial-first SKU sweep with topology removal → 3c → realism) was launched; it never got past the node solves and was killed with them.
8. **Why aren't pickups, engine and diff mounts already on nodes? / "The SimSuite and CAD always created nodes at the pickups … did this change?"** Nothing in the frame topology changed in MR005 (rev E). What changed (MR004 review, morning of 4 Nov) is that the FE now loads each pickup at its CAD tab foot instead of the nearest mesh node, which exposed the bending. `frameMacroModel` builds a fixed template: hoop pickups sit at joints; front-leg pickups get a post at their X but sit mid-post in height; rear-post pickups RLRAI/RURAI are 113/197 mm from a joint; toe link 83 mm; rear rocker 227 mm on the rear upper rail (4.8 kN); engine mounts A–D 122–203 mm; diff carriers reach the post nodes through 290–380 mm arms (`MR005_mount_flags.csv`).
9. **"What do you mean by pickup-node lateral? In MR004 I drew each station to the pickup, then triangulated the bay."** The user's process is **pickup-first**; the SimSuite is **template-first** (posts and laterals at fixed heights, pickups hung on as tab feet, then a mount-brace generator patches pickups to nodes). In MR005 the generator produced only 8 candidates (none for RLRAI/RURAI, engine bosses excluded in code, no diff, no left–right laterals survived the keep-outs) and adopted 0 (`N_BRACE = 0`). The engine hangs on 4 single tubes: 4 pin-ended bars cannot hold a rigid block's 6 DOF, so they bend; pickup-first gives 2 tubes per boss.
10. **"Use the regulations to define the topology optimisation; bays only need to be fully triangulated in certain views."** Agreed. FS T 1.1.11 defines node-to-node triangulation in a projected plane. Required: both roll hoops tied in (T 3.8.1); FBHS side view (T 3.14.1 / T 1.1.6, plus bracing to the MH if the upper FBHS is > 100 mm above the USIS); SIS side view (T 3.15.1); main-hoop bracing support (T 3.11.5, plane not named — side view is the natural reading); multi-piece FH (T 3.10.2); MH bends (T 3.9.3); T 3.15.2 via CV 1.3.2 if any intake part is < 350 mm above the ground. Floor, roof and rear-view triangulation are not required: they should exist only when the stiffness pays. Encoding: project the bay, treat it as a pin-jointed planar truss; a node is triangulated when it has no component in the stiffness null space (rank 2n − 3 for the bay). The template currently marks the whole rear box mandatory (`frameMacroModel.m` lines ~157–181); FS only needs a side-view-triangulated path from the brace foot to the two SIS nodes on the main hoop.
11. **Estimated mass and performance after those changes?** Estimate (not run): tubes 33.5–35.5 kg + 1.0 kg gussets; car + driver ~322–324 kg; QSS ~345–347 (final car 339.88 + 1.21 pt/kg × ~4–6 kg); plus up to ~+13 pts of Efficiency from an Endurance rev limit, once re-run at 13/52 (the stage-5 number used 13/54, which fails chain wrap). Hold K near the validated 1290–1390 N·m/deg rather than trading it at the QSS rate, because QSS and 7-DOF disagree on stiffness: the no-frame-feedback MR005 (stage-1 K ≈ 2241, 7.4 kg lighter — not a rigid frame, as I first said) scored +10.8 on QSS but −15.8 on 7-DOF.
12. **Why is the floor so high?** Floor = every tube at its lightest legal imperial size on the current template = **28.7 kg** (an earlier 29.8 kg figure wrongly counted the engine's rigid tie). 87 % (24.9 kg, 26.4 m) is template-mandatory tube at the FS Table 2 minimum (this includes the 3.4 kg rear box, which FS only partly requires): hoops + shoulder bar (A, 1.37 kg/m) 4.8 m / 6.6 kg; SIS (B, 0.94 kg/m) 5.7 m / 5.4 kg; FBHS (C, 0.74 kg/m) 5.0 m / 3.7 kg; rear box (C) 4.5 m / 3.4 kg; roll-hoop braces 3.0 m / 2.8 kg; harness attachment 2.0 m / 1.9 kg; bulkhead 1.4 m / 1.3 kg. The template's own extras are 3.7 kg at 0.625×0.035. Lightest legal sizes are already at the limit (class B 119.3 vs 119 mm²; class A 174.3 vs 173 mm²). Mass is length × kg/m: lowering the floor means a smaller layout.
13. **Why can't we get a smaller car?** (interrupted while gathering data; answered here) Each dimension is pinned by a rule, the driver or a part (values from the MR005 frame rules / stage 1 logs):
    - Cockpit width: FS T 4.1.1 cockpit-opening template margin at the USIS **2 mm** (binding).
    - Front bay: the heel/pedal box. Keeping the 25 mm FS T 3.20.1 clearance is binding (0 mm puts the heel 1.8 mm over the lower FBHS against the 3 mm tolerance); Percy hip-to-pedal 925 mm vs the 915 mm template.
    - Rear: CBR600RR + chain + diff; engine-to-tube 18.1 mm vs 15 mm; the L 1585 seed failed this (8.1 mm).
    - Height: helmet to FH-top/MH-top line 61.3 mm vs 50 (FS T 4.3.1.a); FH top 8.6 mm above the steering wheel (T 2.8.8).
    - Wheelbase: FS T 2.9.1 ≥ 1525 mm; the direct sim preferred 1595 (349.12) over 1568 (347.34) — longer scored better, so shorter is not free.
    - The big "smaller car" levers are the powertrain and the driver envelope, which all team drivers must fit. A single-cylinder engine would be lighter and shorter, against less power; price it in the suite before deciding. Neither is in this sprint's scope.
14. **"The optimisation process has gotten muddled — review the codebase and procedure, write a handoff."** → this document.

#### Handoff state of the compute (19:10 Dubai)
- **Nothing is running** on the user's computer (chain + node solves killed ~18:53).
- Latest exported package in `reports/MR005/` = **design A** (MR005 front + MR005 rear, FAT 45 basis, 5-size metric frame, 40.8 kg). The **final car** (MR005 front + MR004 rear, relaxed basis, pickup-first nodes, FS-defined topology) has **not** been exported.
- Committed: `10969d3`. Not committed: `tests/dev/dev_mr005_{nodes,final,lfl45,frontB,rear4,designbasis,fatsens,trail,variantB}.m`, `chain_mr005_final.ps1`, related `job_*.bat`, the `rp.actuationNodes` changes. Draft MR005 package text: `/home/claude/docs/MR005_CAD_Package.md` (design A).
- Snapshot tarballs for this review were written to `tests/results/_handoff_snap/` (safe to delete).

#### Pending implementation (agreed, not started)
1. `frameMacroModel`: FS 2027 mandatory set by clause; rear post / lower rail / diagonal / top lateral optional subject to the T 3.11.5 check.
2. New `rules/frameViewTriangulation.m`: the T 1.1.11 planar-truss null-space test per bay and view; used as the admissibility test for member removal and reported in the frame rules.
3. Pickup-first ground structure in `addBraceCandidates`: engine bosses included; candidate ends at station nodes and neighbouring pickup feet; up to ~600 mm; 4 per load; the first ~45–50 mm from a foot exempt from keep-outs (the bracket's own); plane rule relaxed for engine bosses. Diff stays on the two post nodes (carrier plates) and is flagged for CAD.
4. Use unconstrained actuation (no node windows) and let the ground structure make the actuation points nodes.
5. Re-run on the relaxed basis: final export → imperial-first SKU sweep with topology → 3c → 7-DOF realism → package. Estimated ~2 h of code + compute.
CAD side already supports it: removed members export `SKU_<MEMBER> = 0` (the macro skips them) and added members export as `BRACE<k>_*`.

### 6.2 Earlier conversations (claude.ai chats in the FSAE project, before this session)

| Date | Chat | What was decided or found |
|---|---|---|
| 23 Oct | [FSAE_SimSuite HandOff](https://claude.ai/chat/0946ced9-d391-45c0-968f-9e256f545f73) | State reconstructed from disk (code at 16 Oct). `AGENTS.md` written (mirrored as project `claude/AGENT_GUIDE.md`). Git initialised (`ab75f03`, 718 files; `25000d2`); no remote. Open issue then: the ranked optimiser's rear bump-steer stage (6.59° vs 0.02°). |
| 23 Oct | [FSAE_SimSuite refactor status](https://claude.ai/chat/ac9f8854-a586-4dfa-a5b6-1139cf21dea7) | Behaviour-preserving clean: 283-test baseline (one failure = Windows Application Control blocking the transient MEX), codeIssues 113 → 67, `archive/_to_delete` removed. Rear bump-steer miss diagnosed as a priority trade (rollCamber/rcHeight holds cap it at ~5.85°), later fixed by `rearBumpSteerFirst`. Status Doc "FSAE_SimSuite — Status & Design-Readiness". |
| 23–26 Oct | [FSAE SimSuite Development](https://claude.ai/chat/3e736672-4b61-4511-8cf2-5bc3c90d090b) | Tyre prior with explicit uncertainty (no TTC); solver-informed aero targets; mass layout; steering 1.2 turns lock-to-lock; all v6 geometry discarded → **MR001** from scratch with every input confirmed; compliance + torsion modelled; marginal returns; QSS kept alongside the 7-DOF; a +41.6-pt setup result rejected by the transient stability gate (→ ride-frequency band); **MR002** = re-solve with CAD-driven constraints (pickups on hoops/nodes, half-widths, rack packaging, half-shaft clearance). |
| 25 Oct | [Pseudo-forced induction intake](https://claude.ai/chat/4d8dd844-879a-42b5-a3ab-fa08be072784) | Ram air < 1 % power at FSAE speeds, likely net-negative with scoop drag; only an inlet above the Main Hoop is clearly legal. Flagged: `cbr600rr_dyno.csv` looks like the stock unrestricted curve, and `beta = 0.86` matches the torque ratio, not the power ratio — verify. |
| ~26 Oct–2 Nov | [MR001 tubular frame CAD](https://claude.ai/chat/6fa110df-6cea-4e4f-b763-69fecc0e7669) | Bulkhead-on-the-axle bug traced to a stale driver-position assumption; SolidWorks macro flow (variables file → reference sketches → assembly → weldment) using the team's `Size{A,B,C,D}.SLDLFP` profiles; Python beam FE; rear pickups moved outboard for 8–25 mm tabs; main hoop leaned 8.5° (Percy); the lap sim's reward for soft rear compliance found and treated as an artefact; MR002E final check passed geometry, failed mass layout (38.6 % front vs ~44 % optimum) and frame K. → `MR003_Handoff.md`. |
| ~2 Nov | [FSAE engineering and SimSuite](https://claude.ai/chat/756441ed-441d-46ba-a619-f9f275bfec52) | Ranked performance levers: tyre utilisation, mass and rotating inertia, restricted-engine tuning, traction/launch control, then staged aero. Do-now ideas: intake/exhaust tuning, 3D-printed moulds, TC/LC with a ghost-lap tool, diff tuning; pilot AM uprights; park active aero, turbo, hybrid, interconnected suspension, torque vectoring. |

### 6.3 Conclusions carried from MR002E–MR004 that still hold
- **Rank geometries with rigid links.** The sim rewards rear toe-in under load, so softer tabs and links "win". That is a modelling artefact; check derived compliance afterwards (`MR003_Handoff.md` §6.5).
- **The QSS can mis-rank** a car whose MMM limit is stability-bound: MR002E with the built-up unsprung model gets ayScale 0.81 → 207.9 pts, while the 7-DOF puts it 0.12 s *ahead* of MR004 on autocross. The transient is the arbiter there.
- **Surrogates screen, the direct sim ranks.** The MR005 GP (hold-out R² 0.76–0.78) ranked the three wheelbase seeds in reverse order.
- **Design the tab, lean and clearances into the pickup boxes before the first solve.** Re-solving afterwards cost MR002 three rounds.
- **Bump steer first, then hold it** (MR004). MR003 v3's front reached 0.73° RMS because roll camber was held first and the rack sat above the pedal box.
- **Rocker transmission angle ≥ 40°** (Norton). The first MR004 rockers were 6.5–35°, which multiplied the pivot loads (13 kN at the rear pivot).
- **Loads.**
  - Pickup loads exclude unsprung inertia; they were about 17 % high before.
  - The free-free torsion test replaced an 8-pickup test that overstated K by 27–37 %. The old 2.3× K scale had no traceable test and was dropped.
  - The engine mass sits on a CG node.
- **Masses.**
  - The built-up unsprung model (MR005: 13.56 / 14.75 kg per corner, with the real tyre) cost MR003 v3 12.5 pts against the 12.5 kg placeholder.
  - Sizing every car's own frame by one method costs 8.3–10.8 pts (MR002E 0.4, already collapsed).
- **The pedal box drives the front bay.** FS T 3.20.1 moved the MR003 v3 bulkhead to X −527.3, which added 147.6 mm of front bay, about 0.9 kg and −3 % K. Keeping the 25 mm clearance is binding in MR005.
- **MR003 never beat MR002E** as designed (353.4 vs 354.8). MR005 vs MR004 is a tie. Since MR002E, the suite has found constraints faster than it has found speed, which is a reason to fix the process before chasing points.

---

## 7. Compute history (summary; the full run log is Appendix C §2)

### 7.1 Scoring bases (never compare across them)
| Code | Basis |
|---|---|
| B0 | MR001/MR002 (25–26 Oct): QSS event times, FSAE-style points |
| B1 | MR003 step 1 (2 Nov): uncalibrated QSS, none/front/full aero; superseded |
| B2 | "As designed" (3–4 Nov): FS 2027 D 9.1.1 dynamic (no Efficiency), full aero, MR003 6-course ensemble, FSG26 Tmin, QSS calibrated to the MMM trimmed limit, `bestArbMMM` bars, 14 400 rpm, rigid links, 12.5 kg/corner unsprung placeholder (MR004's 346.30 already has its built-up unsprung model), frame unchecked |
| B3 | MR004 stage 3: B2 + built-up unsprung + MR004 frame sized by the member optimiser |
| B4 | **MR005 like-for-like**: `mr005Score` + real-tyre unsprung + real spring catalogue + each car's own frame by the MR005 method (FS classes, own 25 mm kerb, 1100 km FAT 45 fatigue, free-free K) |
| B5 | 7-DOF transient (accel/skid/autocross; Endurance by the autocross ratio), scored against the QSS-based Tmin: relative only. MR002E/MR003/MR004 ran with **no frame feedback**; compare them with MR005 "nf", not with MR005 design A |
| B6 | Stage 5: FS 2027 **with** Efficiency (D 9.4), uncalibrated fuel model, EFmin assumed |

### 7.2 Benchmark at a glance
| Car | B2 as designed | B4 like-for-like | B5 7-DOF | Note |
|---|---|---|---|---|
| MR002E | 354.79 | 207.55 (invalid: QSS collapse) | 216.59 | reference car of MR003 |
| MR003 v3 | 353.40 | 332.66 (42.6 kg tubes, K 1202) | 214.82 | |
| MR004 | 346.30 | **337.43** (40.9 kg, K 1288) | 217.87 | best earlier car |
| MR005 design A | — | **336.12** (40.8 kg metric 5 sizes, K 1290); 337.58 imperial 7 sizes | 216.99 (with frame: not like-for-like) | exported |
| MR005 front + MR004 rear_carC | — | 339.88 on design A's frame (not re-sized) | 218.24 (with frame) | final-car decision |
| MR005, no frame feedback | — | 346.94 | **201.23** (like-for-like with the rows above: 16.6 behind MR004) | QSS/7-DOF sign flip |
| MR005 with Efficiency (B6) | 387.28 at 13/52; 400.44 at 13/54 + 10 500 rpm (13/54 fails chain wrap) | | | |

### 7.3 Compute timeline
- **25–26 Oct (MR001/MR002).** Ranked solves of 15–47 min per corner; setup runs of 1.2–2 h.
- **2 Nov (MR003 step 1).** Several 25–50 min surface/layout runs, later superseded by the calibration.
- **3 Nov.**
  - The calibration work: QSS vs MMM front-weight diagnostics, then surfaces of 49 min to 2 h 51 min that failed validation, before the GP + event-time surface (12 min).
  - Re-targeted to FS 2027 at 11:39, FSG26 Tmin at 11:58, lean 8° at 17:33.
  - v1 at about 19:50.
- **3–4 Nov.**
  - MR003 v2/v2b/v2c to 02:33.
  - v3: front re-solves of 92–114 min; export at 08:27.
- **4 Nov 07:08–12:53 (MR004)**, overlapping MR003 v3 until 08:27.
  - Strict / bs08 / tray front variants at 90–113 min each; rears 37–38 min.
  - Frame dry runs; the review fixes at 12:15.
  - Stage 3 v2 picked 340.24 (B3).
- **4 Nov 13:41–18:36 (MR005).**

  | Step | Time | Duration |
  |---|---|---|
  | GP surface | 13:41 | 24 min |
  | Like-for-like benches | 14:08 → 15:16 | 45–57 min each |
  | Station seeds | 14:39 → 14:54 | |
  | Rears | 14:58 → 15:40 | |
  | Fronts | 14:58 → 16:51 | 107–113 min |
  | Frame context | 15:06 → 15:36 | |
  | Stage 3a pick | 16:52 → 17:16 | |
  | SKU sweep | 17:17 → 17:33 | |
  | Package (3c) | 17:35 → 17:41 | |
  | Stage 5 | 17:41 → 17:56 | |
  | 7-DOF realism, earlier cars | 15:06 → 15:58 | |
  | 7-DOF realism, MR005 and nf | 17:41 → 18:01 | |
  | MR005-B / trail / rear4 / design basis | 17:34 → 18:36 | |
  | Node solves and final chain | 18:30, killed ~18:53 | |

  Chains A + B wall clock: 3 h 40 min.

---

## 8. Open issues, decisions owed, next steps

### 8.1 Decisions the user owes
1. **The path to CAD.**
   - (a) Implement §5.3 frame synthesis and export the final car first (estimated ~2 h of code and compute).
   - (b) Go to CAD now from design A's variables, apply the pickup-first convention by hand, and re-size the CAD frame afterwards.
   - (c) Run the full §5.2 pipeline (~12–14 h).
2. **Formalise the relaxed design basis**, especially γMf 1.0, together with the inspection plan. With m = 5, γMf 1.15 → 1.0 is worth the same as halving the life (1.15⁵ ≈ 2). Taking both spends that margin twice. Keeping γMf 1.15 with the 550 km life costs nothing against the 37.58 kg row.
3. **Non-structural tubing (T 3.2.5)** for every member no rule names.
4. **Stiffness.** Whether to run the 2×2 stiffness check (§5.1, item 6) before trusting any mass-vs-K trade, and whether to adopt K ≥ 3 × (Kf + Kr) as a gate.
5. **Rules query to FS** on the T 3.11.5 projection plane.
6. **Front corner:** waive the bands or re-solve. It misses RC, trail, Ackermann, scrub, KPI, anti-dive and motion ratio (§3.1) and is 16.6 pts behind MR004 on the like-for-like 7-DOF. A re-solve with hard bands (§5.2 stage 2) is the recommended path. The trail fix (§3.2) treats one symptom.

### 8.2 Next steps for the agent (longest levers first)
1. **Commit** the uncommitted MR005 scripts (§2) with the trailers, so the current state is reproducible.
2. **Fix the pick comparator** (stage 3a for MR005 and the MR004 equivalent) to rank rule failures, then stuck members, then points. Make packaging rows constraints in stage 5.
3. **Verification runs:**
   - the front-corner question: 7-DOF, no frame feedback, on the same bars, for MR005 front + MR004 rear vs MR004, ~40 min. This tells you whether the 16.6 pt deficit is the MR005 front;
   - 2×2 {K 1290, 2241} × {QSS bars, 7-DOF-retuned bars}, ~1.5 h;
   - a bar-search stall check on one fine MMM map, ~10 min;
   - stage 5 at 13/52 with a bracketed rev-limit scan.
4. **Implement §5.3:**
   - mandatory-by-clause in `frameMacroModel`;
   - `rules/frameViewTriangulation.m`;
   - extend `addBraceCandidates` (engine bosses, station and neighbouring-pickup ends, ≤ 600 mm, 4 per load, bracket exemption);
   - unconstrained actuation.

   Then re-run the final car on the relaxed basis: export → imperial-first SKU sweep → package → 7-DOF realism.
5. **Front corner.** Re-solve it with hard bands (RC, trail, Ackermann, scrub, KPI, anti-dive, motion ratio) and accept it on the like-for-like 7-DOF against MR004. The minimum is the steering-arm re-solve with the trail fix (Ackermann positive, bump steer held).
6. **Check the RBCP 31.7 mm tab flag.**
7. **After CAD:**
   - setup (stage 4), with dampers on the 7-DOF (`tuneDampers`);
   - the tyre-box robustness check on the finalists, never run in MR003–MR005;
   - a final SimSuite check on the CAD numbers (CAD hardpoints, CAD masses, K from SolidWorks Simulation).
8. **Docs.**
   - Add a CHANGELOG MR004 entry and the late-MR005 entries.
   - Rebuild `AGENTS.md` and `README.md`.
   - Mirror this handoff to `docs/`.
9. **The §5.4 refactor**, before any MR006.

### 8.3 Inputs that would move the answer most
- **Tyre data:** TTC data for the Hoosier 20.0×7.5-13 R35B, the single most lap-time-sensitive input.
- **Aero:** a CFD or tunnel ride-height map.
- **Mass:** the CAD masses, replacing the 18 kg misc allowance and the 3.9 kg wheel placeholder.
- **Transient MEX:** an IT allow-list for `transientStep_mex.mexw64`, so the 7-DOF can become an objective rather than a check.
- **Fuel model:** MaxxECU logs to calibrate it, for Efficiency.
- **Dyno curve:** confirm whether `cbr600rr_dyno.csv` is the restricted or stock curve. The 25 Oct intake study flagged that the β 0.86 factor matches the torque ratio, not the power ratio.

---

# Appendix A. Capabilities inventory (code as of commit 10969d3)
> Appendices A–C were compiled by separate review agents from the repo snapshot, logs and CSVs, and are kept as written. Where an appendix and the main body differ, the main body was fact-checked later and wins. Known differences: the 7-DOF B5 column is not like-for-like for MR005 with its frame (§7.1); "Stage 4 failed silently" means killed, with the chain still logging it as done; topology removal did remove the two HR bars in an MR004 dry run.


Snapshot: `/home/claude/repo`, 4 Nov 2026 15:08 UTC, last commit `10969d3` (MR005, 17:46 +0400). The code is the
reference here. Where `AGENTS.md` or `README.md` (both last fully updated 25 Oct) disagree with it, this chapter goes by
the code. Paths are relative to the repo root.

**The short version.**
- The suite is one MATLAB code base (about 370 library `.m` files plus a 2,628-line app) driven by one `car` struct.
- It covers suspension kinematics, a QSS point-mass lap sim and a 7-DOF transient model with optional wheel hop. It
  scores the dynamic events under both FSAE 2027 and FS 2027.
- On the structural side it has rules and SES checks, a frame-station packaging model, beam FE of the frame, welded-joint
  fatigue and a tube-member optimiser.
- It exports a SolidWorks variable file that drives the rev E/F VBA macros.
- The MR003–MR005 design work (FS 2027 points) was run by scripts in `tests/dev/`, not by library entry points.
  `optimizeEverything` was not used. The FS scorer itself (`mr003FsDirect`, `mr005Score`) also lives in `tests/dev/`.
- `setup.m` puts all of `tests/` on the path, which is the only reason those scripts can be called.

---

## 1. Data flow and conventions

```
car (carDefault | carMR00x)  ->  carDerive (kinematics, cached)  ->  build_vehicle  ->  build_ggv  ->  lap_sim / runEvent
     |                                                                                   \-> transient (car.model='transient')
     |-> checkRules (vehicle rules)      frameStations S -> checkFrameRules / cockpitTemplates / sesTubeCheck (frame rules)
     |-> structure: loadCases -> suspensionStructure ;  exportFrameVariables -> frameMacroModel -> frameFE -> optimizeFrameMembers
     \-> scoring: runAllEvents (FSAE D.9-D.13) | eventPoints/robustPoints (FSAE formulas, unclamped) | fsScore2027 (FS D 9.1.1)
```
- **Frame.** Hardpoints are in mm. The origin is the front-axle midpoint on the ground, with X rearward, Y left and
  Z up. Only the left corner is stored, and the right is mirrored.
- **Sign conventions.** SAE camber, with negative meaning the top is in. Toe-out is positive.
- **Units.** The struct is SI except where a field suffix says otherwise (`_mm`, `_Npmm`, `_NmPerDeg`).
- **Adapters.** `carToVp` (the kinematics view) and `build_vehicle` / `carVehicleParams` (the lap-sim view) hold no
  numbers of their own.
- **Optimiser holds.** `opts.fixed` (parsed by `opt/fixedSpec.m`) is the shared "hold these" list for every optimiser.
- **Source tags.** These live in `car/carRegistry.m`, which has 127 rows: 75 PLACEHOLDER, 17 TARGET, 16 DERIVED,
  14 REAL and 5 FIXED. The tags describe `carDefault` and are static: they do not follow the MR00x cars (see §7).
  The per-input truth for MR001 onward is the ledger `reports/MR001/ledger.json`. It has 173 rows (36 confirmed,
  86 candidate, 50 output, 1 unconfirmed; written 26 Oct). After that, the truth is in the comments of `car/carMR00x.m`.

## 2. Car definitions

| Function | What it is / what it adds | Loads (optional unless noted) |
|---|---|---|
| `carDefault()` | The v6 "Round 9g" car: WB 1535, tracks 1220/1180. Every PLACEHOLDER value, the MF prior tyre, placeholder aero (CL·A 2.2, CD·A 1.0). Mass comes from the component table, the damper is the TTX25, springs are the Cane Creek 250–750 lb/in catalogue. Gearbox `2.750/2.000/…`, primary 1.968 (not PC37, see §7). Redline 15,500. It is the regression fixture for the unit tests; do not "fix" it. | — |
| `carMR001(opts)` | Keeps carDefault's structure and solver defaults. Geometry inputs become inputs, with a generic seed (`car/mr001/mr001Seed.m`, explicitly not a design). The ledger is applied unless `applyLedger=false`. Compliance is `'derived'`. Ledger tools: `mr001Status`, `mr001Confirm`, `mr001Ledger`, `mr001Set`. | `reports/MR001/MR001_geometry.mat` |
| `carMR002()` | MR001 plus frame-driven pickup boxes: FH X 416, MH X 1223, rear post 1660 (env `MR002_POSTX`), rack box, half-shaft straddle. | `reports/MR002/MR002_geometry.mat` |
| `carMR002Eref()` | The MR002E car as built in CAD: rev D(b) rear, MH 1238.9 at 8.5°, CAD mass rows (`chassis/frameBaseMR002E.m`), K 2302. It is the reference car for the MR003 station model. | **required** `reports/MR002_revD/MR002_revD_rear_b.mat` |
| `mr005Base()` | MR002Eref with rigid links, the 14,400 rpm scoring redline, no TC/LC and the built-up unsprung model. It is the MR005 stage-1 reference. | as above |
| `carMR003(opts)` | The stations from `MR003_layout.mat` (car + S) with tab-aware boxes (`frameCornerBoxes`). Adds the toe-link load cap from `loadCases` and front actuation boxes under the upper FBHS (100 mm lever cap, pedal-box and rack keep-outs). TTX25 envelope from the team STEP; REAL pedal ratio 188/43 = 4.37 and 0.75 in MCs. Rigid links, no TC/LC, redline 14,400. | **required** `reports/MR003/MR003_layout.mat` (or `opts.layoutPath`), `MR003_geometry.mat` |
| `carMR004(opts)` | Takes carMR003 and adds: tab window 17.1–23 mm, front bump steer ranked first and held, rear rocker/damper on tubes (`rearDamper` `'rail'`\|`'bridge'`), the FLFAI post floor line, diff chain pull into nodes, posts to the upper rail, and the unsprung model. Variants `''`/`heel`/`bs08`/`tray`. Applies the frame mass change and K from the member optimiser. | MR003 layout (`MR004tray_layout.mat` for tray), `MR004_geometry.mat`, `MR004_frame.mat` |
| `carMR005(opts)` | carMR004 (`variant 'tray'`) on the MR005 stations with `car.rules.ruleset = 'FS2027'`, plus MR005 geometry and frame. | **required** `reports/MR005/MR005_layout.mat`, `MR005_geometry.mat`, `MR005_frame.mat` |
| presets | `car/presets/placeholderFront/RearHardpoints` (2026-09 test fixtures, switchable in the app); `kinematics/config/front/rearHardpoints` (v6). | — |

**This snapshot contains no `.mat` files.** So `carMR002Eref`, `mr005Base`, `carMR003/4/5`, `mr005Score`, the app's
Design page and several tests cannot be built from it. The CSV/TXT outputs in `reports/MR00x/` are present.

MR005 as recorded in `reports/MR005/MR005_summary.json`:
- **Points and car.** 336.1 FS 2027 dynamic points (no Efficiency). 328.1 kg with the driver, 38.2 % front, CG 309 mm.
- **Geometry and stiffness.** WB 1595 mm, K 1290 N·m/deg, LLTD 0.50, ride frequencies 2.72/2.86 Hz.
- **Frame.** 40.8 kg of tubes in 5 metric sizes. 12 members are "stuck" (over their limit even at the strongest tube).
  0 rule failures.

## 3. Subsystems

### car/ — definition, registry, derivation
- **`carDerive(car, level, force)`.** Solves both corners and fills `car.derived`: sweeps, RC, LLTD, wheel rates, ride
  frequencies, stroke use, SIS screen, packaging, rules gate and compliance. `level` is `quick`, `standard` or `full`.
  Results are cached by content hash in memory and in `car/cache/`, with `codeVersion = 11` (`car/carDerive.m:236`).
- **Mass and adapters.** `carRederiveTotals` turns the component table into the mass scalars. `build_vehicle`,
  `carToVp` and `carVehicleParams` are the adapters.
- **Compliance.** `carCompliance` returns `'derived'` (from `structure/linkCompliance.m`), `'manual'` or `'rigid'`.
- **Registries.** `hardpointRegistry` holds the optimiser rows; `carRegistry` is described above.
- **Legacy.** `import_susp_sim_export`, `vehicle_params_default`.

### kinematics/ — double-wishbone corner kinematics (6 config, 30 core, 25 metrics, 1 report)
- **Basis.** A closed-form quasi-static double wishbone with tie rod or toe link, built from circle–sphere closures
  (`core/solveCornerPose.m`; branch fixed at the reference pose, so there is no root search). The bellcrank uses the same
  closed form (`solveBellcrank.m`). Iterative solvers are kept only for equivalence tests.
- **Sweeps.** `runCornerSweep` (bump), `runRollSweep` (paired L/R), `runSteerBumpGrid`, `runLateralGSweep` (whole car
  in a corner).
- **Metrics.**
  - Wheel angles: camber/toe, caster/KPI, scrub/trail.
  - Roll centre: front-view and paired (instant-axis construction).
  - Anti-dive/squat/lift.
  - Ride: motion ratio, wheel rate, ride frequency, stroke use.
  - Packaging: clearance grid, Ackermann sweep.
  - Damper: `computeDamperForce`, a bilinear TTX25 fitted to the digitised MR005 anchors 715/614 N, LS:HS 0.10. The
    11 measured C12/R12 CSVs in `kinematics/data/` are used only when `car.setup.damper.dynoDataPath` is set.
  - Rules: `checkRulesGate` / `checkFSAERulesCompliance` (V.1.2, V.1.3.2, V.3.1.1, V.1.4.2, all FSAE cites).
- **Limits.**
  - Rigid links unless compliance is on.
  - `core/complianceStub.m` is a PLACEHOLDER, called only by a test.
  - `metrics/estimateCornerLateralForce.m` is a rough estimate.
  - The CSV hand-off `exportVehicleDynamicsForLTS` is legacy; `carDerive` replaced it in memory.

### vd/ — load transfer
- `four_corner_loads(veh, ax, ay, Fdown)` is the single three-term (Milliken) lateral and longitudinal load-transfer
  function, with a rollover flag.
- `chassisComplianceLLTD(Kf, Kr, Kc, a_f)` puts the frame in series between the axles. With `inf` it gives Kf/(Kf+Kr);
  with 0 it gives the sprung split.

### lapsim/ — quasi-steady-state point-mass lap sim (20 files)
- **Basis.** The G-G-V envelope comes from `build_ggv(veh, V_grid)`, which balances tyres, aero, four-corner load
  transfer, yaw equilibrium, drag, rolling and rotating inertia, and engine/driveline thrust. `solve_ay_limit` and
  `solve_ax_limits` give the pure limits; `build_ggv_surface` gives the simultaneous (V, ay) surface. `lap_sim` then runs
  apex speeds, backward braking and forward traction integration, with `n_loops` (3) on closed tracks.
- **Engine and gears in the QSS.** Gearshift coasting comes from `shift_schedule`. TC/LC is modelled as a share of the
  tyre budget (`powertrain/tractionUtil.m`, absent = 1).
- **Entry points.** `runEvent(car, 'Acceleration'|'Skidpad'|'Autocross'|'Endurance', opts)` (`opts.model` `'qss'`
  or `'transient'`, `opts.track`, `opts.racingLine`, `opts.bench`); `runAllEvents(car, bench)` (the four events plus
  FSAE D.9–D.13 points); `computeRacingLine` (min-curvature QP or the speed-weighted `'time'` fixed point; off by
  default, so every stored number is a centreline number); `optimalDrivingReport`; `applyDriverSkill`.
- **Added for MR003.** `ayCalibration(car, V, @mmdOneSided)` gives `car.sim.ayScale`, which scales the QSS `ay_max` to
  the yaw-moment-diagram trimmed limit (`build_ggv.m:113–123`). `bestArbMMM` searches the bar pair that maximises the
  minimum trimmed limit over a set of speeds (3×3 scan plus compass search). `mmdOneSided` is a half-plane MMM grid.
- **Limits.** A point mass on the centreline (no width; racing line optional), steady-state tyres, and an ay calibration
  that is a scalar per speed. Known flaw (CHANGELOG 4 Nov): a car whose MMM limit is stability-bound is mis-ranked.
  MR002E with the unsprung model gets ayScale 0.81 and 207.9 pts, while the 7-DOF puts it within 0.1 s of MR004.

### lapsim/transient/ — 7-DOF two-track time-domain model (20 files)
- **States.** 28 states: body X Y ψ u v r; heave, roll and pitch with their rates; 4 wheel spins; 4 relaxed Fy; 4 relaxed
  κ; 4 tyre temperatures. With `car.transient.unsprungDof = true` it becomes 36 states (unsprung heave on a tyre spring
  and damper, `transientBuildModel.m:195–208`), plus up to 8 cosine road bumps or kerbs (`car.transient.road`).
- **Physics.** Fixed-step RK4 (`transientStep`, dt 0.002). Kinematic toe and camber curves, anti-geometry, bump stops,
  derived compliance.
- **Entry points.** `transientLapSim(track, car, opts)` (preview driver); manoeuvres `maneuverSim`,
  `maneuverStepSteer` (ISO 7401 style), `maneuverSlalom`, `maneuverTrailBrake`; `yawMomentDiagram(car, V)` (MMM by
  `steadyStateTurn` / `trimSteer`); `stabilitySuite(car)` (MMM at 10/15/20 m/s, step, slalom, trail brake);
  `transientCompile` builds the MATLAB Coder MEX, and `transientMexOk` falls back to plain MATLAB.
- **Limits.**
  - The MEX is stale or blocked (§6).
  - The thermal model is off by default and all-PLACEHOLDER.
  - Tyre vertical damping is a PLACEHOLDER of 300 N·s/m. The struck wheel lifts even on a 25 mm kerb
    (`structure/kerbStrikeLoads.m` header).

### tires/ — Magic Formula tyre (15 files)
- **Model.** `tireForces(alpha, kappa, Fz, gamma, tp)` is MF 5.2-style with combined slip and Mz. `tireValidity` clamps
  the inputs; `pacejka_fx/fy`, `tire_mu` and `tire_peak_forces` are simpler forms.
- **Parameters.** `car.tires` comes from `tire_params_prior`: an asphalt-anchored Hoosier-class prior (μy 1.50, μx 1.62,
  pDy2 −0.35) with an uncertainty box `tp.unc` (λμ 0.85–1.08, …). `tireEnsemble` samples the box; `tireModelChecks`
  sanity-checks a parameter set. `tire_params_mf52` (older representative set) and `tire_params_default` (legacy
  placeholder) remain.
- **Fitting.** `fitTireModel` fits MF 5.2 to TTC-style data, but no data is in the repo.
- **Coupling helpers.** `camber_to_ground`, `camber_toward_turn` and `heave_travel` couple the QSS to camber, aero and
  heave.
- **Limits.**
  - There is no TTC data, so absolute grip is a prior.
  - The prior header says an 18.0×7.5-10 tyre; the MR001+ cars run a Hoosier 20.0×7.5-13 R35B (ledger).

### aero/ (9 files)
- **Model and maps.** `aero_params_default` is a PLACEHOLDER: CL·A 2.2, CD·A 1.0, CoP 0.45, ax pitch sensitivities.
  `aero_forces` computes the forces; `aeroMap` gives a ride-height map (flat by default); `aero_converged` solves the
  downforce↔ride-height fixed point. `aeroMapExample` builds an example map and `aeroMapFromTable` loads CFD or tunnel
  runs into `car.aero.map`.
- **Analysis tools.**
  - `aeroPlatformReport`: drift, CoP in braking, stall, sag.
  - `designAero`: the solver sets the ClA/CdA/CoP targets and sizes the wings inside **FSAE T.7**.
  - `aeroConfig(car, 'none'|'front'|'full')`: one solver path for three aero cars; the full CoP defaults to the static
    front fraction, and wing masses follow the config.
- **Limits.** There is no CFD or tunnel data, and no FS 2027 aero-box rules.

### powertrain/ (3 + driveline 8 + engine 7)
- **Engine.** The real restricted CBR600RR dyno, digitised in `engine/cbr600rr_restricted_dyno_digitized.csv`, with
  the unrestricted `cbr600rr_dyno.csv`. `restrictor_model` is a quasi-steady plenum equilibrium with a choked throat
  (β 0.86 calibrated, 20 mm); `engine_friction_torque` gives an fmep friction model.
- **Driveline.**
  - Gears: `gear_total_ratio`, `rpm_from_speed`, `wheel_force_at_speed`, `shift_schedule` (held gear with hysteresis).
  - Diff and chain: `differential_axle_force` (open/locked/LSD with TBR), `chainDrive`.
- **Entry points.**
  - `optimizeDriveline(car, opts)`: integer sprocket pairs on event points.
  - `drivelineSpec`: the spec sheet.
  - `tractionUtil`: the TC/LC hook.
- **Limits.**
  - Final drive and TBR are PLACEHOLDERs.
  - The dyno ends at 14,400 rpm, so the MR003+ cars use a 14,400 limiter.
  - `fit_restrictor_params` has no caller.

### brakes/ (2 files)
- `brake_torque_capacity(veh)` gives the per-axle hardware ceiling for two circuits on a balance bar or tandem MCs.
- `wilwood_gp200_caliper` is the real GP200 table.
- Lock margin (T.3.1.2.c / FS T 6.1.1) is reported in `checkRules`; `stageBrakes` sizes MC bore and pedal ratio.
- REAL from MR003: pedal ratio 188/43 and 0.75 in MCs. The rotor effective radius 0.872 R_o comes from the FL255 pad.
  Pedal force and pad μ are PLACEHOLDERs.

### steering/ (1 file)
- `steeringSystem(car, opts)` returns the rack, ratios, lock-to-lock turns, the hairpin as a handwheel angle, effort
  (MF aligning torque plus trail and scrub moments), the column, and V.3.2/F.5.7 checks.
- Narrco 15T at 87.88 mm/turn is REAL. Rack travel is 1.2 turns, a TARGET decided 24 Oct.

### mass/ (6 files)
- `massComponents` is the PLACEHOLDER lump table. `massProperties(car)` gives total mass, CG, Ixx/Iyy/Izz and unsprung
  values.
- `layoutEnvelope` and `optimizeMassLayout`: masses in, positions out, for frontFraction/CG/Izz points.
- New in MR004: `unsprungModel` / `applyUnsprungModel` build the per-corner unsprung mass, CG and spin inertia from parts
  (tyre 5.44 kg, a 13×7 wheel estimate of 3.9 kg, 7075 upright estimate, GP200, half links).

### structure/ — suspension loads and the frame (13 files)
- **Suspension.** `structureDefaults` (load factors, SF, 4130 link tubes); `loadCases(car)` (lap-sim peaks, the combined
  friction-ellipse case, bump/curb factors); `cornerMemberForces` (statics of links and pickups at a pose); `sizeTubes`
  (lightest tube on yield plus Euler); the wrapper `suspensionStructure(car)`; `linkCompliance` (toe and camber
  compliance from links, rod ends, tabs, upright and steering stiffness).
- **Frame, family 1 (MR003).** `frameTorsionFE(S)` is a 3-D Euler-Bernoulli beam FE on the station topology, giving
  wheel-to-wheel K and a strain-energy table. Its absolute K is uncertain; it is used as a ratio.
- **Frame, family 2 (MR004+).**
  - `frameMacroModel(V)` rebuilds the tube topology of the CAD macro from the variable file, with hoop arcs as
    polylines, crossings, load feet and `OPT_*` switches.
  - `frameFE(FM, sec, LC)` is a 12-DOF beam FE with inertia relief (3-2-1 support), buckling length between braces and
    free-free torsion K.
  - `frameLoadCasesFE(car, FM)` gives the pickup loads at the tab feet with tab-offset moments, chain pull and unsprung
    inertia removed. Cases are tagged `ggv` (recurring) or `design` (rare).
  - `kerbStrikeLoads(car)` takes the rare vertical case from the 36-state model (25 mm × 1 m kerb at the cornering V95,
    3.3 g F / 2.9 g R). It caps the curb lateral at the weakest link.
  - `frameFatigueSpectrum(car, FM)` builds a lap-sim load history on 15 unit cases, then rainflow + Miner with
    EN 1993-1-9 Table 8.7 CHS (FAT 45, m 5, γMf 1.15) over 1,100 km.
  - `tubeCatalogue` lists unalloyed carbon-steel DOM/EN 10305 tubes with FS/FSAE class flags.
- **Limits.**
  - Linear, rigid joints, no tab or joint flexibility.
  - The station FE and the macro FE disagree on K (§7).
  - The default fatigue tracks need `reports/MR003/stage1i_surface.mat`.

### chassis/ — frame stations and packaging (10 files + data/)
- **Base layouts.** `frameBaseMR002E` and `frameBaseMR003REF` (the team's MR003_REF.STEP Percy sketch); `mr005FrameBase`
  is MR003_REF with the pedal box included.
- **`frameStations(B, v)`.** Moves the blocks by `dxD`, `dFH`, `dMH`, `lean`, `dzH`, `gE`, `L` (wheelbase) and `dd`,
  and returns every station and the packaging geometry.
- **`frameLayoutApply`.** Applies the stations to the component table, the frame mass and the rear corner. It uses the
  ASSUMED values `kgPerM` 6 and `bayShare`.
- **Pickup tabs and tolerances.** `frameCornerBoxes` gives pickup boxes on the hoop/USIS/base/post nodes, where the Y band
  is the tab length. `tabRange` is 14–25 mm and `buildTolerance` applies ISO 13920 class B (tab 16–23, USIS −3/side).
- **Keep-outs and parts.** `packagingEnvelopes` places oversized keep-outs (fuel, radiator, electrics, muffler) on a
  voxel grid. `partGeometry` loads the team CAD point clouds in `chassis/data/*.csv` (CBR600RR, Drexler, Narrco,
  TTX25).

### rules/ — two rulesets (9 files)
| Function | Scope | Ruleset |
|---|---|---|
| `checkRules(car, opts)` | Vehicle rows: wheelbase, track ratio, 60° tilt CG, usable travel (from `checkRulesGate`), rim, displacement, restrictor, brake lock margin, SIS keep-out screen (info), link-to-tyre clearance, hairpin steer, event average speeds (info). Returns `rows/table/allPass/nFailed/failReasons/ruleset`. | **Default `'FS2027'` since 4 Nov** (`opts.ruleset` or `car.rules.ruleset`). The FSAE rows are re-cited by `toFS()`; V.1.4.2 and V.4.1 become info ("no FS rule"). `'FSAE2027'` restores the old behaviour. |
| `checkFrameRules(S, opts)` | About 55 rows per ruleset (60 `add` calls) on the stations: helmet lines (T 4.3.1), MH lean/braces (T 3.9/3.11), FH (T 2.8.6/8, T 3.12), USIS band (T 3.15.1), shoulder belt (T 5.5.5), head restraint (T 5.7.2), seat (T 4.6.1), knees/toes (T 4.2.3), pedals (T 3.20.1), templates (T 4.1.1/T 4.2.1), wheelbase, plus team packaging (chain, half-shaft, engine, diff). `R.g <= 0` is the constraint form; `opts.tolerance` adds the build tolerance; `opts.fast` is search mode (0.165 vs 1.4 s). | FS default; FSAE switch cites F.5.x/F.6.x/T.1.x/T.2.x |
| `cockpitTemplates(S, obstacles)` | Opening template (600 long, 400→550→350) at the USIS bottom; 350×350 internal section with R50 notches, steering-only centre band, swept to 100 mm behind the pedal face. | FS T 4.1/T 4.2 default; FSAE T.1.1/T.1.2 |
| `sesTubeCheck(tubes, ruleset)` | Per-class minima of I, A and t (FS: no OD minimum, no rounding; Size D is checked as B). | FS T 3.2.1 Table 2 default; FSAE F.3.4.1 |
| `weldabilityCheck(S)` | REPORT ONLY: included angle ≥ 30°, ≤ 5 tubes per node, bend R ≥ 3 OD, tab ≥ 1 OD from busy nodes. Runs on the `frameTorsionFE` topology. | — |
| `hairpinSteerNeed`, `printRules` | 9 m hairpin outer-wheel steer; console print. | — |
| `fsScore2027(T, Tmin)` | FS D 9.1.1: (Pmax−Pmin)·((Tmax−T)/(Tmax−Tmin))² + Pmin, Tmax = 1.7/1.35/1.4/1.5·Tmin, uncapped below Tmin. | FS |
| `fsEfficiency2027(T, E, EFmin)` | FS D 9.4: EF = T²·E, 75 pts, EFmax = 2·EFmin. | FS |

### scoring/ (10 files) and the three scorers in use
1. **`scoring/` FSAE 2027.** `points_acceleration/skidpad/autocross/endurance` (D.9–D.12, with `time_score_linear` and
   `time_score_quadratic`), `efficiency_model` (D.13 with constant BSFC), `fsae_total_score` and `benchFromCar(car,
   0.97)`. These are used by `runAllEvents`, `designReport` and the app's Lap Sim page.
2. **`opt/private/robustPoints` via `pointsContext`, reached through `opt/eventPoints.m`.** This is the optimisers'
   objective: FSAE formulas re-implemented locally and unclamped, Autocross/Endurance as the mean over a
   `trackEnsemble`, no Efficiency.
3. **FS 2027 (MR003–MR005).**
   - `tests/dev/mr003FsDirect.m`: `aeroConfig` → `bestArbMMM` → `ayCalibration` → `eventPoints('points')` →
     `fsScore2027`.
   - `tests/dev/mr005Score.m`: the persistent ctx/Vc/Tmin from `reports/MR003/stage1i_surface.mat` and `stage1j.mat`,
     full aero, rigid links, 14,400 rpm. Tmin comes from the FSG 2026 results (accel 3.369 s, skid 4.678 s).
   - `tests/dev/mr003FsDirectEff.m`: adds D 9.4 using `scoring/fuelModelSI.m` (load/rpm isfc with DFCO,
     UNCALIBRATED) over about 22 km.

### track/ (8 files)
- **Course generation.** `generateRuleTrack('autocross'|'endurance', opts)` builds random courses feature by feature
  inside **FSAE D.11.1.1 / D.12.2.2** bands and returns a features table with rule pass flags. `trackEnsemble(event, n,
  car)` calibrates n such courses.
- **Fixed and imported tracks.** `tracks_fsae` (illustrative event layouts), `build_track` (segments to an s/κ mesh) and
  `import_gps_track` (logged GPS).
- **Racing line and helpers.** `optimize_racing_line` (min-curvature QP), `endurance_laps_for_distance`, `dubinsCSC`.

### sweep/ (11 files)
- **Sensitivity.** `carSensitivity` (OFAT tornado on registry paths), `carSweep2D`, `carGlobalSensitivity` (LHS/Sobol,
  SRC/PRCC), `sweepMetric`.
- **Robustness and returns.** `monteCarloTracks`; `tyreRobustness` (designs across the tyre box: worst case, regret,
  win rate); `marginalReturns` / `marginalReturnsTornado` (knee, plateau, break-even, course band).
- **Surrogates.** `responseSurface` (LHS + full quadratic + hold-out R²) and `gpSurface` (ARD Matérn-5/2 GP, same
  `predict` interface).
- **Legacy.** `sensitivity_sweep`.

### opt/ (20 + ranked/ 20 + private/ 13)
| Entry | Purpose / basis | Key opts |
|---|---|---|
| `optimizeCorner(car, corner, opts)` | The one corner entry point | `method` `'pso'`\|`'pso+patternsearch'`\|`'ranked'`, `boundMm` 30, `fixed` |
| `optimizeCornerRanked(car, corner, opts)` | Lexicographic constrained optimiser (`ranked/lexOptimize`: subspace SQP + multi-start swarms; `jointPolish`). Stages come from `rankedTargets` (rollCamber, rcHeight, bumpSteer, rcMigration, anti, kpi/scrub/caster/trail/ackermann; actuation motion ratio for the lightest spring). Constraints in `evaluateCornerR` / `evaluateActuationR`: apex, pivot tilt, rim, kingpin, heave camber, clearances, cockpit intrusion, hairpin lock, FLFAI floor line, toe-link load cap, rocker lever and keep-outs, transmission angle ≥ 40°, frame-tube clearance. | `nStarts` 12, `seed` `'generic'`\|`'car'`, `stages` `'corner'`\|`'actuation'`\|`'both'`, `fixed`; `car.design.frontBumpSteerFirst/holdBumpSteer` |
| `optimizeSetup(car, opts)` | Springs, bars, bias, camber, toe on event points; rules as a constraint; stability check | `method` `surrogateopt`, `tracks`, `stability` `'check'`\|`'constrain'`\|`'off'` |
| `tuneDampers(car, opts)` | Grid of TTX25 LS clicks × HS turns on transient manoeuvres | weights |
| `optimizeCar` / `optimizeEverything(car, opts)` | Whole-car chain: mass → geometry → aero → setup → chassis → steering → brakes → driveline → dampers. Each stage is accepted only if it pays; robust objective; `tyreBox`; `stability` `'check'`\|`'gate'` (`transientGate`). Not used for MR003–MR005. | `stages`, `fixed`, `robust.n` 6, `passes` |
| `optimizeFrameLayout(carRef, RS, opts)` | Stations plus free components on a response surface (algebra, fast), with `checkFrameRules` as a hard constraint; the pick is re-checked with the full layer | `configs`, `fixedVars`, `nStarts` 8, `x0`, `maxEvals` |
| `optimizeFrameMembers(V, car, opts)` | Tube size, removal and mount braces per member. Starts from the legal-lightest tubes, then fully stressed design (welded Sy 180; SF 1.5 recurring / 1.15 rare; Johnson/Euler K 0.8; AISC H1-1), brace-or-upsize mount synthesis, points trade (pts/kg, pts/(N·m/deg)), SKU merge. Optional `opts.fatigue`. | `family` `auto`, `maxSkus` 6, `mergeTol_pts` 0.25, `Kscale`, `topology` |
| `perEventSetup(car, ctx)` / `optimizeCoP(car, scoreFn, Vstab)` | Per-event ARB, camber and toe on the MMM limit; CoP by golden section subject to dN/dβ > 0 (dev-only callers) | — |
| `rankingStudy`, `kinematicTargets`, `designVariables`, `fixedSpec`/`fixedMask`/`reduceFixed`, `transientGate` | Ranking of geometry quantities by points (no `reports/ranking/ranking.mat` in the snapshot, so `rankedTargets` uses its defaults), target bands, the variable catalogue, the hold machinery | — |

### cad/ — the CAD round trip (8 `.m` + 5 `.bas`)
- **Suspension spreadsheet.** `hardpointsToXlsx` / `hardpointsFromXlsx` (team sheet ↔ car, using `hardpointRows` and
  `teamVariableMap`), `chassisNodes`, `cornerDrawing` / `exportDrawings` (dimensioned three-view drawings).
- **Frame round trip.**
  1. `exportFrameVariables(car, S, B, file)` writes `"NAME" = value` lines (mm) with the MR002E names: hardpoints, tab
     feet `_TFX/Y/Z`, stations, `OPT_*` switches, `PAD_T`, engine CG and, from MR004, the `N_SKU`, `SKU<n>_OD/WALL`,
     `SKU_<MEMBER>` and `BRACE<k>_*` values.
  2. The result is `reports/MR00x/MR00x_variables.txt` (MR005: 341 lines, `N_SKU` 5, `N_BRACE` 0).
  3. `cad/MR00x_build_car_*.bas` (MR004 rev E, MR005 rev F) draws the skeleton sketches: tubes per SKU, braces,
     packaging boxes, tabs, engine and diff mounts, harness/HR, driver reference.
  4. `MR00x_weldment_*.bas` turns those sketches into structural members from `Tube_<OD>x<WALL>.SLDLFP` profiles.
  5. `frameMacroModel` reads the same file back for FE.
- **Base macros.** `MR003_frontbay_addon.bas` patches rev D. The rev D base macros (`MR002_build_car_D.bas`,
  `MR002_weldment.bas`) are **not in the repo**; they are in the claude.ai project under MR002E/. All macros say they
  were "UNTESTED: written without access to SolidWorks".
- **What the package contains.** The CSV files of the "CAD package" (mounting points, tab lengths, frame rules, SES
  tubes, tube schedule/order, weldability, envelopes, mass table, FEA hotspots, mount flags) are written by
  `tests/dev/dev_mr00x_stage3*.m`, not by `cad/`.
- **CAD viewer.** STLs for `viz/cad` go in `cad/models/`, which is empty apart from its README.

### report/, viz/, app/, util/, examples/
- **`report/`.** `designReport(car, opts)` writes Markdown + PNG, sections 1–14, with FSAE scoring. `setupSheet`
  writes the xlsx/md setup sheet.
- **`viz/`.**
  - Top level (13 files): 3-D linkage and car renderers.
  - `viz/app/` (37): the dashboard axes functions. MR004 added `vizFrameMembers`, `vizFrameSkus`, `vizPackaging`,
    `vizRuleMargins`, `vizWeldFlags`, `vizFsPoints`, `vizUnsprung` and `vizWheelHop`.
  - `viz/cad/` (5): `cadModel`, `poseCar`, `cadViewer`, `animateEvent`, `cadKinematicSweep`.
- **`app/FSAE_SimSuite.m`.** A uifigure app with 13 pages: Vehicle, Mass, Suspension, Tires, Powertrain, Aero, Track,
  Lap Sim, Stability, Sweeps, Optimizer, Design, Rules.
  - The Design page (MR004) scans `reports/<NAME>/<NAME>_layout.mat` and shows points (`fsScore2027`, editable times),
    frame rules, weldability, frame members, packaging, unsprung and CAD export.
  - The smoke drive on 4 Nov (`tests/results/app_smoke.log`) had 0 errors, but its Points tab read "No times"
    because `reports/MR004/stage1j.mat` was missing.
- **`util/`.** `getNested`, `setNested`, `getfield_or` and `structHash` (the cache key).
- **`examples/`.** `run_all_events.m` and `run_kinematics_report.m`.

## 4. The MR003–MR005 design pipeline (where it actually runs)

| Stage | Script(s) (`tests/dev/`) | Library calls |
|---|---|---|
| 1 Stations / CoM | `dev_mr005_stage1i` (event-time GP surface), `dev_mr005_stage1` (×3 wheelbase seeds L1530/1585/1650), `_stage1ref`, `_stage1pick` (ranked on the direct sim) | `responseSurface`, `gpSurface`, `optimizeFrameLayout`, `frameStations`, `checkFrameRules`, `mr005Score` |
| 2 Corners | `dev_mr005_stage2` (front/rear × generic/car seed), `_frontB`, `_rear4`, `_variantB`, `_trail`, `_nodes` | `optimizeCornerRanked` |
| 3 Frame in the loop + CAD | `dev_mr005_ctx`, `_stage3a` (every F×R combination with its own frame, in parallel), `_frame` (SKU sweep), `_stage3c` (CAD package, variables) | `mr005Frame` → `optimizeFrameMembers`, `kerbStrikeLoads`, `frameFatigueSpectrum`, `exportFrameVariables`, `weldabilityCheck`, `packagingEnvelopes` |
| Benchmark / realism | `dev_mr005_bench`, `_lfl45`, `_realism` (7-DOF; measured damper curves), `_diag`, `_designbasis`, `_fatsens` | `mr005Score`, transient |
| 4 / 5 | `dev_mr005_stage4_setup` (per-event setup + dampers), `_stage5` (sprocket and Endurance rev-limit scan with Efficiency) | `perEventSetup`, `mr003FsDirectEff` |

The scripts are launched by Windows `job_*.bat` and `chain_*.ps1` files.

**In flight at the snapshot.** `chain_mr005_final` started at 18:30 +0400. The actuation-on-nodes re-solve logged rear
motion-ratio stage error 1.996, and `tests/results/kill_nodes.ps1` (14:53 UTC) stops those processes. The design-basis
sensitivity (`mr005_designbasis.log`) printed "NaN FS points" for every frame variant.

## 5. Fidelity summary (what to trust)

| Area | State |
|---|---|
| Kinematics, load transfer, QSS machinery, restricted engine, gearbox (PC37 via the ledger), spring catalogue, TTX25 curves, pedal box, GP200, Narrco | REAL or physics-based; well tested |
| Tyre grip | PRIOR with an uncertainty box; no TTC. The most lap-time-sensitive number. |
| Aero | PLACEHOLDER / solver targets; no CFD |
| Mass | MR002E CAD rows plus a placeholder table; unsprung is an estimate; 18 kg misc allowance |
| Frame K / stress | Linear beam FE, rigid joints; use ratios; fatigue FAT 45 is a conservative plain-CHS detail |
| Fuel / Efficiency | `fuelModelSI` UNCALIBRATED (isfc / fmep placeholders until MaxxECU logs) |
| Transient | Physics complete; tyre vertical damping and thermal values are placeholders |

## 6. Test suite state
- **What exists.** 57 unit-test files with 348 test functions under `tests/{app,cad,car,chassis,kinematics,lapsim,opt,
  sweep,tires,viz}`, plus 123 `.m` dev/pipeline scripts and about 150 `.bat`/`.ps1` launchers in `tests/dev`.
- **Runners.** `tests/run_all_tests.m` writes `tests/results/<name>.txt`; `runTestsInBackground` uses Windows
  `matlab.exe` / `start`.
- **Last full run.** `tests/results/last.txt` (= `full_20261024b.txt`, 24 Oct 17:17 +0400): **312 passed / 1 failed /
  2 incomplete of 314**.
  - Failed: `test_transient/testMexMatchesMatlab` (stale MEX, 105 vs 107 fields).
  - Incomplete: the same test, and `test_app_smoke` (needs a desktop).
  - **53 commits have landed since.**
- **Later partial runs.**
  - 25–26 Oct: `gaps_tests4.txt` shows `test_everything/testDimensionsStageResizesTheCar` failing. Commit `c0a82e2`
    claims the fix five minutes later; no result file confirms it.
  - 4 Nov `mr004_mex2.log`: `test_transient` 12/1/1 (the rebuilt `.mexw64` is blocked by the Windows Application
    Control policy); `test_transient_review` 9/0, `test_ranked` 8/0, `test_structure` 5/0, `test_frameMR003` 10/0.
  - 4 Nov `design_page.txt`: `test_app_design_page` 1/1.
  - The MR004 regression run that morning had `test_ranked/testSeedAndEvaluationAreFinite` failing; it passed in the
    later run.
- **Not run at all.** No result file exists for `test_viz_mr004`.
- **Default subset gap.** `run_all_tests()` defaults to `{car, kinematics, lapsim, tires, sweep, opt, cad, app}`
  (`run_all_tests.m:10`). **`tests/chassis` and `tests/viz` are not in a default full run.**
- **Not unit-tested.** Nothing tests `frameFE`, `frameMacroModel`, `frameLoadCasesFE`, `frameFatigueSpectrum`,
  `kerbStrikeLoads`, `optimizeFrameMembers` (`test_viz_mr004` uses a stand-in and still calls it "not built yet"),
  `unsprungModel`, `optimizeFrameLayout`, `bestArbMMM`, `ayCalibration`, `exportFrameVariables`, `perEventSetup`,
  `optimizeCoP`, or the `tests/dev` scorers.

## 7. Capability gaps and inconsistencies

1. **The production path lives in `tests/dev`.**
   - The FS 2027 scorer (`mr003FsDirect`, `mr003FsDirectEff`, `mr005Score`), the frame-in-the-loop helper (`mr005Frame`,
     `mr005SetGeo`) and the CAD-package CSV writers are dev scripts with hard-coded `reports/MR003/*.mat` inputs.
   - They are callable only because `setup.m` adds `tests/` to the path.
   - Library entry points such as `optimizeEverything` and `designReport` still score FSAE.
2. **Three scorers, two rulebooks.**
   - `scoring/points_*` is FSAE D.9–D.13, `robustPoints` re-implements the FSAE formulas locally, and
     `rules/fsScore2027` is FS. The FS scorer sits in `rules/`, not `scoring/`.
   - There are two efficiency models: `efficiency_model` (FSAE D.13, constant BSFC) and `fuelModelSI` with
     `fsEfficiency2027`.
   - `runAllEvents` and the Lap Sim page report FSAE points, while the Design page reports FS points.
3. **The "FS only" work still rests on FSAE inputs.**
   - `generateRuleTrack` builds courses from FSAE D.11/D.12 feature bands; `checkRules` itself notes "no FS speed
     envelope".
   - `designAero` and `aeroRuleBox` use the FSAE T.7 box.
   - The kinematic gate rows come from `checkFSAERulesCompliance` (FSAE cites) and are re-cited by `toFS()`.
   - The `frameStations` header still cites F.5.x.
4. **The registry tags are carDefault-centric.**
   - Wheelbase is FIXED but is a design variable in `optimizeFrameLayout` and `stageDimensions` (MR005: 1595).
   - `brakes.pedalRatio` and `MCBore_in` are PLACEHOLDER but REAL in carMR003+.
   - `structure.loadFactors.*` are PLACEHOLDER but replaced by `kerbStrikeLoads` in MR004+.
   - The `geometry.wheelRadius_m` tip says 18 in OD, but the MR001+ cars use a 13 in tyre with a 523 mm OD.
   - The app's parameter tables and the sweeps read these tags.
5. **`carDefault` still has the gearbox the CHANGELOG (25 Oct) calls "not a CBR600RR's"** (2.750/2.000/…, primary
   1.968, `powertrain/driveline/driveline_params_default.m:10–12`). Only the MR001 ledger applies the PC37 ratios.
6. **Two frame FE models.**
   - `frameTorsionFE` (station topology) feeds `optimizeFrameLayout`, `frameLayoutApply` and `weldabilityCheck`.
   - `frameMacroModel` + `frameFE` (CAD topology) feeds `optimizeFrameMembers`.
   - Their K values differ: MR002E pickup-loaded 1214 vs the old 2302; MR004 FE 1767 vs car K 4066 (Kscale 2.30,
     `app_smoke2.log`); MR005 uses Kscale 1.
   - The weldability report therefore runs on a different topology than the one that is sized and exported.
7. **Two kinematics solvers.** `kinematics/core/solveCornerPose` (used by `carDerive`) and `opt/ranked/solveCornerR`
   (vectorised, ranked struct) implement the same closure twice. The iterative variants survive only for tests.
8. **Functions with no pipeline caller.**
   - No caller at all: `fit_restrictor_params`, `viz/animate_lap`, `animateSweep`, `animateCarSweep`.
   - Called only by tests: `dubinsCSC`, `complianceStub`, `sensitivity_sweep`, `aeroMapFromTable`,
     `marginalReturnsTornado`, `marginalReturnsRanked`, `optimalDrivingReport`, `compareChassisCandidates`,
     `fitTireModel` (no data).
   - The `generateRuleTrack.m` header (line 46) says Endurance is closed with a Dubins path, but the file never calls
     `dubinsCSC`; it closes the polygon of straights and corners.
9. **The snapshot is not self-contained.**
   - It has 0 `.mat` files, so MR002E through MR005, `mr005Score`, the default fatigue tracks, the app Design page,
     `test_viz_mr004` and part of `test_frameMR003` (`MR003_layout_lean80.mat`) cannot run.
   - The base macros `MR002_build_car_D.bas` and `MR002_weldment.bas`, which `frameMacroModel` "exactly" mirrors, are
     absent.
   - `reports/ranking/` is empty.
   - `car/carMR002.m.bak_postX` is a stray file.
10. **Windows-only and user-path-bound.** The `.bas` `DEFAULT_FILE` constants hard-code
    `C:\Users\yoges\Documents\FSAE_SimSuite\…`, and the job launchers and `runTestsInBackground` assume `matlab.exe`.
    `MR005_weldment_F.bas` still says "MR004_build_car_E.bas / MR004_variables.txt" in its header and prompt, although
    its default path is MR005.
11. **Stale docs.**
    - `AGENTS.md` and `README.md` (25 Oct) have no `chassis/`, frame FE, FS 2027, MR002–MR005 or Design page. AGENTS
      lists 12 app pages and gives folder counts of car 11, rules 3, structure 6, where the code has 19, 9 and 13.
    - `docs/CHANGELOG.md` has MR005 and 2 Nov MR003 entries but **no MR004 entry**; that work is only in
      `tests/results/commitmsg_mr004{a,b,c}.txt` and the git log.
    - The theory guides date from 15 Oct, with nothing on frame FE, fatigue, MMM calibration or FS scoring.
    - `reports/MR003/RESUME.md` is a 3 Nov status note.
    - Smaller wording errors: the `frameFatigueSpectrum` header mentions an "IIW S-N curve" while its defaults are
      EN 1993-1-9; the `tire_params_prior` header describes a 10 in tyre.
12. **Known modelling limitations, recorded in the code or CHANGELOG.**
    - The calibrated QSS mis-ranks cars whose MMM limit is stability-bound.
    - The ±1.5 pt bar-search resolution of the direct scorer is the size of the MR005 vs MR004 gap (336.1 vs 337.4).
    - 12 stuck frame members at FAT 45 (6 at FAT 71) block further SKU merges.
    - The measured damper curves are used only when `dynoDataPath` is set (only `dev_mr005_realism` does this).
    - The transient MEX is stale or blocked, so the MATLAB fallback is slow.

---

# Appendix B. Pipeline audit (as-built MR003–MR005, audit, canonical procedure)

Snapshot `/home/claude/repo`, 4 Nov 2026 15:08 UTC (19:08 Dubai). Static review: code read, text logs/CSVs read, nothing
executed. `.mat` files are not in the snapshot, so anything stored only in them is marked **unverified**. Timestamps in
logs are Dubai local time (+04:00). Rules cited from `FS_Rules_2027_v1.0.txt`. `file:line` refers to the snapshot.

**State at snapshot.** The last commit is `10969d3` at 17:46 local (`gitlog.txt:1`). Chain B finished at 18:23
(`tests/results/chain_mr005_b.log`). `chain_mr005_final.ps1` started at 18:30 and was still waiting on the node solves
(`chain_mr005_final.log`, `mr005_nodes_rear.log`). So MR005 reports are chain-B outputs. They are already being replaced
(MR004 rear, relaxed design basis), and the CHANGELOG MR005 entry was written before either chain finished.

---

## 0. Ten-line verdict

1. There is no single pipeline. Every sprint is a set of `tests/dev/dev_mr00x_*.m` scripts connected by PowerShell
   chains that poll for files and log strings. The library orchestrators `optimizeEverything`, `optimizeCar`,
   `optimizeSetup`, `tuneDampers`, `optimizeDriveline`, `optimizeMassLayout` and `transientGate` are never called by
   MR003–MR005 (grep over `tests/dev/dev_mr00[345]*`).
2. The sprints share one QSS scorer (calibrated QSS, FS 2027 D 9.1.1, frozen MR003 course ensemble and Tmin). The app
   and library optimisers use a different FSAE-style scorer.
3. Stages run in the order stations → corners → frame. The frame's mass and stiffness are decided last and never fed
   back. Stage 1 assumed K ≈ 2241 N·m/deg; the sized frame came out at 1290, below the stage-1 surrogate's own box
   (1500–5000). The frame also cost 7.3 kg and about 10.8 QSS points.
4. The frame is a fixed macro template. Pickups hang on its stations as tab feet. 16 of 37 load points sit 30–380 mm
   off a joint. Those are exactly the 12 "stuck" members that no catalogue tube can pass.
5. The frame-in-the-loop pick (stage 3a) ranks frames by points while ignoring how many members are stuck, which
   rewards under-designed frames. It picked the combination with the most stuck members (12 vs 8).
6. The QSS and the 7-DOF disagree in sign: the stage-1 frame scores +10.8 pts on QSS and −15.8 pts on 7-DOF.
   The like-for-like benchmark is a tie within the scorer's ±1.5 pt noise: MR003 332.7, MR004 337.4, MR005 336.1.
7. Half-integrated features: mount-brace synthesis adopted 0 braces in MR005. Node-constrained actuation has never
   produced a feasible solve (MR004 [N] infeasible; MR005 rear still failing at stage 1). Topology removal has never
   removed a member. The SKU cap cannot bind (8 sweep configurations gave 2 distinct frames).
8. The fatigue and load basis changed four times within MR005 (FAT 45 → 71 → 90 → "relaxed": 71 / 550 km / γMf 1.0 /
   15 mm kerb). The benchmark mixes bases and the labels are wrong.
9. Several real bugs and reproducibility gaps (§2.8). The worst: the stage-5 chain-wrap failure is only a warning;
   stage 4 failed silently while the chain logged it as done; the code no longer matches the committed CSVs.
10. The fix: one pipeline with one scorer object and explicit fidelity. Corners first, then a pickup-first ground-structure
    frame checked against FS T 1.1.11 triangulation only where T 3.11.5 / T 3.14.1 / T 3.15.1 require it. Then one
    closing iteration back to the stations, and 7-DOF + tyre-box acceptance gates (§3).

---

## 1. As-built procedures

### 1.1 The scorer every sprint uses (and the one it doesn't)

| Item | Sprint scorer (MR003–MR005) | Library scorer (`optimizeEverything`, `optimizeSetup`, app) |
|---|---|---|
| Function | `tests/dev/mr003FsDirect.m:6-12`; MR005 wraps it as `mr005Score.m:11-14` (rigid links, 14 400 rpm, no TC/LC) | `opt/private/robustPoints.m:32-47`, `opt/optimizeSetup.m:156-159` |
| Formula | FS 2027 D 9.1.1 quadratic, uncapped above Pmax (`rules/fsScore2027.m:1-18`) | FSAE-style D.9.4/D.10.4/D.11.4/D.12.13 linear/quadratic with floors |
| Bars | `bestArbMMM` per car: coarse grid at Vc = 15.76 m/s (`mr003FsDirect.m:9`); 3×3 scan + compass to 1/16 of the box (`lapsim/bestArbMMM.m:23-31`) | car's own bars |
| Grip | QSS ay scaled to the yaw-moment-diagram trimmed limit (`ayCalibration`, `mr003FsDirect.m:10`) | uncalibrated |
| Courses / Tmin | 6-course ensemble + `Vc` from `reports/MR003/stage1i_surface.mat`; Tmin from FSG26 accel/skid, AX/End = MR002E QSS times ÷ mean sim/winner ratio (`dev_mr003_stage1j.m:18`) | `pointsContext` / `benchFromCar` |
| Cost | ~6–8 min per car (`mr005_bench_*.log`: 379–500 s "as designed") | — |

Resolution: the CHANGELOG puts the bar-search noise at ±1.5 pt (`docs/CHANGELOG.md:26`). The coarse search can also fail
outright (MR003 v3 combo 243.7 vs ~351, `mr003_stage3_v3full.log`; `dev_mr003_outlier.m`). The MR005 final bars
[350 250] are exactly the centre of the registry box (`reports/MR005/MR005_summary.json`). That suggests the search
never left its start point. **Unverified**: it could be a genuine optimum.

### 1.2 MR003 (2–4 Nov; final path "v3")

| # | Script → output | Optimises (free) | Held / inputs | Objective, fidelity | Runtime (logs) |
|---|---|---|---|---|---|
| 1i | `dev_mr003_stage1i.m` → `reports/MR003/stage1i_surface.mat` (RS, G, **ctx, Vc, arbFix**) | — (60+16 LHS on [ff, h, m, L, K]) | MR002E car, one fixed bar pair, box K 1000–3200 (`:28`) | event-time GP; hold-out R² 0.84–0.88 AX/End (`mr003_stage1i.log`) | 12 min |
| 1j/1j2 | `dev_mr003_stage1j*.m` → `stage1j.mat` (**Tmin**), layout | stations dxD dzH dFH dMH gE dd + free components; L held 1550; lean by rule margin (8°) | `frameBaseMR003REF`, rules layer | `optimizeFrameLayout` on GP − 0.15·Izz (`opt/optimizeFrameLayout.m:34,68`); direct check 355.19 vs MR002E 354.79 (`mr003_stage1j2.log`) | 28 min |
| 1k, 1l, 1m | own-bar cross-check; build tolerances; pedal box → `MR003_layout.mat` (v2 kept) | as 1j | — | QSS direct | 8 / 24 min / — |
| 2 | `dev_mr003_stage2.m` ×4 (env `MR003_AXLE/SEED/NSTARTS/TAG`) → `solve_<axle>_<tag>.mat` | all corner hardpoints inside `frameCornerBoxes` | stations | ranked lexicographic kinematic targets (`rankedTargets`, default order: `reports/ranking/` is empty) | 14–47 min; v3 fronts 92–114 min |
| 2b/2c | actuation-only re-solves, front-bay pedal re-solve | rocker/damper/pushrod | wishbones | ranked actuation targets | — |
| 3 | `dev_mr003_stage3.m` (env `MR003_PICK`, `MR003_EXPORT_ONLY`) → `MR003_geometry.mat`, `MR003_variables.txt`, benchmark CSV | combination pick ("load-first" = least toe-link load within 0.5 %) | — | QSS direct; derived-compliance and 7-DOF reported only; `optimizeCoP` after export | 24–36 min |
| 4, 5 | `perEventSetup`; gearing + Endurance map with efficiency (`mr003FsDirectEff`) | bars/camber/toe per event; sprocket, rev limit | springs (ride-frequency design) | QSS + MMM; QSS + fuel model | — |

Frame in MR003: no member sizing. K is the `frameTorsionFE` ratio × 2302 (the MR002E hoop-node value,
`chassis/frameBaseMR002E.m:40`; `optimizeFrameLayout.m:100,129`). Result: MR003 353.40 vs MR002E 354.79, so the RESUME
gate "beat or tie every earlier car" was not met (`mr003_stage3_v3full.log`; `reports/MR003/RESUME.md`).

### 1.3 MR004 (4 Nov 07:00–12:53, then stopped)

| # | Script → output | Optimises | Notes |
|---|---|---|---|
| 1 | none: the MR003 v3 stations. Pedal-tray pass `dev_mr004_tray_layout.m` → **`reports/MR003/MR004tray_layout.mat`** | — | an MR004 artefact written into the MR003 folder; `carMR004.m:36,39` |
| 2 | `dev_mr004_stage2.m` ×4 + variants `''/heel/bs08/tray` (env `MR004_AXLE/SEED/NSTARTS/TAG/VARIANT`) | corners | fronts 90–113 min, rears 37–38 min |
| 2b | `dev_mr004_stage2b_nodes.m` → `solve_*N/C.mat` | actuation with frame-tube clearance + node windows | front [N] **infeasible** (gMax 90.9), [C] used (`mr004_s2b_nodes_front.log`); header says rear nodes cannot work (`:7-9`) |
| 3 | `dev_mr004_stage3.m` (env `MR004_FRONTS`, `MR004_REQUIRE_NC`, `MR004_PICK`, `MR004_FRAMEPICK`, `MR004_EXPORT_ONLY`) | pick (load-first ±0.5 %, `:51`), optional frame-in-loop on combos within 1.5 pts with **pointsPerKg 1.3 hard-coded** (`:57-73`), then `optimizeFrameMembers` with measured rates (`:124`) | provisional run K 4066 = FE 1767 × old 2.3 scale (`mr004_stage3_prov.log`), dropped later (`:115`); v2b stopped by the user (`job_mr004_stage3_v2b.bat`) |
| 4, 5 | `dev_mr004_stage4_setup.m`, `dev_mr004_stage5.m` | — | **never ran** (no logs) |

### 1.4 MR005 (4 Nov 13:41–18:36 + final chain in flight)

| # | Script / job → output | Free | Held / fixed inputs | Objective & fidelity | Hand-off | Wall time |
|---|---|---|---|---|---|---|
| 1i | `dev_mr005_stage1i.m` → `reports/MR005/stage1i_surface.mat` | — (90+18 LHS) | base `mr005Base` = MR002E + unsprung model (`car/mr005Base.m:5-7`); **reuses MR003 ctx, Vc, arbFix** (`:13`); box K 1500–5000, m 300–345 (`:15`) | event-time GP, R² hold-out 0.76–0.78 (`mr005_stage1i.log`) | file | 24 min |
| 1 | `dev_mr005_stage1.m` ×3 (env `MR005_L0`, `MR005_TAG`) → `stage1_L*.mat` | dxD dzH dFH dMH gE **L** dd + free components | lean 8, `mr005FrameBase` (pedal box, `chassis/mr005FrameBase.m:9`), fast rules, 1 start, 3000 evals (`:16-18`) | GP → `fsScore2027`, minus 0.15·Izz; then direct QSS | file | 14–15 min each, parallel |
| 1ref | `dev_mr005_stage1ref.m` → `stage1_Lref.mat` | — | MR003 v3 stations | direct QSS 346.45 | file | 7 min |
| 1pick | `dev_mr005_stage1pick.m` → `MR005_layout.mat` (car, S, B, R, p) | pick = max direct (`:15`); pedal tray (`:27-38`) | — | direct 349.12 (surrogate ranked it last: 354.63 vs 358.8, `mr005_stage1pick.log`) | file | 2 min |
| 2 | `dev_mr005_stage2.m` ×4 (env `MR005_AXLE`, `MR005_SEED`, `MR005_NSTARTS`) → `solve_<axle>_<seed>.mat` | all corner + actuation points | seed = MR004 `solve_*_trayC/carC` with the rear shifted by dL (`:15-18`); frame tubes from a **seed-geometry** export (`:22-27`) | ranked targets + transmission angle ≥ 40°, 15 mm tube clearance, spring catalogue | file | fronts 107–113 min, rears 40–42 min |
| ctx | `dev_mr005_ctx.m` → `stage3ctx.mat` | — | seed car = MR005 stations + **MR004 corners** | kerb strike (7-DOF, 25 mm), fatigue spectrum (QSS laps, 1100 km, FAT 45), rates by finite difference on QSS: 1.208 pt/kg, 0.1087 pt/100 N·m/deg (`mr005_ctx.log`) | file | 31 min |
| bench | `dev_mr005_bench.m` (env `MR005_BENCH`) → `bench_<car>.mat` | own frame sized by `mr005Frame` with its own ctx (`:29`) | — | QSS | file | 45–57 min each |
| 3a | `dev_mr005_stage3a.m` (env `MR005_PICK`) → `MR005_geometry.mat`, `MR005_variables.txt`, `stage3a.mat` | pick of front × rear (4 combos, each sized in `parfor`, `:27-38`) | ctx kerb/fatigue/rates of the seed car | max `framePts` after bump-steer ≤ 0.10 gate (`:46-49`) | files | 23 min |
| 3b | `dev_mr005_frame.m` (env `MR005_SKULIST`) → `frame_<fam>_sku<k>.mat` | tube sizes per (family, maxSkus) (`:11-12`) | stage3a context | optimiser's own linear points | files | 17 min |
| 3c | `dev_mr005_stage3c.m` → `MR005_frame.mat`, CSVs, `MR005_summary.json`; **appends** SKU/brace/ENV rows to `MR005_variables.txt` (`:52,70-76`) | SKU count = fewest within 0.25 pt (`:18-20`) | — | re-score with `carMR005()` (`:49`) | files | 6 min |
| 4 | `dev_mr005_stage4_setup.m` | bars/camber/toe per event; damper click by ζ_LS ≈ 0.7 rule (`:13-41`) | springs | QSS + MMM | — | **log empty, no outputs** |
| 5 | `dev_mr005_stage5.m` → gearing / endurance-map CSVs | rear sprocket 44–58, Endurance rev limit | everything else | QSS + fuel model, FS incl. D 9.4 (scores ~387, not comparable with 336) | file | 15 min |
| real | `dev_mr005_realism.m` (env `MR005_REAL`) → `realism_<car>.mat` | — | — | 7-DOF accel/skid/AX; Endurance = QSS × AX ratio (`:39`) | file | 17–22 min each |
| final | `chain_mr005_final.ps1`: nodes (env `MR005_NODES_AXLE/FRONT/REAR`) → `dev_mr005_final.m` (env `MR005_FRONT`, `MR005_REAR`; default rear = `solve_rear_MR004.mat`) → `lfl45` ∥ SKU sweep (`MR005_SKULIST`) → 3c → realism | — | relaxed basis FAT 71, 550 km, γMf 1.0, 15 mm kerb (`dev_mr005_final.m:38-41`) | — | env vars + renames `frame_*` → `A_frame_*` (`chain_mr005_final.ps1:10`) | in flight |

Car definition chain: `carMR005` → `carMR004` → `carMR003` → layout `.mat` (`car/carMR005.m:23`; `carMR004.m:40`).
Each level adds geometry/frame files. `carMR005.m:34-40` adds the frame's `dMass` and K.

### 1.5 Runtime summary (from log timestamps; up to 8 MATLAB processes, `chain_mr005_b.ps1:2`)

| Unit of work | Cost |
|---|---|
| one direct QSS score (bars + calibration + 6-course ensemble) | 6–8 min |
| GP surface, 108 samples on 6 workers | 24 min |
| station search per seed (surrogate) + direct check | 6 + 7 min |
| ranked corner solve, front / rear (8–10 starts) | 107–113 / 40–42 min |
| frame sizing (`optimizeFrameMembers`, ~67 members, fatigue on) | 6.1–6.5 min (364–390 s) |
| kerb strike (36-state transient) | 24–38 s |
| 7-DOF accel / skid / AX | 84–133 / 84–113 / 136–183 s |
| MR005 chains A + B, wall clock | 14:43 → 18:23 = 3 h 40 min (+24 min surface, +~1 h side studies) |

---

## 2. Audit: where it got muddled

### 2.1 Logic that lives in dev scripts (and library code that lives on unused)
- **Pick rules, gates and data flow are script-only.** Bump-steer gate ≤ 0.10 (`dev_mr005_stage3a.m:46`), load-first
  pick (`dev_mr004_stage3.m:51`), SKU rule (`dev_mr005_stage3c.m:18-20`), pedal tray (`dev_mr005_stage1pick.m:27-38`),
  frame-tube sets (`dev_mr005_stage2.m:64-75`), node sets (`dev_mr005_nodes.m:33-55`), damper rule
  (`dev_mr005_stage4_setup.m:13-41`), gearing scan (`dev_mr005_stage5.m`). None of this is unit-tested.
- **The sizing method is a dev helper.** `tests/dev/mr005Frame.m` holds the kerb factors, the uniform-1×0.049 K
  reference (`:22`), the exchange-rate finite differences (`:26-33`) and the clamp `max(ppk,0)` (`:34`). The
  benchmark, the pick and the sweep all depend on it.
- **Library code depends on a sprint file.** `structure/kerbStrikeLoads.m:32` and `structure/frameFatigueSpectrum.m:41`
  load `reports/MR003/stage1i_surface.mat` when no tracks are given. `mr005Score.m:7-10` and every MR005 script do the
  same for ctx/Tmin. Delete or regenerate that file and the structure library changes behaviour.
- **Library orchestrators are not used** (§0.1). `optimizeEverything`'s stage order and gates (tyre box, `transientGate`,
  stability) never ran on MR003–MR005. No sprint script calls `tyreRobustness`/`tireEnsemble` (grep), although the
  24 Oct work (`docs/CHANGELOG.md:153-156`) found grip level is the dominant unknown (±120 pts).

### 2.2 Duplicated or diverging implementations (verified copies)
| Logic | Copies |
|---|---|
| rigid-translate a corner by dL | `chassis/frameLayoutApply.m:77`, `dev_mr005_stage2.m:51-62`, inline `dev_mr005_ctx.m:12-15`, `dev_mr005_rear4.m:8-11` |
| put corners on a car | `mr005SetGeo.m`, unused local `setGeo` `dev_mr005_stage3a.m:80`, `setGeo` in `dev_mr004_stage3.m:269` |
| kerb factors → `car.structure` | `withKerbFactors` in `dev_mr004_stage3.m:311` and `mr005Frame.m:46` |
| SKU/brace rows for the macro | `appendCadVariables` in `dev_mr004_stage3.m:274-307`, `dev_mr005_stage3c.m:109-138`, `app/FSAE_SimSuite.m:2549-2579` |
| actuation tube / node sets | `dev_mr004_stage2b_nodes.m`, `dev_mr005_stage2.m:64`, `dev_mr005_nodes.m:33` |
| "rigid + 14 400 rpm + no control" prep | `mr005Score.m:11-12`, `rigLim` in `dev_mr004_stage3.m` / `dev_mr005_stage5.m`, inline in `dev_mr005_realism.m:25-26`, `mr005Base.m:5-6`, `carMR003.m:20-22` |
| stage 4 / 5 | `dev_mr00{3,4,5}_stage{4_setup,5}.m`; MR005 headers still say "dev_mr004 … copy of dev_mr003" |
| frame FE | `structure/frameTorsionFE.m` (stage 1 K/mass) **and** `frameMacroModel`+`frameFE` (stage 3): two topologies for one frame |
| `FUP_Z = 412` (upper-FBHS height at the FH) | `cad/exportFrameVariables.m:37,70`, `car/carMR003.m:61`, `chassis/frameCornerBoxes.m:54`, `structure/frameTorsionFE.m:38`, `opt/optimizeFrameMembers.m:518` |
| engine lugs / laterals | MR002E coordinates hard-coded in `exportFrameVariables.m:41-43`, repeated in `carMR004.m:70` |

**Exchange rates come from three sources:** measured at the car (`mr005Frame.m:32`, `dev_mr004_stage3.m:124`),
hard-coded 1.3 pt/kg (`dev_mr004_stage3.m:68`), and library defaults 0.85 pt/kg and 0.0008 pt/(N·m/deg)
(`opt/optimizeFrameMembers.m:58`), which the app uses (`app/FSAE_SimSuite.m:2045` passes none).

### 2.3 Behaviour switched by OPT_* flags and env vars with different defaults
| Switch | `exportFrameVariables` writes | `frameMacroModel` default | `.bas` default (`cad/MR005_build_car_F.bas`) |
|---|---|---|---|
| `OPT_DIAG_TOP` | 1 (`:58`) | 0 (`frameMacroModel.m:91`) | 0 (`:377`) |
| `OPT_STRUT` | 0 | 1 (`:119`) | 1 (`:413`) |
| `OPT_LPSTRUT` | 0 | 1 (`:163`) | 1 (`:486`) |
| `OPT_FH_UF` | 0 | 1 (`:129`) | 1 (`:423`) |
| `OPT_HR` | 1 | 0 (`:152`) | 0 (`:468`) |
| `OPT_FLFAI_POST` | never written | 1 (`:100`) | 1 (`:387`) |
| `OPT_PEDAL_TRAY`, `OPT_POST_TO_UPPER`, `OPT_DIFF_NODES`, `OPT_REAR_DAMPER_BRIDGE` | only when the car flag is set (`:63-66`) | 0 | 0 |

The FE and the macro agree with each other. Both disagree with the exporter's defaults, so any variable file not
produced by the current exporter (old reports, hand edits, `ctx_variables.txt` vs `MR005_variables.txt`) silently gives
a different frame. Also, `N_BRACE`/`BRACE<k>`/`SKU_*` rows are read by the macro (`.bas:527-531,733`) but **not** by
`frameMacroModel`. Re-reading the final variable file into the FE drops the braces and sizes.

About 20 env vars steer MR003–MR005 (`MR00x_AXLE/SEED/NSTARTS/TAG/VARIANT/PICK/FRONTS/REQUIRE_NC/FRAMEPICK/EXPORT_ONLY`,
`MR005_L0/TAG/FRONT/REAR/SKULIST/NODES_*/REAL/BENCH`). None is recorded in the outputs. The final chain also renames
files to switch behaviour (`chain_mr005_final.ps1:10`).

### 2.4 Objectives that disagree
- **QSS vs 7-DOF.** MR005 `nf` (stage-1 frame: K ≈ 2241, 320.7 kg) vs the sized frame (K 1290, 328.1 kg): QSS 346.94 vs
  336.12, but 7-DOF 201.23 vs 216.99 (`mr005_realism_MR005nf.log`, `mr005_realism_MR005.log`). The heavier, softer car
  is 1 s faster on 7-DOF autocross. Physically that only makes sense if K is acting as a balance trim. The MR005 front
  has RC 169 mm, Ackermann −14 %, trail 57 mm. The bands are 25–50 mm, 50–100 % and 10–20 mm
  (`opt/kinematicTargets.m:18,21,35`; `MR005_corner_metrics.csv`). A softer frame moves the elastic LLTD toward the
  mass split (`vd/chassisComplianceLLTD`) and offsets the front's geometric load transfer. **Hypothesis, unverified**,
  but it matches the 24 Oct "softest frame wins" artefact (`docs/CHANGELOG.md:106`).
- **The 7-DOF runs on different bars.** The realism and rear4 scripts score the QSS through `mr003FsDirect` (coarse,
  Vc 15.76 m/s), then run the 7-DOF on `bestArbMMM(aeroConfig(c,'full'))` with defaults (fine grid, 15 m/s)
  (`dev_mr005_realism.m:28-29`, `dev_mr005_rear4.m:17`). The two fidelities are therefore not compared on one setup.
  Endurance on 7-DOF is QSS × AX ratio (`:39`), so 2/3 of the "7-DOF points" are extrapolated. The realism runs for
  MR002E/MR003/MR004 have no frame feedback (`:5-6`); MR005's does. That column is not like-for-like; the `nf` row is.
- **Exchange rates measured on one model, traded on another.** Rates come from QSS finite differences at the
  **seed** car (MR004 corners): +5 kg, and +1000 N·m/deg from the uniform-1×0.049 frame's K, which MR004 logged as 700
  (`mr004_stage3_v2.log`). They are clamped ≥ 0 and then used to trade mass against K for every combination and the SKU
  sweep (`mr005Frame.m:26-34`). The 7-DOF result above says even the sign of the K value is uncertain. The suite's own
  24 Oct finding says K should be set by a handling criterion, ≳ 3–5 × (Kf + Kr), not by points
  (`docs/CHANGELOG.md:106`). MR005 never checks that.
- **Three definitions of K in one car:** hoop-node idealisation 2302 × FE ratio (stage 1,
  `optimizeFrameLayout.m:100,129`); old 2.3 × FE scale (MR004 provisional, 4066). That 4066 sized the MR005 surrogate
  box (`dev_mr005_stage1i.m:4,15`). Finally free-free FE × 1 (`mr005Frame.m:34`, 1290). The final car lies outside the
  box that chose its stations.
- **The surrogate.** It ranked the three MR005 seeds in reverse order (predicted 358.8 / 355.7 / 354.6 vs direct
  347.3 / 347.9 / 349.1). It predicted 275.9 for MR002E in MR003, where the direct score was 354.79 (`mr003_stage1j2.log`).
  The direct spread between the MR005 stations (2.7 pt vs the MR003 v3 reference) is about 2σ of the bar noise.
- **Ranked corners are not scored on points.** Lexicographic targets with roll camber first let late-stage bands fall
  far outside (above). The CHANGELOG reports this as convergence (`docs/CHANGELOG.md:24`).
- **Stage 5** maximises FS points including D 9.4 Efficiency, with EFmin anchored on MR002E as designed
  (`dev_mr005_stage5.m:3-6,15-17`). Its 387–400 points are not comparable with the 336 elsewhere.

### 2.5 Fatigue / load-basis variants inside one sprint
| Run | Detail | Life | γMf | Kerb | Result | Source |
|---|---|---|---|---|---|---|
| ctx / 3a / 3b / 3c / bench / lfl45 | FAT 45 (EN 1993-1-9 Table 8.7 CHS) | 1100 km | 1.15 | 25 mm | 40.8 kg, 12 stuck | `frameFatigueSpectrum.m` defaults, `mr005_stage3c.log` |
| fatsens | FAT 71 / 90 | 1100 | 1.15 | 25 | 37.3 / 37.1 kg, 6 / 5 stuck | `MR005_fatigue_detail_sensitivity.csv` |
| designbasis | FAT 71 + life/kerb/γMf variants | 550–1100 | 1.0–1.15 | 15–25 | 37.6–38.3 kg, 6 stuck | `MR005_design_basis.csv` |
| final (in flight) | FAT 71 | **550** | **1.0** ("not justified" in `dev_mr005_designbasis.m:6,16`; "TEAM DECISION" in `dev_mr005_final.m:34-37`) | **15 mm** | — | `dev_mr005_final.m:38-41` |

The recurring spectrum comes from **QSS laps** (smooth road), the rare case from a 7-DOF kerb. Bumps never enter
fatigue. Stale descriptions: "50 mm kerb" in `dev_mr004_stage3.m` comments and the app tooltip
(`app/FSAE_SimSuite.m:1543`) vs the 25 mm default (`kerbStrikeLoads.m:26`). The teaching note says m = 3; the default
is m = 5 (`frameFatigueSpectrum.m:18,28`).

### 2.6 Half-integrated features
- **Mount-brace synthesis** (`addBraceCandidates`, `optimizeFrameMembers.m:503-613`): MR004 adopted 4 braces
  (`MR004_mount_braces.csv`); MR005 adopted **0** (`N_BRACE = 0` in `MR005_variables.txt`, `nBraces 0` in
  `MR005_summary.json`, empty table in `mr005_stage3c.log`). Engine lugs are skipped by construction
  (`startsWith(nmL,'ENG_')`, `:555`), yet `MR005_mount_flags.csv` marks ENG_A–D `needsBracket` at 122–203 mm from a
  joint. The candidate filter (frame-plane test, pedal and T 4.2 templates, actuation link sweep + 15 mm, mirror
  symmetry; `:529-547`) was tightened in the 4 Nov review. Adoption requires a stuck/upsized host and a lexicographic
  gain (`:154-155`). The "8 candidates" figure is **unverified**: `R.braceCandidates` is only in `.mat`.
- **Node-constrained actuation** (`rp.actuationNodes`, `evaluateActuationR.m:48-50,67-72`, plan-view window) is set
  only in dev scripts. `carMR004/5` never store `frameTubes`/`actuationNodes`, and `rankedParams.m:40` copies only what
  the car holds, so later re-checks such as `dev_mr005_final.m` `evaluateActuationR` do not enforce them. Track record:
  MR004 front [N] infeasible; MR005 rear stage 1 error 1.996 (MR −1.11) on a rail with only two joints
  (`mr005_nodes_rear.log`). That repeats what MR004 had already shown impossible (`dev_mr004_stage2b_nodes.m:7-9`).
- **`OPT_DIFF_NODES`** moves the diff loads to post nodes in the FE (`frameMacroModel.m:243`). The CAD draws plates as
  "requirements" (`.bas:608`), but `MR005_mount_flags.csv` still shows DIFF arms of 289–382 mm. The flag changes the FE
  load path without any member that implements it.
- **Pedal tray** is applied after the station search (`dev_mr005_stage1pick.m:27-38`), raising the pedal box 38 mm.
  The search never saw it.
- **Topology removal** (`optimizeFrameMembers.m:175-181`) only visits non-mandatory, unloaded, non-brace members. No
  MR004/MR005 log contains a "removed …" note. It has never removed anything. The final chain's "topology removal on"
  comment changes nothing (it is default-on).
- **SKU merge:** merges that add a stuck member are refused (`:202`), so `maxSkus` cannot bind. The 8-configuration
  sweep produced 2 frames (imperial 2–6 all 7 sizes; metric 3/4/6 all 5 sizes; `MR005_sku_sweep.csv`): 17 min for no
  information.

### 2.7 Stage-ordering problems
1. Stations (stage 1) are chosen on MR002E corners, one fixed bar pair, K ≈ 2241 and the pre-frame mass. The frame
   (+7.3 kg, K 1290) arrives in 3c and never returns. The `nf` vs sized gap (10.8 QSS pts) is larger than every station
   decision MR005 made (≤ 2.7 pts).
2. Pickup X is pinned by stage-1 stations: rear-leg X = MH line and post X, front-rear legs = FH X
   (`chassis/frameCornerBoxes.m:62-72`). Corners are solved on a frame that is then sized for loads it cannot avoid.
3. Stage 2's clearance tubes come from the **seed-geometry** export (`dev_mr005_stage2.m:20-23`). The context comes
   from the seed car (`dev_mr005_ctx.m:9-16`). The pick then reuses both for every combination.
4. Setup (stage 4) and gearing (stage 5) run in parallel on the stage-3 bars. Dampers come last via a rule, with no
   7-DOF tuning (`tuneDampers` is unused).

### 2.8 Bugs and reproducibility defects
| # | Severity | Finding | Where |
|---|---|---|---|
| B1 | high | 3a pick maximises points while ignoring stuck members. Under-designed frames are lighter, so frames that fail more score higher. 12-stuck combo picked over 8-stuck by 1.8 pt (inside noise). MR004 did the same (9 over 8). | `dev_mr005_stage3a.m:49`; `MR005_frame_pick.csv`; `MR004_frame_pick.csv` |
| B2 | high | The car going to CAD has 12 members over their limits (ratio up to 2.72, `MR005_tube_schedule.csv`). Like-for-like benchmark frames have 9–12 stuck (`mr005_bench_*.log`). | 3c, bench |
| B3 | high | Stage 5 keeps 13/54 although chain wrap is 118.0° < 120°; the warning says "keep the next-best" but the code doesn't. | `dev_mr005_stage5.m:45`; `mr005_stage5.log` |
| B4 | med | Endurance rev-limit optimum sits on the scan bound (10 500 rpm). Not bracketed. | `dev_mr005_stage5.m:47`; `MR005_endurance_map_scan.csv` |
| B5 | med | Stage 4 produced nothing (0-byte log, no setup/damper CSV, so the `MR005dyno` realism never ran). The chain logs "4 done" anyway. | `chain_mr005_b.ps1:17-18`; `tests/results/mr005_stage4_setup.log` |
| B6 | med | 3c labels the MR005 row "gusseted nodes, FAT 71" whatever the basis. The committed `MR005_benchmark.csv` (row "MR005", 336.12 in all three columns) was written by an older revision of the script. | `dev_mr005_stage3c.m:87` |
| B7 | med | `dev_mr005_final.m` overwrites `stage3a.mat` (points NaN, `Rbest=[]`) after a copy-once to `stage3a_A.mat`. Re-runs depend on order. | `dev_mr005_final.m:9-10,43` |
| B8 | med | 1pick re-derives the stations from the same B and v and fails a packaging row the search passed. It then saves B with `pedalBox.clearance = 28` beside an S built at 3, so `MR005_layout.mat`'s B and S disagree. Every later `exportFrameVariables(car,S,B)` reads both. | `dev_mr005_stage1pick.m:21-25`; `mr005_stage1pick.log` |
| B9 | med | Actuation clearance and node constraints are not persisted (B and §2.6). Final re-checks are weaker than the solve. | `rankedParams.m:40`; `dev_mr005_final.m` |
| B10 | low | 3c appends to `MR005_variables.txt`. Running 3c twice without re-export duplicates `N_SKU`/`ENV_*` rows. | `dev_mr005_stage3c.m:52,70` |
| B11 | low | Rule rows T 3.12.1, T 3.8.3, T 3.9.3, T 3.14.1 (incl. the 100 mm-above-USIS triangulation trigger), T 3.2.6 and T 5.5.4 are `info` only. No node-to-node triangulation check exists anywhere. | `rules/checkFrameRules.m:138-144` |
| B12 | low | Docs: no CHANGELOG entry for MR003 stages 2–5 or for MR004 (`docs/CHANGELOG.md` headings). `AGENTS.md:7` was last rebuilt 24 Oct (MR001, FSAE rules). The `carMR003.m:7` header says TC/LC on; the code turns it off (`:21`). | — |

### 2.9 The four data points, checked
- **(a) Template frame, pickups as tab feet: confirmed.** Feet are "the hoop / rail / post at the pickup's X and Z with
  the tube's Y" (`exportFrameVariables.m:10-12,76-88`). Posts are created at FUFAI/rack/FLFAI X (`frameMacroModel.m:95-115`).
  Laterals sit at fixed Z/X (`FUP_Z 412`, `ENG_LAT_F_Z 340`, `ENG_LAT_R_Z 513`, `HR_Z 830/1020`, `STRUT_X 699.5+d`,
  `FLOOR_X 800/960+d`; `:37,43,54`). This is the reverse of pickup-first CAD practice. Consequence: 16/37 load points
  are flagged off-node (`MR005_mount_flags.csv`). The stuck list is exactly those hosts plus two hoops on joint fatigue.
- **(b) 0 braces adopted, engine bosses skipped: confirmed.** "8 candidates": not verifiable from text (see §2.6).
- **(c) Rear box mandatory: confirmed and broader.** Rear post, lower rail, upper rail, diagonal (`frameMacroModel.m:157-160`)
  and the rear top lateral (`:181`) are all `mandatory = true`, hence not removable (`:328`). FS T 3.11.5 requires only
  that the brace lower ends be "supported back to the upper [and] lower attachment point of the main hoop to the side
  impact structure by a node-to-node triangulated structure". T 1.1.11 defines that as a projection "onto a plane".
  T 3.11.5 does not name the plane. Side view is the natural reading; confirm with an FS rules query before relying on
  it. Two members (PT–M8, PT–M1) would satisfy it. The four-member box and the lateral are one solution, not the rule.
- **(d) Rigid-frame case higher on QSS, lower on 7-DOF: confirmed with a correction.** The case is "no frame feedback"
  (`carMR005(struct('frame',false))`, `dev_mr005_realism.m:13`): K ≈ 2241 from the stage-1 ratio and 7.4 kg less. It is
  not a rigid frame; links are rigid in both. Numbers in §2.4. The 7-DOF and QSS bars also differ (B-list, §2.4).

---

## 3. Recommended canonical procedure ("most optimised car")

### 3.1 Principles
1. One scorer object `S = scorer(ctx, fidelity)` with `fidelity ∈ {qss, qss-fine, qss-tyrebox, 7dof}`. Bars are solved
   once per car at the fidelity's resolution and reused by every model scoring that car. The noise σ is measured and
   stored with each score. Do not rank on differences below 2σ. Use rule margin, mass or manufacturability instead.
2. Search on QSS, accept on 7-DOF + tyre box. Never take an exchange rate from one model and trade it in another
   without checking the sign in the other.
3. Pickups before frame. Rules decide only what the rules name. Loads decide the rest.
4. Infeasible never beats feasible: every pick is lexicographic on (rule fails, stuck members, points). That is
   `better()` in `optimizeFrameMembers.m:416-420`; make it the pipeline's comparator.
5. Close the loop once: frame mass and K go back to the station stage, and the run repeats until the station pick
   is stable (expected 2 passes).

### 3.2 Stages
| # | Stage | Free | Held | Objective / fidelity | Gate before next stage |
|---|---|---|---|---|---|
| 0 | Context & regression | — | ctx (courses, Vc, Tmin) moved to `data/scoring/FS2027_ctx_v1.mat` | re-score MR002E/MR003/MR004/MR005 at `qss-fine` and `7dof` with the same bars; measure σ (repeat with perturbed bar starts) | bench reproduces within σ; σ recorded |
| 1 | Package / stations | dxD dzH dFH dMH gE L dd, free components, ballast | driver, engine, pedal box **incl. tray**, lean by rule margin | GP proposes; `qss-fine` direct ranks; frame mass & K from the **frame model of the previous pass** (pass 1: regression of stage-3 sizing over stations); GP box must contain K 1000–5000 | full rules; pick beats reference by > 2σ, else keep reference |
| 2 | Corners | all hardpoints in **packaging volumes** (inboard pickups free in X along the bays, Y = tab band to a side-plane tube) | stations | ranked targets **plus** hard bands for RC, trail, Ackermann (`kinematicTargets`) or an explicit waiver; low-priority frame proxy Σ\|F\|·d(pickup, nearest rule node) | feasible; bump steer ≤ 0.10°; bands met; persist clearance/node constraints in `car.chassis` |
| 3 | Frame synthesis (§3.3) | members (ground structure) + sizes | pickups, rule nodes, design basis declared once | min mass − ppk⁻¹·value(K) s.t. ratios ≤ 1, local pickup stiffness, K ≥ Kmin = 3 × (Kf + Kr) | **zero stuck**; triangulation checks pass; T 3.2.1 classes |
| 4 | Pick | front × rear combinations, each with its own stage-3 frame | — | lexicographic (fails, stuck, `qss-fine` points) | top-2 within 2σ go to 7-DOF |
| 5 | Close loop | — | — | if \|Δm\| > 2 kg or K differs > 25 % from stage-1 assumption → back to 1 with the new frame model | stable pick |
| 6 | Setup | bars/camber/toe per event (`perEventSetup`), then dampers on 7-DOF (`tuneDampers`) | springs (aero platform check via `aeroPlatformReport`) | QSS+MMM, then 7-DOF | `transientGate` no worse (slalom, step steer, trail brake) |
| 7 | Driveline / efficiency | sprocket, Endurance map | car | QSS + fuel model, FS incl. D 9.4 | packaging rows pass (chain wrap) **as a constraint**; optimum bracketed |
| 8 | Acceptance | — | — | final car vs MR004/MR005 like-for-like at `qss-fine`, `7dof` (same bars, Endurance by ratio flagged), `qss-tyrebox` (λμ 0.85/1.0/1.08 + load-sensitivity box) | wins by > 2σ on QSS, not worse than −2σ on 7-DOF, tyre-box win rate ≥ 80 %, derived-compliance budget met |

### 3.3 Frame: pickup-first ground structure with rule-scoped triangulation
- **Nodes.** Rule nodes come from the stations: bulkhead corners, FH base / USIS / brace attach / top, MH base / USIS /
  brace attach, brace foot PT, harness bar ends. Add one node per load point at its tab foot: 8 wishbone pickups per
  side, tie-rod inner, rocker pivot, damper eye, rack mounts, engine lugs, diff-carrier points, seat and harness points.
  Optional Steiner nodes at bay mid-points.
- **Mandatory members (what the rules name):** hoops (T 3.9, T 3.10); bulkhead (T 3.13); FBHS upper / lower / diagonal
  per side with the 50/100 mm conditions (T 3.14.1); SIS upper / lower / diagonal per side (T 3.15.1); MH braces
  (T 3.11.1–4); FH bracing (T 3.12.1); harness bar with T 5.5 bracing.
- **Constraint, not template:** MH bracing support (T 3.11.5). The side-view (XZ) projection of the members joining PT,
  M1 and M8 must be node-to-node triangulated (T 1.1.11). Implement it as a 2-D truss rank test: with M1 and M8 pinned,
  the projected equilibrium matrix has full row rank (no mechanism). Apply the same test to FBHS (T 3.14.1) and SIS
  (T 3.15.1) as regression checks. Everything else is loads-only and may use NS tubing (T 3.2.5).
- **Candidates.** All node pairs 80–600 mm long, in a frame plane, clear of keep-outs, weld angle ≥ 30°. Reuse
  `placeable`, `tubeAngle` and the keep-out sets in `addBraceCandidates` (`optimizeFrameMembers.m:529-547,634`),
  **including engine lugs**.
- **Optimiser.** Start from the mandatory set plus, for each pickup node, the two shortest candidates that triangulate
  it in its principal load plane. Then run greedy add/remove with the existing fully-stressed sizing, SKU merge and
  fatigue (§2.5 basis fixed at stage 0). Use `energyShare` to screen removals.
- **Export.** Generalise the macro's explicit `BRACE<k>` rows (`.bas:527-531`) to `NODE<k>` / `MEMBER<k>` rows. Keep
  the OPT_* template only for hoops and bulkhead, and make `frameMacroModel` read the same rows.
- **Uncertainty.** FE size roughly doubles (~67 → 120–150 members). With greedy moves each needing a re-size, expect
  30–90 min per frame (estimate from 6.3 min per sizing; not measured). Prototype on MR005's corners before committing.

### 3.4 Gates & acceptance tests (automated, each writes pass/fail into the run manifest)
G0 scorer regression and σ · G1 full `checkFrameRules` + triangulation tests + T 3.2.1 classes + tabs/weldability ·
G2 zero stuck members on the declared basis, with gusset nodes listed explicitly · G3 kinematic bands or signed waivers ·
G4 like-for-like benchmark (same scorer, same bars, same frame method, same basis) · G5 7-DOF on the same bars, plus a
7-DOF bar re-tune to separate setup from design (`dev_mr003_arb7dof.m` method) · G6 tyre box (`tyreRobustness`) ·
G7 `transientGate` · G8 derived compliance (toe/camber per kN inside budget) · G9 K ≥ 3 × (Kf + Kr) ·
G10 stage outputs exist and are newer than their inputs (kills B5).

### 3.5 Compute budget (one PC, 6–8 workers; from §1.5)
| Stage | Estimate |
|---|---|
| 0 regression (4 cars × qss-fine + 7-DOF) | ~1.5 h (parallel) |
| 1 surface (reuse if ctx unchanged) + 3 seeds + direct | 0.5–0.75 h |
| 2 corners (4 solves parallel) | ~2 h (front-limited) |
| 3 + 4 frame synthesis for 4 combos parallel + picks | 1–2 h (**uncertain**, §3.3) |
| 5 one closing pass (stages 1–4 again, corners warm-started) | ~3 h |
| 6 setup + dampers on 7-DOF | ~1.5 h |
| 7 driveline | 0.25 h |
| 8 acceptance (QSS fine + 7-DOF + tyre box ~7 scenarios × finalists) | ~2 h |
| **Total** | **~12–14 h wall (one night + morning)**, vs ~5 h for MR005 with no closing pass and no gates |

Cost cut: cache scores by `structHash` (`transientGate` already does). Use the coarse bar search inside surrogates
only. Drop SKU sweeps whose cap cannot bind (check stuck = 0 first).

### 3.6 Minimal refactor (in order; each step keeps current results reproducible)
1. **Scorer + context to the library.** `scoring/fsScoreCar.m` replaces `mr003FsDirect` / `mr005Score` / `rigLim` /
   `prep`. ctx goes to `data/`. `kerbStrikeLoads` and `frameFatigueSpectrum` take tracks explicitly (no
   `reports/MR003` reads).
2. **Helpers out of `tests/dev`:** `mr005Frame` → `structure/sizeFrame.m`; `translateCorner`, `setGeo`,
   `withKerbFactors`, `appendCadVariables`, `actuationSets` → one copy each. The app calls the same `sizeFrame` with the
   same rates.
3. **One declarative car spec** (`car/specs/MR006.m`): layout file, variant flags, frame switches
   (`car.chassis.frame.options`), design basis (FAT, life, γMf, kerb), rule set, scorer. This replaces the
   `carMR005 → carMR004 → carMR003` nesting. The exporter writes **every** OPT_* switch; the FE and the macro error on
   a missing switch instead of defaulting.
4. **Persist constraints:** `frameTubes` and `actuationNodes` live in `car.chassis.actuationKeepOut*` so any re-check
   enforces them.
5. **Stage functions with a manifest:** `opt/pipeline/stage{Context,Layout,Corners,Frame,Pick,Setup,Driveline,Accept}.m`
   each return a struct saved to `runs/<car>/<stage>.mat`, plus a manifest (input hashes, git commit, cfg, gate results).
   One driver `runPipeline(spec)` uses `parfeval` for the parallel parts. Retire the PowerShell chains, env vars, file
   renames, in-place overwrites and appends.
6. **Comparator + gates:** lexicographic pick everywhere (fixes B1), packaging rows as constraints (B3), output checks (B5).
7. **Frame synthesis** (§3.3) as `structure/frameGroundStructure.m`, plus a triangulation test in `checkFrameRules`
   (closes B11).
8. Either wire `optimizeEverything` to the new scorer and stage functions or mark it legacy. Today it is a second,
   divergent design path.

### 3.7 What I could not verify / open questions
- Anything inside `.mat` files: brace candidate count, MR005 `kFE0`, final K of the MR004 v2 frame, stage-4 failure
  cause.
- Whether the 7-DOF sign flip is the K-as-balance-trim effect (§2.4) or the bar mismatch. A 2 × 2 run settles it:
  {K 1290, 2241} × {QSS bars, 7-DOF-retuned bars}, ~1.5 h.
- Whether the bars [350 250] are a real optimum or a stalled search (one fine-grid MMM map, ~10 min).
- The T 3.11.5 projection plane (rules query recommended) and whether the team accepts NS tubing for all non-rule
  members.
- Ground-structure runtime and the CAD macro change: both need a prototype before the next sprint is planned around them.

---

# Appendix C. Engineering and compute history

Snapshot: repo at 4 Nov 2026 15:08 UTC (19:08 Dubai). All clock times below are **Dubai local (UTC+4)** unless marked UTC.
Log times are the stamps printed inside the logs (file mtimes were not used). Git times are from `gitlog.txt` (+0400 unless noted).

**Source tags** (every number carries one):

| Tag | File |
|---|---|
| CL | `docs/CHANGELOG.md` |
| GL | `gitlog.txt` (commit hash given) |
| CMa/CMb/CMc/CM5/CM3 | `tests/results/commitmsg_mr004a/b/c.txt`, `commitmsg_mr005.txt`, `commitmsg.txt` (MR003 v3) |
| AG | `AGENTS.md` (last reconstructed 24/25 Oct) |
| RS3 | `reports/MR003/RESUME.md` |
| `<name>.log` | `tests/results/<name>.log` (UTF-16, NULs stripped) |
| `dev:<name>` | header comment of `tests/dev/<name>.m` |
| `R5:<file>`, `R4:`, `R3:`, `R1:` | `reports/MR005/`, `reports/MR004/`, `reports/MR003/`, `reports/MR001/` |
| V1 / V3 | local copies of the project docs `MR003_v1_CAD_Package.md` (`/home/claude/MR003_v1_CAD_Package.md`) and `MR003_v3_CAD_Package.md` (`/home/claude/docs/`) |
| M4 / M4F | `/home/claude/docs/MR004_method.md`, `MR004_frame_method_v2.md` (local drafts) |
| P5 / M5 | `/home/claude/docs/MR005_CAD_Package.md`, `MR005_method.md` (local drafts, design-A state) |
| TX | `/home/claude/transcript_texts.md` (session-transcript extract; **not in the listed sources**, used only for user statements and late-sprint decisions; verify before relying on it) |

**Coverage note:** this chapter was compiled from the repo, logs and local copies of the v1/v3 CAD packages. `MR003_Handoff.md`,
`MR003_Resume.md` and `MR003_Brakes_and_Pedal_Box.md` (claude.ai project) were read separately for the main body of this handoff (§1, §6);
`MR003_v2_CAD_Package.md`, `MR002E_README.md` and `MR002E_Simulation_Guide.md` were not re-read for it.

---

## 0. Scoring bases (read first; never compare numbers across bases)

| Code | Basis | Where it is defined |
|---|---|---|
| **B0** | MR001/MR002 era (25–26 Oct): QSS event **times** on the ledger car, PC37 gearbox, tyre prior, FSAE-style points vs `benchFromCar` | CL 25–26 Oct |
| **B1** | MR003 step 1 early (2 Nov): uncalibrated QSS, points `[none front full]` aero against a MR002E-derived bench, TC/LC on in stage 1 | `mr003_stage1*.log`, CL 2 Nov |
| **B2** | "MR003-v3-era as designed" (3–4 Nov): FS 2027 D 9.1.1 dynamic points (accel + skid + AX + End, **no efficiency**), full aero, MR003 6-course ensemble, Tmin from FSG26 = [3.369 4.678 61.31 64.546] s, QSS lateral limit calibrated to the yaw-moment diagram, ARB pair by `bestArbMMM`, 14,400 rpm limiter, rigid links, **12.5 kg/corner unsprung placeholder, frame mass not strength-checked, K as a ratio on 2302** | `mr003_stage1j.log`, V1, V3 |
| **B3** | MR004 stage 3 (4 Nov): B2 scorer + built-up unsprung model (13.2/14.3 kg) + MR004 frame sized by the member optimiser (prov: car K scaled to 4066; v2: free-free FE K) | `mr004_stage3_prov.log`, `mr004_stage3_v2.log` |
| **B4** | MR005 like-for-like (4 Nov): `mr005Score` = B2 scorer + built-up unsprung with the real tyre (Hoosier 20.0×7.5-13 R35B, 5.44 kg), real spring catalogue, **own frame by the MR005 method** (FS 2027 classes, own kerb strike 25 mm × 1 m at cornering V95, 1100 km lap-spectrum fatigue at plain-joint FAT 45, static 180/1.15, free-free K) | `dev:dev_mr005_bench`, P5, M5 |
| **B5** | 7-DOF transient: accel/skid/AX transient, endurance by the AX ratio, scored against the **QSS-based Tmin** (relative only) | `dev:dev_mr005_realism`, P5 |
| **B6** | Stage 5: FS 2027 **with Efficiency (D 9.4)**, fuel from `scoring/fuelModelSI`, EFmin assumed (no combustion-class FS data) | `dev:dev_mr005_stage5`, `mr005_stage5.log` |

---

## 1. Timeline by car iteration

### Pre-MR001 (28 Sep – 24 Oct) — suite build-up (context only)
- 28 Sep Phase 1 merge (FSAE_Suspension_Sim + FSAE_LTS), v6 hardpoints on 1535/1220/1180 mm (CL, AG §10). Git init 23 Oct `ab75f03` (GL).
- 8–16 Oct ranked lexicographic corner optimizer; last two-corner run `ranked_both4.log`: endurance lap 65.443 → 65.271 s, rear bump steer 6.59° unmet (AG §11).
- 24 Oct design-under-uncertainty: tyre prior (μy 1.50, was 1.75), `designAero` ClA 4.55 / CdA 1.85 / CoP 0.35, rack **1.2 turns = 105.5 mm (decision, TARGET)** (CL 24 Oct). Full suite 312 passed / 1 failed of 314 (`full_20261024b.log`).

### MR001 (25–26 Oct) — from scratch, every input confirmed
- **Goal:** "Discard all previous suspension geometry… start from scratch" — team instruction quoted in CL 25 Oct. Ledger of 162 rows (125 inputs, 37 outputs) (CL; R1:README).
- **Method:** geometry inputs as inputs + generic seed; ledger statuses; PC37 gearbox (primary 76/36 = 2.111; suite's old 1.968 matched no CBR600RR); QSS gearshift losses with held-gear schedule; gaps 1/2/3/6/7 closed (CL 25 Oct).
- **Results (B0):** wheelbase 1.550, tracks 1.250/1.210 (R1:README). Seed → MR001 (seed setup): skid 4.830 → 4.766, AX 68.64 → 67.90, End lap 71.71 → 70.91 s (CL). Setup run 4: springs 43.8/43.8 N/mm, ARB 691/214, camber −3.0/−1.6°, bias 0.672 → skid 4.659, AX 66.56, End lap 69.48 s (+38.6 pts) (CL 26 Oct).
- **Decisions:** engine 2006 CBR600RR **confirmed by team** (CL); runs 2/3 setup rejected by the transient gate (derived); run 4 accepted after `stabilityWorse` learned its bisection step (derived) (CL 25–26 Oct).

### MR002 (26 Oct) — MR001 re-solved on frame-driven pickup boxes
- **Method:** per-point pickup boxes on hoops / brace post (`carMR002`), packaging checks (arm-to-tube ≥ 15 mm, half-shaft) (CL 26 Oct).
- **Results (B0), run 3:** skid 4.653 / AX 66.49 / End lap 69.40 s vs MR001 4.659 / 66.57 / 69.48; RC 47/42 mm; Ackermann −41 % open; rear legs straddle the half-shaft by ±60 mm (reports/MR002/README.md).
- **Decisions:** front lower-rear leg moved up the hoop leg after run 1 cost caster (−4.3°) — derived (MR002 README).

### MR002E (rev C/D, 2 Nov morning; commit `2ac68e0` 15:53) — the CAD-validated reference car
- **Method:** leaned main hoop, tab allowance 8..25 mm, rear re-solved (reports/MR002_revD/MR002E_hardpoints.txt); CAD-informed mass table 313.8 kg, front 38.6 %, h_cg 317.7 mm (`mr002_revD_mass_b.log`).
- **Results:** accepted car times [3.7325 4.7762 67.846 70.923] s (`mr002_revD_final_ksweep.log`); worst arm-to-tube clearance 20.8 mm (`mr002_tab_check.log`); pickup-loaded FE K 1214 vs the 2302 hoop-node idealisation; rear toe-link 3.02 kN/kN (CL 2 Nov). MR002E failed T.1.1 by 41 mm (RS3).
- On B2 it is the reference: **354.79** [34.13 50.49 73.69 196.5], times [3.803 4.6695 65.203 68.645] (`mr003_stage1j.log`).

### MR003 step 1 (2 Nov, 16:18 – 23:40) — frame stations + CoM (B1)
- **Method:** new `chassis/`, `checkFrameRules` SES layer, `frameTorsionFE`, aero configs none/front/full, LHS quadratic surface (CL 2 Nov; GL `d5d7e18` 17:19).
- **Results:** surface R² hold-out 0.977/0.9997/0.985 (CL). Stage 1b (MR003_REF Percy, L 1550): +4.8/+3.3/+9.6 pts vs MR002E (CL). Stage 1c layout saved 22:53: FH X 110.2, MH 1075.2, lean 9.99°, direct [462.09 459.06 504.37] (`mr003_stage1c.log`).
- **Status:** all superseded — RS3 3 Nov: "QSS-only: SUPERSEDED"; early stage1/1b used TC 0.97, 15,300 rpm, hand bounds "Do not use them" (RS3).

### MR003 re-target + v1 (3 Nov 01:41 – 19:50) — calibrated model, FS Alpe Adria scoring
- **Trigger:** QSS ~1.65–1.70 g vs MMM 1.56–1.63 g and opposite front-weight lever; **user chose: calibrate, then re-solve** (RS3, 3 Nov 01:45).
- **Method:** `ayCalibration` (GL `b4ccca7` 01:41); ARB as surrogate inputs failed (stage 1f R² 0.32/0.36/0.74) → ARB solved inside each sample (GL `eb38c24`); GP surrogate (GL `7036aff`); 11:39 re-target to FS 2027 D 9.1.1, full aero, event-time surrogate (GL `4dd8fe8`); 11:58 Tmin from FSG26 (GL `b227c46`); single calibration speed 15.8 m/s (GL `f08bd89`); one fixed bar pair (GL `4d1efab`).
- **Results (B2):** stage 1j2 lean 8°: 355.19 vs MR002E 354.79; no aero 307.06 vs 307.23 (`mr003_stage1j2.log`). v1 pick front "car" + rear "generic" **355.21**, stations FH X 101.1, MH base 1146.3 at 8°, L 1550, front 40.3 %, CG 308 mm, 315.6 kg, K 2254 (ratio on 2302), tabs 14–25 mm, rear toe-link 2.83 N/N (V1). Verdict in V1: **ties MR002E**; stage 1k own-bar best front 0.373 (+2.06 pts) (`mr003_stage1k.log`).
- **Decisions:** FS Alpe Adria objective, full aero, FSG26 Tmin — **user, 3 Nov** (V1; `dev:dev_mr003_stage1i`, `dev:dev_mr003_stage1j`); lean **8° user** (GL `46bcd10` 17:33; lean-0.5° result kept only as a file); tab 14..25 derived from 5/16" rod ends (GL `ef4dc9c`).

### MR003 v2 / v2b / v2c (3 Nov 22:42 – 4 Nov 02:33)
- **Method:** ISO 13920 class B build tolerances on every rule row, tabs 16..23 (GL `50a1e93`); stage 1l stations FH X 174.2, MH 1164.7, L 1550, direct 355.43 (`mr003_stage1l.log`); load-first pick **within 0.5 % of best, lowest toe-link — user 3 Nov** (GL `9583c9e`); weldability report (GL `db6ac86`); v2b bracket-reach Z bands, actuation-only re-solve (GL `e74b3cd`); v2c Z bands as offsets from the sloped FBHS (GL `123efd6`).
- **Results (B2):** v2 pick front generic + rear generic 354.38 (best combo 355.16) (`mr003_stage3.log`); v2b and v2c 354.63 (`mr003_stage3_v2b.log`, `mr003_stage3_f.log`).

### MR003 v3 (4 Nov 04:45 – 08:27) — pedal box in, front re-solved
- **Method:** team pedal box (pedal ratio 188/43 = 4.37, 0.75 in MCs) (GL `745568e`); bulkhead −379.7 → −527.3 mm (`mr003_s2c.log`); fixed-wishbone rack raise gave 3.83° bump steer → **user chose a front-corner re-solve, rear untouched** (CM3); oversized envelopes (**user**, `dev:dev_mr003_envelopes`).
- **Results (B2):** pick front generic + rear generic **353.40** (−1.2 vs v2c); front bump steer 0.734° RMS, RC 77.0 mm; 50/50 frame rows pass; tabs 16.0–23.0 mm; fuel needs a shaped tank (33.1 L free) (V3; `mr003_stage3_v3full.log`).
- **Status:** chain G2 (compliance, CoP, 7-DOF, stage 4/5) **stopped** (> 2 h on the MATLAB transient) — superseded by MR004 (V3). V3 itself says 353.4 is "not comparable" with MR004.

### MR004 (4 Nov 05:39 – ~13:00) — bump steer first, frame optimiser, review fixes
- **Method:** seeded from MR003 v3 stations; front bump steer ranked first and held (strict 0.02° / "bs08" 0.08°); rear rocker under the rear upper rail + rear damper bridge; FLFAI on its post; MM-5 tab window 17.1..23; built-up unsprung 13.2/14.3 kg (was 12.5 kg / 0.20 kg·m²); beam-FE member optimiser, brace synthesis, ≤ 6 sizes (M4; CMa; CMb). Review fixes 12:15 (CMc; M4F): unsprung inertia subtracted (pickup loads were ~17 % high), chain statics, engine CG node, pivot split, kerb strike from the 36-state transient, lap-spectrum fatigue (EN 1993-1-9, 1100 km), free-free K (old test +27–37 %), transmission angle ≥ 40° (first rockers 6.5–35°), 15 mm frame-tube clearance; pedal tray floor laterals (`dev:dev_mr004_tray_layout`).
- **Results (B3):** provisional 09:29: geometry 349.08 → with frame **334.59** (44.01 kg imperial, car K 4066, 331.1 kg) (`mr004_stage3_prov.log`). v2 12:53 (trayC): front_car_trayC + rear_genericC geometry 348.52 → **340.24** with its frame (40.66 kg, 9 stuck), picked frame-in-the-loop (`mr004_stage3_v2.log`; R4:MR004_frame_pick.csv). Front RC 119.3 mm, bump steer 0.088°, trail 47.5 mm, Ackermann 96.3 %; rear bump steer 0.020°, RC 49.0 mm (R4:MR004_corner_metrics.csv). QSS AX 65.410 s vs 7-DOF 72.120 s (+10.26 %) (`mr004_bumpsteer_ab.log`).
- **Decisions:** design life **1100 km = one season, team decision** (CMc; M4F); kerb 25 mm × 1 m at cornering V95 → 3.3 g F / 2.9 g R (derived, M4F); exchange rates by finite difference (derived; 0.85 pt/kg surrogate under-priced mass, M4F).

### MR005 (4 Nov 13:35 – ~19:00) — final pre-CAD sprint, FS 2027 only
- **Goal (user, 4 Nov):** last optimisation sprint; at least tie the best earlier car; minimise tube sizes; FS rules only; use the spec sheets; 6 h cap from 09:35 UTC (TX).
- **Method:** spec-sheet audit (DBB2.25 springs 250–750 lb/in; TTX25 anchors 715/614 N; real tyre; rotor 0.872 R_o); FS 2027 rule layer + `fast` mode (0.165 vs 1.4 s/call); stage 1 GP over 300–345 kg / 1500–5000 N·m/deg, wheelbase free from 3 seeds, ranked on the direct sim; stage 2 with all packaging inside the solve; stage 3 frame-in-the-loop per combo; SKU sweep; like-for-like bench; 7-DOF realism; stage 5 driveline (CL 4 Nov; M5).
- **Results:** stations L **1595.3**, FH X 361.4, MH base 1264.7 at 8°, post 1754.8, bulkhead −427.3; 349.12 direct vs 346.45 for MR003 v3 stations (`mr005_stage1pick.log`, `mr005_stage1ref.log`). Pick front_car + rear_car: 346.94 geometry → **336.12** with the metric 5-size frame (40.81 kg, K 1290, 12 stuck), 328.1 kg car (R5:MR005_summary.json). Benchmark tie with MR004 (337.43) within ±1.5 pts (CL; P5).
- **Decisions:** tube-size rule "fewest sizes within 0.25 pts" (**user** "minimize number of tube sizes", `dev:dev_mr005_stage3c`); metric 5 sizes chosen (derived, `mr005_stage3c.log`); 25 mm pedal clearance kept (derived: heel row fails at 0, `mr005_stage1pick.log`); final drive 13/52 kept because 13/54 fails chain wrap (derived, TX; `mr005_stage5.log`).
- **Late sprint (after 17:46 commit `10969d3`; partly uncommitted per TX):** MR005-B (**user**) rejected (bump steer 0.63–0.68°) (TX; `mr005_frontB*.log`); trail fix (**user**) 57 → 20 mm by 37 mm rearward ball-joint shift (P5); gusseted FAT 71 basis (**user** "cut weight", `dev:dev_mr005_final`); "Relax all the knobs" → relaxed basis FAT 71 + 550 km + γMf 1.0 + 15 mm kerb (**user/team**, TX); **final car decided = MR005 front + MR004 rear** (TX); node-constrained actuation (**user**) then killed by the assistant in favour of a pickup-first ground structure (TX; `tests/results/kill_nodes.ps1`). The final chain did not complete in the snapshot (see §2).

---

## 2. Compute log (significant runs; trivial ones grouped)

Status: **U** = result used downstream, **S** = superseded, **K** = killed/aborted/failed, **I** = information/diagnostic only.

### Earlier eras (summary rows)

| Log(s) | Start → end | Duration | Purpose | Headline | St |
|---|---|---|---|---|---|
| `ranked_both.log` … `ranked_both4.log` | 14–16 Oct (not printed) | 1944 / 147406 / 1288 / 1852 s (printed) | two-corner ranked optimizer on v6 | End lap 65.443 → 65.271 s (run 4); run 3 got worse (67.399) | S |
| `full_20261024b.log` | 24 Oct | — | full test suite | 312 passed, 1 failed (MEX) | I |
| `mr001_design2/3.log`, `mr001_setup4.log` | 25 Oct (setup4 printed 23:57) | 7409 / 6444 / 4427 s setup stages | MR001 geometry + setup | runs 2/3 setup rejected (J −41.58 / −40.65); run 4 J −38.58, accepted after the gate fix (CL) | U (run 4) |
| `mr002_design/2/3.log` | 26 Oct | front 1469 / 1023 s, rear 185 s | MR002 runs 1–3 | run 1 caster −4.28°; run 2 caster 3.06°; run 3 rear bump steer 0.0002° | U (run 3) |
| `mr002_revC_laptime`, `mr002_revD_*`, `mr002_tab_*` | 2 Nov morning (no stamps) | front 1869 s, rear 932 s (final) | MR002E rev C/D | rev D first pass +7.3 % AX (`mr002_revD_laptime.log`); final car [3.7325 4.7762 67.846 70.923] s | U |

### MR003 (2–4 Nov)

| Log | Start → end | Dur | Stage | Headline | St |
|---|---|---|---|---|---|
| `mr003_stage1.log` | 2 Nov 16:18:50 → 16:54:52 | 36 min | step-1 surface + layouts (B1) | R² hold-out [0.977 0.9997 0.985]; MR002E [455.96 454.28 494.05] | S |
| `mr003_stage1b.log` | 16:30:42 → 16:57:16 | 27 min | MR003_REF Percy layouts | A_free [460.79 457.6 503.6]; FE K 1186, tubes 29.7 kg | S |
| `mr003_stage1c.log` | 22:43:12 → 23:09:02 | 26 min | final-input layout | layout saved 22:53:16, direct [462.09 459.06 504.37] | S |
| `mr003_stage1d/1e.log`, `mr003_lean80/90.log` | end 23:25–23:41 | — | sensitivity, clearance rows, lean scans | lean 9 direct mean 475.21; lean 8/9 mean 475.06/475.15 | S |
| `mr003_ff7dof_1..4`, `arb_MR002E/MR003`, `7dofsplit`, `diag_*`, `margin_*`, `mmmff`, `arbprobe` | 3 Nov ~00:30 – 02:40 (ff7dof done 01:02–01:21) | — | QSS-vs-7DOF front-weight diagnostics | 7-DOF best 71.062 s at FF 0.380 vs 72.626 at 0.470 while QSS prefers more front (`mr003_ff7dof_1.log`); arbprobe failed to save its .mat | I (led to calibration) |
| `mr003_stage1f.log` | 3 Nov 01:36:14 → 02:25:00 | 49 min | calibrated surface, ARB as inputs | R² hold-out [0.32 0.36 0.74] — failed validation | S |
| `mr003_stage1h_rev1.log` | 02:42:04 → 05:13:34 | 2 h 31 min | ARB inside each sample | R² hold-out [0.45 0.19 0.64] | S |
| `mr003_stage1h.log` | 05:40:57 → 08:32:13 | 2 h 51 min | rev 2 of 1h | R² hold-out [0.32 0.75 0.62]; GP after trimming frontFrac ≥ 0.36: [0.963 0.922 0.980] (`mr003_stage1g.log`) | S |
| `mr003_stage1g_crash1.log` / `mr003_stage1g.log` | 09:06:02 crash / 10:38:53 start | — | layout on 1h surface | crash in `gpSurface` predict; second run overtaken by the 11:39 re-target | K / S |
| `mr003_stage1j_try1.log` | 13:03:21 | — | FS27 scoring, first Tmin | MR002E 327.97; event-time GP hold-out R² [0.9999 0.28 −0.31 −0.03] | S |
| `mr003_stage1i.log` | 14:39:14 → 14:51:14 | 12 min | event-time GP (B2) | GP R² hold-out [0.9969 0.8478 0.8432 0.8482 0.8842] | U |
| `mr003_stage1j.log` / `_free` | 14:51:38 | — | layout, free lean | MR002E **354.79**; free lean 9.96°, predicted 356.53 | U (ref) |
| `mr003_stage1j2_lean05.log` | 16:50:23 → 17:20:06 | 30 min | lean by rule margin | lean 0.5°: 355.39 | S (user chose 8°) |
| `mr003_stage1j2.log` | 17:33:31 → 18:01:51 | 28 min | lean 8° (user) | 355.19 vs 354.79; no aero 307.06 vs 307.23 | U (v1) |
| `mr003_stage1k.log` | 18:02:33 → 18:11:00 | 8.5 min | own-bar front-fraction check | best front 0.373, +2.06 pts vs pick 0.403 | I |
| `mr003_stage1l.log` | 22:43:00 → 23:07:28 | 24.5 min | build-tolerance stations | FH 174.2, MH 1164.7, 355.43 | U (v2/v3) |
| `mr003_s2_{front,rear}_{car,generic}.log` | 23:08:53 → 23:22:51 … 23:55:49 | 835–2813 s | chain E corner solves | front bump 0.0092–0.0098°, RC 42–45 mm; rear bump 0.0023–0.0028° | U (v2) |
| `mr003_stage3.log` | 23:57:16 → 00:32:57 (export) | 36 min | v2 pick + export + bench | pick FG+RG 354.38 (best 355.16); FC+RG 331.99 | S |
| `mr003_s2b_act.log` / `mr003_stage3_v2b.log` | done 01:06:43 / 01:10:12 → 01:20:35 | 10 min | v2b actuation re-solve + forced-pick export | 354.63 | S |
| `mr003_s2b_act2.log` / `mr003_stage3_v2c.log` / `mr003_stage3_f.log` | done 01:40:37 / 01:41:39 (1 line) / 02:26:47 → 02:33:43 | 7 min | v2c | v2c log aborted after its start line; rerun (`_f`) 354.63 | K / S |
| `mr003_stage1m.log` | — | — | pedal re-apply | launch failed ("not recognized as an internal or external command") | K |
| `mr003_s2c.log` | internal [05:06:19]–[05:24:01] | — | fixed-wishbone rack raise | bump steer 3.8317° at stage 3 | K (user → re-solve) |
| `mr003_s2_front_{generic,car}_v3.log` | 05:37:36 → 07:09:47 / 05:37:39 → 07:31:26 | 5529 / 6825 s | v3 front re-solve | bump steer 0.734 / 0.733°, RC 77.0 mm | U (v3) |
| `mr003_stage3_v3.log`, `mr003_stage3_v3full.log` | 07:32:30 → 08:00:01; 08:03:20 → 08:27:01 | 27.5 / 24 min | v3 pick, export, bench | **353.40**; FC+RG outlier 243.73; MR003 geom on MR002E layout 350.19 | U (v3 export) |
| `mr003_envelopes.log` / `mr003_outlier.log` | done 08:02:15 / 11:49:49 | — | envelopes / outlier re-score | 33.1 L free; outlier 243.73 reproduced (skid 5.1476 s, ARB 350/375) | I |

### MR004 (4 Nov)

| Log | Start → end | Dur | Stage | Headline | St |
|---|---|---|---|---|---|
| `mr004_unsprung_probe.log` | done 07:08:35 | — | unsprung model + 36-state | FL 13.17 / RL 14.31 kg, spin 0.339/0.340; car 315.0 → 320.0 kg; step-steer rSS 27.55 → 29.33 deg/s | U |
| `mr004_members_probe.log`, `_probe2.log` | done 07:11:04 / 07:50:54 | — | optimiser on MR003 frame | baseline K 986, 31.78 kg → imperial 43.23 kg; probe2 41.34 → 38.89 kg with braces | I |
| `mr004_s2_front_{car,generic}.log` | 07:57:49 → 09:36:15 / 09:28:00 | 5904 / 5409 s | strict front (0.02°) | bump 0.0205/0.0208°, RC 123.2 mm, Ackermann 94.5 % | S (by tray) |
| `mr004_frame_dryrun.log`, `_dryrun3`, `_bg_batch1/2`, `_dryrun5` | done 08:06:14, 08:23:34, 08:27:55/08:36:56, 09:52:05 | — | frame-chain dry runs | 51.21 kg (−13.58) → 42.39 (−7.01) → 48.60 (−11.58) → 41.30 (−6.13, 5 sizes) → 42.51 (−6.81) | I |
| `mr004_bg_batch1/2.log` (transient) | done 08:29:14 / 08:38:00 | — | 36-state vs 28-state | stiff-tyre DOF = rigid within 0.0 % rSS | I |
| `mr004_s2_front_{car,generic}_heel.log` | 08:19:42 → last [08:35:57] | — | FLFAI behind pedal box | stage 1 bump steer 0.737 / 6.345° | K |
| `mr004_s2_front_{car,generic}_bs08.log` | 08:42:43 → 10:35:25 / 10:30:29 | 6759 / 6464 s | bump steer held 0.08° | bump 0.091/0.082°, RC 115.9/116.7 mm | S |
| `mr004_regression.log`, `mr004_mex.log`, `mr004_mex2.log` | done 09:02:36, 09:09:15, 12:14:00 | — | regression / MEX rebuild | transient 12 passed, 1 failed (MEX vs MATLAB errors) | I |
| `mr004_stage3_prov.log` | 09:29:19 → 09:56:30 | 27 min | provisional stage 3 | geometry 349.08 → frame 334.59; 44.01 kg, car K 4066; MR003 sizes: 41 members over allowable | S |
| `mr004_s2_rear_{car,generic}.log` | 09:45:15 → 10:21:46 / 10:23:20 | 2188 / 2283 s | rear on tubes | bump 0.0054/0.0202°, RC 62.6/49.0 mm | U |
| `mr004_floorlat.log` | done 09:57:52 | — | floor-lateral test | 40.12 kg tubes, car K 3087 | U (tray) |
| `mr004_s2_front_{generic,car}_tray.log` | 10:04:09 → 11:41:30 / 10:25:18 → 12:06:55 | 5836 / 6095 s | pedal-tray front | bump 0.085/0.088°, RC 119.4/119.3 mm | U |
| `mr004_stage3_v1.log` | 10:36:42 (no end) | — | stage 3 v1 | pick FC+RG 348.81 (best 349.47); log stops in brace synthesis | S |
| `mr004_frame_dryrun2.log` | done 11:34:00 | — | reviewed pipeline | kerb 50 mm @ 22.4 m/s → factor 5.65/4.36, 50.33 kg, 23 stuck | S (kerb redefined) |
| `mr004_kerb_grid.log` | done 11:35:39 | — | kerb factor grid | 25 mm @ 18.5 m/s: F 3.27 / R 2.88 | U |
| `mr004_s2b_nodes_{front,rear}.log` | 12:08:27 → [12:48:13] / 12:08:28 → 12:27:04 | 1616+732 s / 399+671 s | clearance/node re-solve | front first pass infeasible (90.9), second feasible | U (trayC/C) |
| `mr004_stage3_v2.log` | 12:53:27 (no DONE) | — | final stage 3 | 348.52 → **340.24** (40.66 kg) picked; log ends at FE K 700 line | U (pick) |
| `mr004_bumpsteer_ab.log` | — | — | A/B bump-steer value | A: QSS 348.42, AX 65.410 vs 7-DOF 72.120 s; B never logged | K/I |

### MR005 (4 Nov; chains `chain_mr005_a/b/c/final`)

| Log | Start → end | Dur | Stage | Headline | St |
|---|---|---|---|---|---|
| `mr005_stage1i.log` | 13:41:23 → 14:05:12 | 24 min | GP surface (MR005 box) | GP R² hold-out [0.9997 0.7641 0.755 0.7807 0.7814] | U |
| `mr005_bench_MR003.log` | 14:07:55 → 14:53:03 | 45 min | LfL bench | 353.40 / 340.94 / **332.66** (42.64 kg, K 1202) | U |
| `mr005_bench_MR004.log` | 14:08:10 → 15:04:50 | 57 min | LfL bench | 346.30 / 345.76 / **337.43** (40.94 kg, K 1288) | U |
| `mr005_stage1ref.log` | 14:19:07 → 14:26:13 | 7 min | MR003 v3 stations under FS27 | 346.45, 0 rows fail | U (ref) |
| `mr005_bench_MR002E.log` | 14:31:01 → 15:16:22 | 45 min | LfL bench | 354.79 / 207.90 / 207.55 — scorer collapse | I (invalid) |
| `mr005_stage1_L1530/L1585/L1650.log` | 14:39:47–49 → 14:54:00–23 | ~14.5 min | wheelbase seeds | 347.34 (L 1568.3) / 347.85 infeasible / 349.12 (L 1595.3) | U (L1650) |
| `mr005_stage1pick.log` | done 14:56:16 | — | direct ranking + pedal tray | pick L 1595.3, 349.12; surrogate had ranked L1530 first (358.8) | U |
| `mr005_s2_rear_{generic,car}.log` | 14:58:52 → 15:38:38 / 14:58:37 → 15:40:14 | 2382 / 2489 s | rear solves | bump 0.0205/0.0201°, RC 53.4 mm, transmission ≥ 40.1° | U |
| `mr005_ctx.log` | 15:06:10 → 15:36:48 | 31 min | frame context | 1.208 pt/kg, 0.1087 pt/100 N·m/deg (base 348.45); seed frame 42.23 kg → 338.09 | U |
| `mr005_realism_MR004/MR002E/MR003.log` | 15:06:19 → 15:28:04; 15:17:30 → 15:37:59; 15:42:18 → 15:58:51 | 16–22 min | 7-DOF | 217.87 / 216.59 / 214.82 | U |
| `mr005_diag.log` | done 15:39:34 | — | MR002E collapse | ayScale 0.808 at 15.76 m/s; bars 438/250 → 210.18 | I |
| `mr005_s2_front_{generic,car}.log` | 14:58:39 → 16:45:25 / 14:58:40 → 16:51:53 | 6401 / 6788 s | front solves | both converge: bump ~0.085–0.091°, RC 168–169 mm, trail 57 mm, Ackermann −14 % | U |
| `mr005_stage3a.log` | 16:52:35 → 17:15:59 | 23 min | frame-in-loop pick | FC+RC 346.94 → 337.58 (40.84 kg imperial, 12 stuck) | U |
| `mr005_sku_sweep.log` | 17:17:00 → 17:33:44 | 17 min | tube-size sweep | imperial stays 7 sizes (−8.39); metric 5 sizes (−8.46) | U |
| `mr005_variantB.log` | 17:34:42 (2 lines) | — | MR005-B lock check | outer lock 24.71° vs need 22.41° | K (TX) |
| `mr005_fatsens.log` | done 17:35:30 | — | joint-class sensitivity | FAT 71: 37.27 kg, 6 stuck; FAT 90: 37.14 kg, 5 stuck | I |
| `mr005_stage3c.log` | 17:35:12 → 17:40:54 | 6 min | SKU pick + package | metric 5 sizes, 40.81 kg → **336.12** | U (design A) |
| `mr005_stage5.log` | 17:41:52 → 17:56:52 | 15 min | gearing + endurance map (B6) | 13/52 387.28; 13/54 387.37 fails chain wrap; 10,500 rpm 400.44 | U (map) |
| `mr005_realism_MR005/MR005nf.log` | 17:41:53 → 18:00:18 / 17:44:02 → 18:01:47 | 18 min | 7-DOF | 216.99 (with frame) / 201.23 (no frame) | U |
| `mr005_trail.log` | 17:48:20 → last [18:02:02] | — | trail-fix re-solve | stage 1 bump steer 0.082° | K (TX) |
| `mr005_frontB0/B27.log` | 18:10:27/28 → last [18:25:48]/[18:25:09] | — | MR005-B fronts | bump steer 0.6815 / 0.6288° | K (rejected, TX) |
| `mr005_rear4.log` | 18:10:33 → 18:28:13 | 18 min | MR004 rear on MR005 | QSS 339.88, 7-DOF 218.24 (A: 336.12 / 216.99) | U (final rear, TX) |
| `mr005_designbasis.log` | 18:11:54 → 18:36:36 | 25 min | relaxed-basis sensitivity | 38.35 → 37.58 kg (all relaxed), 6 stuck | I |
| `mr005_stage4_setup.log` | — (0 lines); `chain_mr005_b.log` "4 done 18:23:53" | — | per-event setup | no output in the snapshot; TX: killed, re-run after CAD | K |
| `mr005_nodes_front/rear.log` | 18:30:24 → last [18:44:19]/[18:44:11] | — | node-constrained actuation | rear motion ratio −1.1091, error 1.9959 | K (`kill_nodes.ps1`) |
| `chain_mr005_final.log` | 18:30:31 (start only) | — | final export → sweep → 3c → realism | never passed its first wait | K (`kill_nodes.ps1`) |

Chains: `chain_mr005_a` 14:43:40 → ctx launched 15:04:55; `chain_mr005_b` 14:44:48 → "CHAIN B DONE" 18:23:53; `chain_mr005_c` 14:44:55 → 15:16:29.
Logs that exist as scripts but have **no log in the snapshot:** `dev_mr005_final`, `dev_mr005_lfl45` (the planned FAT 45 like-for-like row of the final car).

---

## 3. Benchmark history (FS points; basis in the column header)

### 3.1 B2 — MR003-v3-era "as designed" (FS 2027 dynamic, full aero, FSG26 Tmin, placeholder unsprung, frame unchecked)

| Car | Points | Times [acc skid AX EndLap] s | Source |
|---|---|---|---|
| MR001 geometry (CAD mass) | 354.09 | [3.803 4.6729 65.231 68.672] | `mr003_stage3_v3full.log` |
| MR002 geometry (CAD mass) | 354.47 | [3.803 4.6709 65.216 68.658] | same |
| MR002E | **354.79** [34.13 50.49 73.69 196.5] | [3.803 4.6695 65.203 68.645] | `mr003_stage1j.log` |
| MR003 v1 (pick FC+RG) | 355.21 | — | V1 |
| MR003 v1 layout, seed geometry, lean 8° | 355.19 (no aero 307.06 vs MR002E 307.23) | [3.8242 4.6622 65.18 68.602] | `mr003_stage1j2.log` |
| MR003 v2 (load-first pick) | 354.38 | [3.8217 4.6657 65.216 68.64] | `mr003_stage3.log` |
| MR003 v2b / v2c | 354.63 | [3.8217 4.6648 65.206 68.628] | `mr003_stage3_f.log` |
| MR003 v3 | **353.40** | [3.8217 4.6695 65.253 68.683] | `mr003_stage3_v3full.log` |
| MR003 v3 geometry on MR002E layout | 350.19 | [3.803 4.6881 65.384 68.843] | same |
| MR004 as designed (re-scored by `mr005Score`) | 346.30 (321.6 kg) | QSS [3.871 4.679 65.486] (realism log) | `mr005_bench_MR004.log`, `mr005_realism_MR004.log` |

### 3.2 B3 — MR004 stage 3 (built-up unsprung 13.2/14.3 kg + MR004 frame)

| Run | Geometry only | With its frame | Frame | Source |
|---|---|---|---|---|
| provisional (FG+RG) | 349.08 | 334.59 | 44.01 kg imperial, car K 4066 (scaled), 331.1 kg car | `mr004_stage3_prov.log` |
| v1 (FC+RG) | 348.81 (best 349.47) | — (log incomplete) | — | `mr004_stage3_v1.log` |
| v2 FC_trayC + RG_C (**pick**) | 348.52 | **340.24** | 40.66 kg, 9 stuck | `mr004_stage3_v2.log` |
| v2 FC_trayC + RC_C | 349.08 | 339.16 | 41.56 kg, 8 stuck | same |

### 3.3 B4 — MR005 like-for-like (same scorer, real-tyre unsprung, own frame by the MR005 method)

| Car | As designed (B2-type) | + unsprung model, real tyre | **Like-for-like** | Frame | Car mass | Source |
|---|---|---|---|---|---|---|
| MR002E | 354.79 | 207.90 ‡ | 207.55 ‡ | 38.20 kg, K 1547 | 327.4 kg | `mr005_bench_MR002E.log`; R5:MR005_benchmark.csv |
| MR003 v3 | 353.40 | 340.94 | **332.66** | 42.64 kg, K 1202, 12 stuck | 331.6 kg | `mr005_bench_MR003.log` |
| MR004 | 346.30 | 345.76 | **337.43** | 40.94 kg, K 1288, 9 stuck | 328.8 kg | `mr005_bench_MR004.log` |
| MR005 (design A) | — | 346.94 (geometry, no frame) | **336.12** [31.5 48.03 69.62 187.0] | 40.81 kg metric 5 sizes, K 1290 | 328.1 kg | R5:MR005_summary.json; `mr005_stage3a.log` |
| MR005 A, imperial 7-size frame | — | — | 337.58 | 40.84 kg, K 1391 | — | R5:MR005_frame_pick.csv |
| MR005 front + MR004 rear (final decision, TX) | — | — | 339.88 (on A's frame, not re-sized) | A's frame | — | `mr005_rear4.log` |

MR005 times on B4: [3.885 4.712 65.873 69.437] s (R5:MR005_summary.json). Scorer resolution ±1.5 pts from the bar search (P5; TX), so MR005 ≈ MR004.
‡ Invalid ranking: ayScale 0.808 (stability-bound trimmed limit) clamps MR002E's QSS — skid 5.328 s (`mr005_diag.log`; P5).
Other B4-type station references (seed geometry, no frame): MR003 v3 stations 346.45; MR005 seeds 347.34 / 347.85 (infeasible) / 349.12 (`mr005_stage1ref.log`, `mr005_stage1pick.log`).

### 3.4 B5 — 7-DOF transient (relative only)

| Car (as in the realism run) | QSS pts | 7-DOF pts | 7-DOF times [acc skid AX End] s | AX QSS → 7-DOF | Source |
|---|---|---|---|---|---|
| MR002E + unsprung | 207.90 | 216.59 | [3.944 5.028 72.076 76.211] | 72.028 → 72.076 | `mr005_realism_MR002E.log` |
| MR003 v3 + unsprung | 340.94 | 214.82 | [3.958 5.004 72.448 76.317] | 65.701 → 72.448 | `mr005_realism_MR003.log` |
| MR004 as designed | 346.30 | 217.87 | [3.958 5.014 72.192 76.039] | 65.486 → 72.192 | `mr005_realism_MR004.log` |
| MR005 A with frame | 336.12 | 216.99 | [3.966 5.056 72.06 75.958] | 65.873 → 72.060 | `mr005_realism_MR005.log` |
| MR005 A no frame ("nf") | 346.94 | 201.23 | [3.942 5.15 73.02 76.938] | 65.446 → 73.020 | `mr005_realism_MR005nf.log` |
| MR005 front + MR004 rear | 339.88 | 218.24 | [3.966 5.05 71.988 75.883] | 65.714 → 71.988 | `mr005_rear4.log` |

Earlier 7-DOF (3 Nov, ARB 691/214, autocross only): MR002E/MR002E 71.910 s vs MR003/MR003 72.706 s (`mr003_7dofsplit.log`).

### 3.5 B6 — FS 2027 with Efficiency (stage 5)

| Case | Points [acc skid AX End Eff] | Fuel | Source |
|---|---|---|---|
| MR002E | 411.42 [34.13 50.49 73.69 196.5 56.63] | 3.034 kg | `mr005_stage5.log` |
| MR005 baseline 13/52 | 387.28 [31.5 48.03 69.62 187 51.16] | 3.078 kg | same; R5:MR005_gearing_scan.csv |
| MR005 13/54 (fails chain wrap 118.01° < 120°) | 387.37 | 3.082 kg | same |
| MR005 13/54 + endurance limit 10,500 rpm | 400.44 | 2.583 kg | same; R5:MR005_endurance_map_scan.csv |

### 3.6 B0/B1 (early; superseded)
- B0: MR001 run 4 skid 4.659 / AX 66.56 / End lap 69.48 s; MR002 run 3 4.653 / 66.49 / 69.40 s (R1:README; reports/MR002/README.md).
- B1: MR002E [455.96 454.28 494.05]; MR003 stage 1c [462.09 459.06 504.37] (none/front/full) (`mr003_stage1.log`, `mr003_stage1c.log`).

---

## 4. Standing user rules and decisions (with dates)

| Date | Rule / decision | Who | Source |
|---|---|---|---|
| 23 Oct | Priority order: clean/document, finish pending, then complete features | team | AG §1 |
| 24 Oct | Rack 1.2 turns lock-to-lock (105.5 mm), tag TARGET; basis FSAE practice, Smith ch. 3, 9 m hairpin | decision (decider not named) | CL 24 Oct; AG §12 |
| 25 Oct | MR001: discard all earlier geometry, confirm every input | team/user (quoted) | CL 25 Oct |
| 25 Oct | Engine = 2006 CBR600RR (confirmed); PC37 ratios as candidates | team / research | CL; R1:README |
| 25 Oct | Understeer band K ∈ [0.5, 1.5] deg/g for setup | team band | CL Gap 1 |
| by 2 Nov | **No hand / arbitrary numbers**: every limit sourced | user | RS3 ("user rule: no hand numbers"); TX ("No arbitrary numbers") |
| standing | "Design/Optimize" = derive from the SimSuite or textbooks; longest levers first; teach while doing | user | TX; project instructions |
| 2 Nov | Limiter 14,400 rpm (end of dyno data, redline 15,300); TC/LC utilisation 1.0 in design runs | derived | CL 2 Nov; RS3 |
| 2 Nov | 15 mm arm/actuation-to-tube clearance (MR002 CAD iteration) | derived | RS3 |
| 3 Nov 01:45 | QSS vs MMM disagreement: calibrate, then re-solve | user | RS3 |
| 3 Nov | TTX25 stays 200 / 57 / 143 | user | RS3 |
| 3 Nov | Objective **FS Alpe Adria, FS 2027 D 9.1.1**; frame legal under FSAE ∩ FS (USIS band) | user (objective) / derived (intersection) | V1; GL `4dd8fe8` |
| 3 Nov | **Full aero** (no-aero only as robustness); before: mean over none/front/full | user | `dev:dev_mr003_stage1i`; V1 |
| 3 Nov 11:58 | **Tmin from FSG26**: accel 3.369, skid 4.678; AX/End via mean sim-to-winner ratio 1.064 (replaced "0.8 × MR002E" of 11:39) | user | GL `b227c46`; V1; `mr003_stage1j.log` |
| 3 Nov | Tie = < 0.03 % of a lap; decide ties by rule margin | handoff rule (MR003_Handoff 6.6, cited) | `dev:dev_mr003_leanscan`; RS3 |
| 3 Nov 17:33 | **Main Hoop lean 8°** (rotate about the top; 2° margin to F.5.8.3 / FS T 3.9.2) | user | GL `46bcd10`; V1 |
| 3 Nov 19:08 | **Tab range 14..25 mm** (5/16" rod ends: head R 9.5 + fillet 3 + 1); earlier 8..25 (frameCornerBoxes, MR002E) | derived | GL `ef4dc9c`, `15a82c0`; V1; CL 2 Nov |
| 3 Nov 22:42 | ISO 13920 class B build tolerances on every rule/packaging row; tabs **16..23** | derived | GL `50a1e93` |
| 3 Nov 23:32 | Geometry pick **load-first**: within 0.5 % of best FS points, lowest toe-link load | user | GL `9583c9e` |
| 4 Nov | Front-corner-only re-solve for v3 (rear untouched); "bulkhead forward + raise rack" first | user | CM3; `dev:dev_mr003_stage2c_frontbay` |
| 4 Nov | Oversized keep-out envelopes for parts not yet designed | user | `dev:dev_mr003_envelopes` |
| 4 Nov | Tab window **17.1..23** (Aurora MM-5 7/8" head R 11.1 + weld toe) | derived | M4; CMb |
| 4 Nov | **Design life 1100 km = one season** ("one season is enough, first-year team") | team/user | CMc; M4F; TX |
| 4 Nov | γMf 1.15 (high consequence); kerb 25 mm × 1 m at cornering V95; transmission angle ≥ 40° (Norton) | derived | M4F |
| 4 Nov | **FS 2027 only**, FSAE 2027 behind `ruleset 'FSAE2027'` (AG of 25 Oct still says FSAE 2027 V1.0; project instructions say FSAE 2027) | user | CL 4 Nov; M5; TX |
| 4 Nov | Last optimisation sprint; tie at least the best earlier car; 6 h cap | user | TX |
| 4 Nov | **Minimise the number of tube sizes** → fewest sizes within 0.25 pts of the best | user (rule) / derived (0.25 threshold) | `dev:dev_mr005_frame`, `dev:dev_mr005_stage3c`; M5 |
| 4 Nov | Wheelbase free (FS T 2.9.1 ≥ 1525) → 1595.3 mm | derived | `dev:dev_mr005_stage1`; `mr005_stage1pick.log` |
| 4 Nov | Keep 25 mm pedal-to-AIP clearance (0 mm fails the heel row by 1.8 mm) | derived | `mr005_stage1pick.log`; P5 |
| 4 Nov | Gusseted node basis FAT 71 for the final frame ("cut weight") | user | `dev:dev_mr005_final` |
| 4 Nov | "Relax all the knobs": FAT 71 + 550 km + γMf 1.0 + 15 mm kerb | user/team | TX (R5:MR005_design_basis.csv labels γMf 1.0 "not justified") |
| 4 Nov | Reduce trail without touching the rest → 37 mm rearward ball-joint shift (57 → 20 mm) | user (ask) / derived (fix) | P5; `dev:dev_mr005_trail` |
| 4 Nov | MR005-B studied, then rejected (bump steer 0.63–0.68°) | user (ask) / derived (reject) | TX |
| 4 Nov | Final drive 13/52 (13/54 fails chain wrap); endurance rev limit 10,500 rpm | derived | `mr005_stage5.log`; TX |
| 4 Nov | Final car = MR005 front (solve_front_car) + MR004 rear | assistant proposal recorded as decided | TX |
| 4 Nov ~18:53 | Kill node-constrained actuation; pickup-first ground structure, FS T 1.1.11 view check | assistant (after user's convention question) | TX; `kill_nodes.ps1` |

---

## 5. Numbers later found wrong or superseded

| Was | Became / why | Source |
|---|---|---|
| Gearbox primary 1.968, 1st–6th 2.750…1.083 ("stock CBR600RR") | PC37: 2.111; 2.667/1.938/1.611/1.409/1.261/1.167 | CL 25 Oct |
| Tyre μ 1.75 (belt level, 4.35 s skidpad) | prior μy 1.50 / μx 1.62 | CL 24 Oct |
| QSS gearshift first attempt: 43 upshifts in 75 m | held-gear schedule; accel 3.772 → 3.857 s | CL 25 Oct |
| MR001 run 2/3 setup +41.6 pts (front spring 113.8 N/mm, ~5.7 Hz) | rejected by the transient gate (late-brake 4.9 → 1.5 m) | CL 25 Oct |
| Redline 15,300 rpm with dyno data ending at 14,400 | limiter 14,400 for comparisons | CL 2 Nov |
| MR003 step-1 results with TC 0.97, 15,300 rpm, hand bounds; QSS-only lean80/90/99, cock0, fh0, stage1c_surface | "do not use" / superseded by calibration | RS3 |
| Frame K 2302 (hoop-node idealisation) | pickup-loaded FE 1214 (MR002E); later "the 2.3× scale had no traceable test", Kscale 1 | CL 2 Nov; M4F |
| 8-rear-pickup torsion test | over-stated K by 27–37 % → free-free test | M4F; CMc |
| stage 1f surface (ARB as inputs), R² 0.32/0.36/0.74 | ARB solved inside each sample | RS3; `mr003_stage1f.log` |
| stage 1j try 1: MR002E 327.97, time R² < 0 | try 4 + FSG26 Tmin: MR002E 354.79 | `mr003_stage1j_try1.log`; `mr003_stage1j.log` |
| FLFAI/FUFAI tabs 7.63 mm (bulkhead half-width used) | moved onto the 8 mm band | `dev:dev_mr003_tabfix` |
| MR003 v1 pick FC+RG 355.21 (rear toe-link 2.83 N/N) | load-first rule; v2 pick FG+RG 354.38 | V1; `mr003_stage3.log` |
| MR003 v3 353.40 "as designed" | 340.94 with the built-up unsprung model (−12.5 pts), 332.66 like-for-like | V3; P5; `mr005_bench_MR003.log` |
| Unsprung placeholder 12.5 kg/corner, 0.20 kg·m² | built-up 13.2/14.3 kg, 0.34 (MR004) → 13.56/14.75 kg with the real tyre (MR005) | M4; R5:MR005_mass_table.csv |
| Pickup loads with the full tyre force | ~17 % high: unsprung inertia now subtracted | CMc; M4F |
| Chain pull model | left ~1.3 kN·m of fictitious moment | CMc |
| Engine mass ¼ per lug | CG ~170 mm too high → CG node | M4F |
| Wishbone pivot split 50/50 | wrong by up to 1 kN (RUFAI/RURAI) | CMc; M4F |
| Kerb / curb placeholders 3 g / 2 g; dry-run 2 kerb 50 mm @ 22.4 m/s (5.65/4.36 g, 50.33 kg frame) | 25 mm at cornering V95: 3.3 g F / 2.9 g R; curb lateral 1.70 g | `mr004_frame_dryrun2.log`; `mr004_kerb_grid.log`; CMc |
| 0.85 pt/kg mass price | ~1.3 measured (MR004); 1.208 pt/kg at MR005 | M4F; `mr005_ctx.log` |
| First MR004 rockers: transmission angle 6.5–35° (13 kN rear pivot) | ≥ 40° constraint | M4F |
| MR004 provisional frame result 334.59 (car K 4066) | v2 340.24 (free-free K, reviewed loads) | `mr004_stage3_prov.log`; `mr004_stage3_v2.log` |
| 36-state trim steer 8 % high (zu held at 0) | unsprung masses at their own balance | CMb |
| Spring list 150–650 lb/in | DBB2.25 250–750 lb/in (150–225 do not exist) | CL 4 Nov |
| TTX25 anchors 780 / 684 N (chart axis limits), slope ratio 0.25 | 715 / 614 N, 0.10 | CL 4 Nov; M5 |
| Rotor effective radius 0.90 R_o | 0.872 R_o (−3 % torque) | M5 |
| 25.4×1.6 accepted for class B by FSAE rounding | fails FS class B by 0.2 mm⁴ → 1.000×0.065 | CL 4 Nov |
| MR005 surrogate seed ranking (L1530 predicted 358.8 best) | direct sim ranks L1650 → 1595.3 first (349.12) | `mr005_stage1pick.log` |
| MR002E like-for-like 207.55 | scorer artefact (ayScale 0.81); 7-DOF within 0.1 s of MR004 on AX | CL 4 Nov; P5 |

---

## 6. Inconsistencies noticed while compiling (verify before quoting)
- R5:MR005_benchmark.csv repeats 336.12 in all three MR005 columns; P5 lists 346.94 in the "+ unsprung" column.
- R5:MR005_tab_lengths.csv: RBCP tab **31.70 mm** carries pass flag 1, outside the 17.1..23 window (and the column label still says 8_25).
- "pointsVsBaseline" (R5 sweeps) is the frame's cost vs the geometry-only score (−8.46 FAT 45, −4.17 FAT 71); P5 states FAT 71 as "+4.2".
- P5 says "as designed" used the 12.5 kg placeholder; MR004 already carried a built-up unsprung model (M4 item 6) and its as-designed vs unsprung masses differ by 0.3 kg (`mr005_bench_MR004.log`).
- Stage-5 "BEST" 400.44 uses 13/54, which fails the chain-wrap row; 13/52 at 10,500 rpm was not scored in the log.
- P5 and the MR004 package draft still hold unfilled placeholders (⟨REALISM⟩, ⟨SETUP⟩, ⟨T5NF⟩; {{STATUS}}, {{HEADLINE}}); P5 describes design A, not the later MR005-front + MR004-rear decision (TX).
- The transcript projection "34–36 kg tubes, ~345–347 QSS points" for the pickup-first topology (TX) is an estimate; no run in the snapshot backs it.
