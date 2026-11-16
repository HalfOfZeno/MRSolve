# MRSolve refactor: handoff status for a fresh chat (8 Nov 2026, updated 15 Nov)

Read this whole file before touching the repo. It is written for an agent that starts with only the FSAE project
context (FS 2027 rules in `Rules/FS_Rules_2027_v1.0.txt`, the textbooks under `Textbooks/`, the MR002F docs).

## UPDATE 17 Nov 2026 (03:00 Dubai) -- MR003 on Step 6 / Step 7; chats unified; refactor order confirmed
User (02:30): "Confirm that the refactor is going as planned. Should we first finish the refactor entirely and then move
into MR003?" Answer given: the order is as planned (chassis-deadline steps first, 15 Nov audit); **no** to finishing the
refactor first. The Thursday freeze goes ahead with only the model gaps that decide frozen geometry fixed; the rest of the
refactor (setup box Step 9, steps 10-15 as stages, dashboard M3 / M4 / M6 / M7, Statics app, outer optimiser, chassis
compliance in the transient) follows the freeze, and MR003 is then re-run through the finished MRSolve as its
validation case (setup changes only).

State of the plan steps:
- Done and in use: spec / car / scoring context, score, Monte Carlo, sensitivities, **Step 6 layoutMass** (evaluate +
  optimize; solves L01A-L05A), **Step 7 corners** (reproduce r77 / r78 + optimize on a rear cage; `axles` option for one-axle
  re-solves).
- Built as libraries for MR003, not yet stages: loads + sizing (`structure/bfe`: bfeModelR2, bfeSolveStatic elForce,
  bfeStrengthScreen with static cases, EN 1993-1-9 fatigue and EN 1993-1-8 lugs), export (`cad/bfeExportSkeleton`,
  skeleton CSV for the macro chain), corner envelopes (`opt/ranked/cornerEnvelopes`), aero map interface
  (`aeroMapFamily`, `aeroMapSelect`, `aeroHasRealMap`; P1 / P2.1 / P2.2 applied 17 Nov).
- Not started: setup box, package / pick / export / visualize stages, dashboard M3 / M4 / M6 / M7, Statics app, outer
  whole-car optimiser.

Model gaps MR003 exposed this week (all ledgered or in the SSOT): the legacy frameTorsionFE over-predicts K (1003 vs the
r3 beam model's 787 on the same stations); Step 6 cannot see the steering rack (NARRco 11.4 T15: tie rod <= 10 deg) or
the real frame K, and did its clearance maths with 1" tube radii (the team uses the 1¼" family); the corner solve lacked
rows for the tie-rod angle (L-S7-rackTieRod), upright radius (L-S7-uprightRmin), wheel-rate target
(L-S7-wheelRateTarget), actuation host nodes (user: "always use existing nodes") and the half shaft through the rear-cage
rails. Fixes are in `runs/_dev/hosts/` and `runs/_dev/tube125/` (shadows) until verified.

Naming (user, 17 Nov): plan v2 applied to the solves. The car is MR003, its first spec MR003A; corner solves F / R +
number + letter, layout solves L + number + letter (the L prefix extends the table; user OK); register in
`Handoffs/MR003_SSOT_r0.md`; old labels (lmopt##, s7*) mapped, not renamed.

Process: the aero, frame and intake/exhaust chats were merged into the MRSolve chat (state exports in `Handoffs/unify/`,
single source of truth `Handoffs/MR003_SSOT_r0.md`), run as parallel workstreams. Session handoff:
`Handoffs/MR003_MRSolve_session_handoff_r1.md`.

Commits: caf8b99 (freeze tooling), b524724 (tie-rod row, axles option, upright radius floor), 1adaa0b (aero map interface live,
rev C default capsules, harness bar follows the stations; regression 368 / 4 / 1 of 372, the 4 pre-existing or caused
by concurrent run records).

## UPDATE 16 Nov 2026 (early morning) -- margins, pedal box, ISO tolerances, rev A envelopes, pickups-first
Decisions (user, 16 Nov):
- Corner pricing: re-price on the MRSolve scorer + front/rear polish.
- Next spec name: MR002H.
- Stations vs pickups: "Corners choose in window" and "the chassis was always meant to be defined by the pickups".
- Benchmark research on FS cars: yes (running in the background).
- "You should be adding in tolerances as per relevant standards".
- "You can trust supplier spec, let's maintain minimum tube sizes".

Runs and commits:
- **lmopt10** (production margins: skid >= 5, half shaft <= 11 deg, intake sheet >= 15): 576.26 / 558.57 at CoP 0.399,
  vs MR002G 573.41 / 556.12. Engine level (pitch -0.15 deg). Commits 9ff1857 (margins + feasibility from the full layer),
  cef1a70 (run records).
- **FS T 3.20.1 gap.** frameBaseMR002E had no pedal box, so the bulkhead sat ~120 mm too far back. Fixed in
  stageLayoutMass>pedalBoxOf, with the frame-mass reference kept as-built (d8b1e76). **lmopt11** (20261116T001737):
  575.73 / 558.06 at CoP 0.408; bulkhead -565.4; frame row 35.4 kg.
- **Tolerances per the standards** (a4310ef):
  - ISO 13920 class B table corrected; the 3 Nov values were one size band too high.
  - Stack-ups on the new rows; half-shaft angle + atan(4/L), plunge + 4.
  - Corner constraints: ±2, USIS ±2, keep-out 15 + 2.
  - Tubes stay nominal (supplier spec).
- **Rev A intake / exhaust envelopes** replace the stopgap (61e977d): ieEnvelopes, the T 1.1.18 surface envelope (convex
  hull), Y-left sprocket mirror (CAD +Y right), and the station window (optimizeFrameLayout opts.window).
  - At the lmopt11 stations: runners 6.5 mm INTO the shoulder-harness bar; exhaust secondaries 6.3 mm from the right lower
    SIS (needs 19); skid 5.1 (needs 7).
  - Soft (info): filter B 89 mm outside the surface envelope and 11.6 mm into the MH brace (variant A fails too);
    tailpipe 3.4 mm into the rear lower lateral PB x.
- **Step 7 groundwork** (b2a4482): chassis/cornerConstraints.m derives the corner constraints from the stations;
  r77 / r78 reproduce to 1e-6. Design doc docs/refactor/step7_corners_DESIGN.md (pickups-first plan added).
- **Running: lmopt12** (20261116T043541): window run with everything above.

Rev B data request (intake / exhaust chat):
- D1: the scorer uses the unrestricted dyno + the quasi-steady restrictor model (mode 3, Cd 0.97, 20 mm); the
  digitised restricted CSV is NOT used. 25 C: 53.5 N m @ 11000, 66.1 kW @ 13000; 40 C: 53.3 N m, 64.9 kW @ 12500.
- D2: PC37 gears confirmed, primary 2.111, final 4.00 (13/52), redline 15300, 0.05 s shift cut.
- D3 / D4 need a laps output + a torque-scale hook (after lmopt12).

Member-logic r0 to action (Step 7b):
- frameTorsionFE double-counts the lower SIS and has the M7-PB twin: 29.33 -> 27.39 kg.
- The clamped BC overstates K (free-free 742 vs clamped 1072).
- **Scorer gap:** the steady-state core treats the chassis as rigid, so K is worth 0 pts in MRSolve. The legacy QSS with
  fixed bars says ~8.8e-3 pts per N m/deg (749-1000). Compliance needs to go into transientBuildModel (ledger + context).

## UPDATE 16 Nov 2026 (later) -- engine-pose solve: best legal layout so far
- Run 20261115T231502_dd83d9 (seeded from the previous candidate, L 1550, surface 3, stopgap envelopes, muffler on the
  rear frame): cockpit -143, FH X 75, MH base X 1094 (-2.6 vs driver), lean 9.5, engine gap +80, engine -5.8 mm and
  -3.8 deg (nose down), diff 85.5 behind the axle and -3.4 mm; CG 305; 577.25 / 559.24 vs MR002G 573.41 / 556.12
  (each at its best CoP: 0.412 / 0.418). Gate passes. ACTIVE constraints: skid line +0.1 mm, half shaft 11.4 deg
  (12), intake under the CV 1.3.1 surface 5 mm, muffler to PT lateral 30 (25), outlet 435 / 590 (450 / 600).
- Proposed to the user: production margins (skid >= 5 mm, half shaft <= 11 deg until the CV is rated, intake sheet
  >= 15 mm) -> checkFrameRules opts.margin.skid / .intakeSheet (added) + stage cv.articulationMax_deg; then the
  MR003 frame-station release. Nose-down pitch vs the wet-sump pickup: user data needed.

## UPDATE 16 Nov 2026 (late night) -- Step 6 candidate, engine pose, stopgap intake / exhaust
- Step 6 candidate (L fixed 1550, run 20261115T221044_a2aa20): cockpit -143, FH X 77, MH base X 1172 (+75 vs driver),
  lean 8.5, hip -8.6, engine gap +72, diff 76.2 mm behind the axle; half shaft 10.2 deg (12 limit); CG 307, front
  38.6 %, K 711, Izz 126; 575.80 / 558.19 vs MR002G 573.41 / 556.12 (each at its best CoP, 0.399 / 0.418). All frame
  rules + packaging pass with tolerance. Free-wheelbase run gave the same gain (1550 costs nothing).
- optimizeFrameLayout: full-rules repair of the fast-rules pick (an engine-to-harness-bar 9.3 < 15 slipped through the
  fast layer once).
- Step 6 part 3 (commit c52a052): engine height dzE, pitch thE about the countershaft, diff height dzd; T 7.3.1 skid line
  (user: NO skid, NO jackshaft) + pitch +-10 deg placeholder (oil pickup limit unknown); engine-bay derivation now
  uses the posed engine (bug: it used the unshifted engine). Base engine sits 10.9 mm above the skid line.
- Engine flipped 180 deg about Z: chain path from the front-mounted sprocket runs through the crankcase (1107 cloud
  points in the path) -> only with a jackshaft -> user: no.
- STOPGAP intake / exhaust envelopes (chassis/engineEnvelopes, commit 824d494): capsules riding with the engine pose
  (assumptions in the file header); rules: tube clearances (intake 15, exhaust 25), exhaust to half shafts, CV 3.1.2
  outlet, CV 1.3.1 surface. Base and candidate pass. Replace with the intent chat's envelopes.
- OPEN: the Y sign. frameBaseMR002E says "Y left" but the sprocket Y -115.8 matches the CAD's +Y right (chain left);
  asked the user. Stopgap is side-agnostic (exhaust opposite the sprocket).
- Pre-existing failures outside the default suite: tests/chassis/test_frameMR003 testRulesReproduceMR002ECAD (belt
  convention) and testTractionUtil (veh.wheel_radius) - not caused tonight.
- Running: Step 6 re-solve with engine pose + stopgap (lmopt8).

## UPDATE 16 Nov 2026 (night) -- compiled MMM solve, fast surfaces, Step 6 converging; parallel chats opened
- Speed: steadyStateCore (+ steadyStateCore_mex via steadyStateCompile; MEX is gitignored - rebuild per machine): the
  whole steady-state solve in C; MMM limits identical (<= 2e-16), 6-30x faster (8.7 m/s 20.9 -> 0.70 s). Legacy keeps
  the MATLAB loop (car.transient.ssMex = false). One fsScoreCar ~38 s warm under 4-worker load (bar 13, calib 13,
  laps 4). Commit 39e3a14.
- Surfaces: #1 fixed 80 cars 55 min; #2 adaptive wide box 46 cars 54 min LOO 12 (cliff cars); #3 adaptive, compiled,
  REACHABLE box (front 0.37-0.45, CG 290-330, 310-330 kg, L 1525-1650, K 600-1300, CoP 0.36-0.50) 50 cars 14 min LOO
  2.5 (tests/results/s6_surface3.mat). layoutMass optimize: event-times GP fit (default), direct golden-section CoP
  for reference AND proposal (fair), full-rules repair of the fast-rules pick (optimizeFrameLayout opts.repairFull).
- Results (v2c, each car at its best CoP): MR002G 573.41 / 556.12 at CoP 0.418. Surface-2 proposal (cockpit -130, FH
  X 87, MH +78, lean 9.0, diff 38.7) 574.44 / 556.21 at 0.438, all rules pass, half shaft 6.1. Surface-3 proposal
  (cockpit -143, FH X 77, MH -15.6, lean 9.5, engine gap +56, diff 76.2, K 837, CG 307) 576.00 / 558.16 but gate FAILED:
  engine to harness bar 9.3 < 15 mm (fast rule layer blind to CAD clearances) -> repair re-run in progress.
- Ackermann sweep (s7_ack.txt): 0 -> 100 % moves the MMM limit +0.1 % at 8 m/s, nothing above 12 m/s; points +0.24.
  Decision guidance given: Ackermann is a LOW-WEIGHT soft band (~0-50 %) in Step 7; bump steer / toe curves / packaging
  stay hard (user: careful with pro-Ackermann).
- Sensitivities (v2b, band): weight distribution ~0, aero balance +1.75 per +0.02 front, grip +8.3 per 1 %, mass -1.5/kg.
- Parallel chats (kickoffs in the project Handoffs/): MR003 aero design (aero map CSV for aeroMapFromTable, CoP band
  0.40-0.50 centre ~0.44, sourced CdA), intake & exhaust intent (envelopes in the ENGINE frame), frame member logic
  (node legend, classification, tube catalogue -> member table back here). Y-convention trap flagged (MR002F
  powertrain plan +Y right; MRSolve Y left).
- GPU: not for MRSolve's solver (small sequential Newton solves, FP64 on a GTX 1650); yes for CFD.
- User asked for the CAD surrogate loop only as an optional mode (CAD is iterated in MRSolve itself).

## UPDATE 16 Nov 2026 (early) -- first Step 6 solve; calibration curve v2c; faster surfaces; Ackermann
- First real layoutMass optimize (runs/20261115T184508_d76775, surface s6_surface.mat on v2b): cockpit -130 mm, FH X 87,
  MH +78 / lean 9.0, hip -8.6, L 1540, diff 38.7 mm behind the axle -> ALL frame rules + packaging pass with tolerance,
  half shaft 6.1 deg (12 limit), front 40.8 %, CG 308 mm, CoP 0.455; direct 579.46 -> 585.82 / 559.73 -> 561.73 (most
  of it the CoP). Surface over-predicted (592.9): re-score always. Proposal only (corner translated, Step 7 re-solves).
- Sensitivities run (runs/20261115T180617_0a9c3f, v2b, band, bars frozen [700 187.5]): frame mass -1.62, mass -1.51
  pts/kg; CG -0.44 pts/mm; weight distribution ~0 (+0.43 per 20 mm rearward: the old +39 was the CoP artefact);
  torsion ~0; downforce +5.28 per 0.05 CFD factor; drag -0.85 per 5 %; aero balance +1.75 per +0.02 front; final drive
  +0.58 per +0.2; grip +16.5 per 2 %; driver +10.3 per 1 %.
- L-S6-vcCurve: FS2027_ctx_v2c (hash 34b7499049819456): 7-speed calibration curve 8.7..20.4 m/s (MR002G cornering-speed
  percentiles; single Vc 15.76 sat at the 73rd percentile, k(V) 0.997..1.035), bar search at the median 12.9 m/s.
  MR002F 666.916 / 575; MR002G 572.406 / 555.595. NOW THE DEFAULT of stages score / monteCarlo / sensitivities /
  layoutMass.
- Speed: bar warm start (fsScoreCar opts.barStart; MR002G 144 -> 78 s); util/stats/adaptiveSurface (EI batches); the
  adaptive layout surface on v2c is running (tests/results/s6_surface2_job.m -> s6_surface2.mat; then re-run optimize
  with surfaceFile = s6_surface2.mat).
- Ackermann: MR002F measures ~0 % (parallel steer: 21.7 / 21.8 deg at full lock; 100 % = 30.4 inner). Override
  car.steering.ackermannPct in transientBuildModel; sweep running (tests/results/s7_ack_job.m -> s7_ack.txt). First
  check: at 12 m/s the MMM limit barely moves (1.5569 -> 1.5571 g at 100 %): Ackermann lives in hairpins.
- Dashboard: Mass & layout page (M5), Robustness > Sensitivities tab; views registered.
- Git: commit from Windows (MATLAB system git); the VM shell's git leaves .lock files (no delete permission).

## UPDATE 15 Nov 2026 (late night, 3) -- trim band, Step 6 optimize mode, Mass page
- L-S5-trimBand (user: option A, commit 4361010): the MMM trimmed limit was a knife edge (N(beta) grazes zero on
  MR002G's near-neutral limit plateau; neighbouring bars 1.43..1.65 g; trimRobust fallback took drift states at +-11 deg)
  -> ~20-pt jumps in every score, the CoP scan and the tyre MC LOO. Now: largest |ay| with |CN| <= 0.01 (~48 N m),
  -1 <= beta <= 8 deg, global in the window. Bar map smooth; search = grid optimum. Legacy 'scan' (368.266106).
  v2b: MR002F 668.949 / 575; MR002G 579.456 / 559.726. Limit state beta ~4.8 deg, negative stability: MR002G is
  REAR-LIMITED; the front bar sits on the box bound (700) -> widen in the setup box (Step 9).
- CoP scan (smooth): peak ~0.46-0.48 front (585.3 vs 579.5 at 0.35): aero target input.
- CV: user chose 12 deg design / 22 deg reported (chassis.cvMaxAngle_deg), +-12 mm plunge; hpRear.driveshaft.inboardPoint
  [1520 60 155.8] is a stale placeholder (user: the CAD diff row 1712 is the diff). chassis/halfShaftSweep shared by the
  stage and optimizeFrameLayout (opts.cv: hard constraint).
- stageLayoutMass 'optimize' (commit f118f88): GP over the s6 surface samples, optimizeFrameLayout (rules + CV hard,
  CoP free), direct fsScoreCar re-score; dry run on a synthetic surface feasible (rules pass, half shaft 4.1 deg).
- Running: tests/results/s6_surface_job.m (80 fsScoreCar samples over [ff cgH mass L K CoP], wide bar box
  [0 1400; 0 1000], 4 workers, ~3 h; many samples put the bars on the wide-box bounds); the sensitivities stage as a run
  (runs/20261115T180617_0a9c3f) on v2b + band.
- Dashboard: pageMass (M5) + viewLayoutMass; Robustness page gains a Sensitivities tab (viewSensitivities); register the
  two views in stageViews after the sensitivities run ends (runSolveline writes views at stage end).
- User asked "is MR002G worse than F": no - same hardware, five optimistic assumptions corrected (ledger attribution).

## UPDATE 15 Nov 2026 (late night, 2) -- CoP scoring correction, Step 6 evaluate stage, sensitivities stage
- L-S5-aeroCop (ledgered): the qss scorer forced CoP = static front weight fraction (aeroConfig default), so it could
  not see aero balance and weight shifts dragged the balance along (s5_sens.txt: CoP row 0, weight-forward +39 pts per
  20 mm). New context FS2027_ctx_v2b (hash e640e8ad3be7f677, scoringCar.aeroCop 'car', scoring/scoringCop.m) is the
  default of stages score / monteCarlo / sensitivities; the Tmin reference car keeps the neutral balance (Tmin identical);
  FS2027_ctx_v2 rebuilds to its old hash with aeroCop 'staticWeight'; legacy refuses 'car'. MR002F 665.384 -> 652.298 /
  575; MR002G 579.698 -> 577.719 / 559.215 -> 558.120. CoP scan in tests/results/s5_cop.txt.
- Migrating CoP (user asked): physics already in the QSS (aero_converged: downforce + ax -> ride heights -> aeroMap ->
  CoP per point); missing: a real map (aero workflow guide), scorer map switch (aeroConfig turns the map off), zero the
  pitch_sensitivity scalar when a real map is on (double count), transient / MMM per-step lookup, balance-envelope check.
  aero/aeroBalanceEnvelope.m (report, tested on aeroMapExample) done; the scorer only switches with a REAL map.
- stageLayoutMass (Step 6 part 1, evaluate mode; registered): stations (CAD base or car.chassis.stations), FS 2027 rules
  with/without build tolerance, frame FE, mass per aero config, unsprung, half shafts; gate = rules + packaging pass with
  tolerance (+ CV limits when given). MR002G FAILS: helmet line 48.2 < 50 (T 4.3.1.a, CAD says 55.0 - check), shoulder
  belt -20.007 (T 5.5.5), heel -6.9 mm below the bulkhead support, rim behind FH 2.9 mm (fails with tolerance only);
  half-shaft static PLAN angle 19.6 deg (diff 162 mm behind the axle) - CV joint spec needed. 'optimize' mode = part 2.
- stageSensitivities (registered, evaluate): the dP/dx table as a stage (bars frozen | free). First table (v2, bars
  frozen): frame mass -1.63 / -1.18 pts/kg; mass at CG -1.44; CG height -0.47 pts/mm; unsprung -1.40 pts/kg (floor: the
  QSS has no road input); torsion ~0; downforce +0.93 pts per 1 % ClA; drag -0.14 per 1 %; grip +7.1 per 1 % muY;
  driver +10.2 per 1 %; final drive +0.52 per +0.2. Re-run on v2b pending.
- Tyre study run 3 (runs/20261115T142247_aadc05): gateFailed, LOO 24.5 pts; the worst points all have the bars on the
  box bounds (rear 500 / front 0 or 700) at low grip -> a setup-box input (Step 9), not tyre physics. Indicative capped
  P10/P50/P90 494.7 / 553.8 / 573.2, grip 80 % of the variance. s5_rerun.txt identical to the pre-trim copy (robust
  tracker leaves the nominal MMM / lap table unchanged).
- Reports delivered + in the project Research/: heave/roll decoupling, compliance steer, inerter, multi-element wing,
  aero design workflow (XFOIL / MSES / AVL / VSPAERO), content plan (Content/).

## UPDATE 15 Nov 2026 (late night) -- AUDIT: what MRSolve covers vs the plan; renamed MRSolve; roadmap
User questions answered (chat): kinematics and CV joints are DERIVED/OPTIMISED (not CAD inputs); adjustability belongs
in MRSolve; the refactor is NOT complete; the dashboard must carry every discussed feature. Rename: SimSuite -> MRSolve
everywhere (code, docs, plan doc title, this doc's path); the old app is app/MRSolveLegacyApp.m (git mv, history kept);
dated history keeps its names; frozen records (baselines, reports, context manifests) untouched; the REPO FOLDER rename
FSAE_SimSuite -> MRSolve is the user's step (it is the linked folder), then absolute paths in cad/*.bas + README.
Coverage (plan stage: state): 0-2 spec/car/context DONE (not yet wrapped as stages) | 3 layout+mass NOT IN MRSOLVE
(library: optimizeFrameLayout, optimizeMassLayout, frameStations, layoutEnvelope, packagingEnvelopes) | 4 corners NOT
IN MRSOLVE (library ranked solve; MR002F hardpoints frozen from r77/r78; evaluateCornerR never calls
computeHalfShaftAngle; checkFrameRules reports the half-shaft plan angle only, "until the CV spec is known"; diff Z
fixed) | 5 revisions PARTIAL (writeChildSpec) | 6 setup PARTIAL (only the ARBs are optimised, inside the scorer; no
setup box) | 7 package, 7b loads+sizing, 9 pick NOT IN MRSOLVE | 8 score DONE (qss; seeds sigma / 7-DOF fidelity open)
| E monteCarlo DONE, rules/clearance/structure/sensitivities NOT | X export NOT | V dashboard M0-M2 (Runs, Lap,
Robustness) DONE and verified on real runs; M3-M7 + Statics app follow their stages | outer whole-car optimiser NOT.
Roadmap (chassis deadline first): Step 6 layout+mass (engine/diff placement incl. height -> inboard CV point derived)
-> Step 7 corners (reproduce r77/r78 first, then points-weighted simultaneous solve; CV plan+elevation angle and plunge
over every pose + halfshaft clearance as constraints) -> Steps 8-9 revisions + setup WITH THE SETUP BOX (adjuster ranges
as spec data, constraints at box corners, ranges sized to cover the optimum spread over the uncertainty) -> 10-12
package, loads+sizing, pick -> 13-15 evaluate, export, visualize; each stage ships with its dashboard page.
Data needed from the user: CV joint model / rated articulation + plunge.
Tooling: the interactive MATLAB restarts after a bridge timeout (path lost) -> run `setup` inside the same call; long
desktop-only tests: write results to a file inside the call (diary is bypassed, timers fail silently).

## UPDATE 15 Nov 2026 (night) -- after the checkpoint: user confirmed "on track, continue"
Decisions (user): tyre grip distribution becomes MR002G data (L-S5-tyreGrip) but is HELD at nominal (active = false)
until the TTC data arrive "within the week" -- so it cannot blur the rest of MRSolve; the no-TTC tyre modelling
continues IN PARALLEL (GP + space-filling design); investigate the cliff; deep research on modelling without TTC data
(done: Research/Tyre_modelling_without_TTC_data.md in the project; key actions: check the sidewall compound - Hoosier
lists 43167 as R20 (FSAE table) / R35B (circuit table); request TTC Round 4 20.0x7.5-13 R25B + Round 9 20.5x7.0-13 R20;
scale peak mu, not the whole curve; sample cornering stiffness separately; freeze kinematics, keep camber/toe/Ackermann/
ARB/springs adjustable). Open question for the user: the team's notes say R25B in places, the sim says R35B.
- FOUND + FIXED (L-S5-trimRobust): the trim-limit searches stopped at the first unconverged trim - jagged ayScale and
  bar-search objective; most of the "cliff" above 0.90 x grip was this. Nominal scores unchanged; below 0.90 a real
  balance limit remains (ayScale 1.04 -> 1.01). Legacy unchanged.
- stageMonteCarlo: design 'lhs' (maximin + factor-mean point), surrogate 'gp' (util/stats/gpSurrogate, ARD Matern 5/2,
  fixed-hyperparameter LOO), reuse of earlier runs' points (refused unless a re-scored spot check matches to 1e-6),
  inactive uncertainty statements skipped with a warning.
- Next: tyre study run 3 (45-point LHS + GP, tyre passed as extraFactors) after the regression; re-run the 15 Nov MMM
  table under the robust tracker; then commit and the 3-factor robustness result stands as the headline.

## UPDATE 15 Nov 2026 (evening) -- MILESTONE CHECKPOINT (user asked to confirm direction here)
Commits since the afternoon update: 5a09cf1 queue triage + PC37 default | 11db451 monteCarlo v2 (tirePhysical factor
mode, extraFactors, view) | 11dba22 7-DOF MEX reaches spec cars + dashboard M2 Robustness page.
- FOUND + FIXED: spec tyres (MR002F/G, 58 fields) never reached the compiled 7-DOF step (53 fields): every MMM of a spec
  car ran at MATLAB speed, silently. transientBuildModel now passes force-model fields only. Legacy still bit-for-bit.
- Tyre box as a 4th Monte Carlo factor (muY scale, truncnormal 1.00 sd 0.06, a JUDGEMENT passed as extraFactors, not
  spec data): both runs FAILED the surrogate gate (LOO 14.3 / 18.3 pts) -- correctly. Diagnosis (s5_muy.txt): points vs
  grip are smooth above muY x 0.90 (~9 pts per 1 % grip) with a balance cliff below (0.85: 434.7 re-optimised, 397.2
  frozen bars; ayScale 1.040 -> 0.974); combined grip (skill x muY) has a knee the 3-level design cannot resolve; bar
  re-optimisation also jumps between local optima. Tyre grip carries ~75-80 % of the score variance; P(muY < 0.90)
  = 4.6 % under the assumed box. Run records 20261115T110026_ca4a53, 20261115T122640_8aa8f6 (gateFailed, kept).
- Open decisions for the user: the tyre grip distribution (and whether it becomes spec data); the fix for the knee
  (more levels on skill x muY + a GP surrogate, ~80 min per run, vs a tyre test first); inboard CV height from CAD.

## UPDATE 15 Nov 2026 (afternoon, unattended) -- Step 5 batch 1 + Monte Carlo stage COMMITTED
Commits: 862faca Step 5 batch 1 (flat-aero-map fix, writeChildSpec, MR002G) | 8b25022 evaluate stage monteCarlo.
- Regression for the aero fix: 420/424 (tests/results/s5_full.txt, s5_scoring.txt); the 2 failures were self-inflicted
  (files edited mid-run: the registry test, the scorer's repo-snapshot test; both re-run green), 2 incompletes are
  desktop-only app tests. Legacy STEP3 368.266106 bit-for-bit. No test pinned the non-scoring aero level (that is how
  the placeholder survived); test_buildCar_MR002G now checks it.
- **stageMonteCarlo** (`runSolveline('MR002G', 'evaluate', struct('stages', {{'monteCarlo'}}))`, ~35 min): face-centred
  central composite design (15 full fsScoreCar runs, bars re-optimised at each) -> quadratic surrogate of every event
  time (util/stats/quadSurrogate, PRESS leave-one-out) -> 2e4 seeded samples scored through fsScoreTimes (caps exact).
  Factors come from the car: aero.cfdFactorUncertainty (+ CdA band), driver.skillUncertainty (new MR002G leaf,
  truncnormal 0.95 sd 0.025 on [0.90 1.00]). fsScoreCar now returns S.timesRaw (additive; tested).
- **First result (run 20261115T095121_c1a381, gate PASS, LOO max error 1.72 pts):** MR002G capped P10 / P50 / P90 =
  534.9 / 559.5 / 572.7 (deterministic 559.2); uncapped 547.1 / 580.1 / 612.3. Variance share: driver skill 0.79, CFD
  factor 0.20, CdA 0.01. Capped per event P10..P90: accel 72.1-73.7, skidpad 75 (capped throughout), AX 93.3-100,
  END 293.9-325. Bars bound-active at 2 of 15 points (low-downforce, high-drag corners of the box).
- Flat-map re-runs (ledger L-S5-flatMap): the 14 Nov "yaw-balance-limited at 20 m/s" finding was the placeholder aero
  (MR002F open 20 m/s trim 1.244 -> 1.793 g). ASE endurance lap MR002F 76.08 s (was 78.47), MR002G 78.81 s.
- Queue triage (ledger): gearbox closed (MR002F is PC37; carDefault fixed to PC37 too, regression running), POSTX
  closed (obsolete env knob), diff mass closed (8 kg = CAD). **Open for the team:** the inboard CV height --
  kinematics say Z 155.8 (10.4 deg static shaft angle), chassis.halfShaftZ_mm / diff mass row say 255.8. Needs the
  diff mount height from CAD. Static clearances shaft-to-links are fine (68-100 mm centre-to-centre).
- Next: commit the triage + PC37 default after its regression; tyre box as a 4th Monte Carlo factor (tirePhysicalBox
  muY scale); a monteCarlo view + dashboard M2 (Robustness page).

## UPDATE 14 Nov 2026 -- features chunk DONE, commit 0c0153f
- Staged features installed (repo + patch == staged checked for all 12 patched files): clutch-pack LSD, launch/TC
  ECU model, physical tyre uncertainty + MF 6.1 pressure terms, road PSD. Docs: docs/refactor/features_DESIGN.md,
  features_VERIFY.md. run_all_tests default subset adds 'powertrain', 'road'.
- transientCompile: variable-length state vector -> one transientStep_mex for 28- and 36-state cars; transientMexOk
  true on 12 variants (tests/results/feat_mex.txt). Old MEX kept as transientStep_mex_20261108_prefeatures.mexw64.
- Feature tests 30/30. Full suite 386 pass / 6 fail / 2 incomplete of 393 (tests/results/feat_regression.txt): all
  failures pre-existing (test_damperForce anchor, 2x test_loadDamperDynoCurve fallbacks, test_stability_gate/
  testTrailBrakingTerms, test_app_design_page, test_app_smoke) except test_buildCar_MR002F, fixed in the commit by
  declaring the 4 new driveline parameters in car/specs/MR002F.m (lsd.rampDrive_deg 45, rampCoast_deg 60,
  preload_Nm 35 -- placeholders; cutKeepsFriction false). test_frameMR003 now passes. STEP3 score 368.266106
  bit-for-bit, new specHash 7039f299f5de.
- B5-B8 DONE, commit 50c8314; results in docs/refactor/features_VERIFY_results.md. Key: clutch-pack GGV 6x slower
  than TBR (new lsd.qssGrid, 81 = 1.6x faster); yaw-moment diagram / stability gate cannot see the diff (no drive
  force in steadyStateTurn) -- a gap to fix; QSS TC 'physics' pessimistic vs 7-DOF (needs MaxxECU data); tyre muY
  dominates the tornado (-115/+45 pts); hot pressure unidentified without a two-pressure skidpad test.
- B9 DECIDED (user, 14 Nov): default diff stays 'lsd' (TBR); clutchpack opt-in until Drexler data + stability check.
- MMM/stability-gate diff gap FIXED (user OK'd as next chunk), commit a265d03: lapsim/transient/mmdDiffYawMoment.m,
  called from steadyStateTurn. MR002F 10 m/s trimmed ay open 1.370 / TBR 1.314 / clutchpack 1.290 / spool 1.122 g.
  Finding: at 20 m/s the open car is yaw-balance-limited (1.244 g < 1.370 at 10 m/s despite downforce) -> aero
  balance / CoP is a first-order lever; re-check with the diff in the loop in Step 5. Caveat: stabilityIndexAtLimit
  jumps when the diff lock state flips inside the FD step. Details: docs/refactor/features_VERIFY_results.md.
  [15 Nov: these MMM numbers used the placeholder aero; the 20 m/s finding does not hold - see the 15 Nov PM update.]
## UPDATE 15 Nov 2026 -- Step 2 + FSAE Japan tracks: ALL INSTALLED, NOT COMMITTED (laptop dropped mid-verification)
[15 Nov PM: all of this is committed - d6254c7, 2970fdb.]
Working tree on refactor/mrsolve holds (git status shows them):
- FSAE Japan (FSAEJ-simulator v2.1.0 zips the user attached): data/tracks/fsaej/fsaej2024_ase_endurance_ailine.* (tier B
  0.5, Aichi Sky Expo since 2024, AI racing line, 1022 m, passes FS 2027 D 7.1; 12 hairpins, 37 corners/km; MR002F
  78.5 s / 13.0 m/s), fsaej_ecopa_acceleration_ailine.* and fsaej_ecopa_skidpad_ailine.* (tier X, open paths incl.
  run-up roads), index.csv rows, tools/tracks/build_fsaej_v2.py, make_index.py PLAN row, data/tracks/README.md section.
  Ecopa endurance v2.1.0 is bit-identical to fsaej2019_endurance_ailine (not added). Scoring ctx uses tier A only.
- Step 2: tests/dev retired (folder removed): the frozen chain mr003FsDirect / mr005Score / mr005fAero / mr005fScore /
  mr005fSetFront -> tests/baseline/legacy_chain/ (their root lookups now suiteRoot(): three fileparts from the new depth
  silently missed reports/MR005F/aero_target.mat -> chain car ClA 4.55); dev_track_stats_vs_real -> tools/tracks/.
  rules/fsScore2027.m + fsEfficiency2027.m -> scoring/ (git mv; references updated). util/geom/{circleCoeffs (dot form +
  'rows' mode), pointSegmentDistance (eps-guarded), unitRows}.m and util/suiteRoot.m replace 3+3+2+5 local copies.
  MRSolve naming in setup, run_all_tests, carDefault, designReport, cadViewer, exportSkeletonCSV, weldabilityCheck,
  README, AGENTS (repo folder keeps the name FSAE_SimSuite: it is the linked folder). Stale tests fixed with reasons:
  damper anchor 715/614 N (3 tests), stability gate trail limit 1.85 m, Design page assumes its frame data.
- Diff-in-MMM leak found and fixed: a265d03 moved the LEGACY score to 367.897 (bestArbMMM / ayCalibration use the MMM).
  Now car.transient.mmmDiff (default true; yawMomentDiagram puts it on M, steadyStateTurn strips it before the MEX):
  fsScoreCar 'legacy' and the legacy_chain set it false -> STEP3 368.266106 bit-for-bit again (verified). 'qss' keeps
  the diff: FSAA26 CV ctx uncapped 665.828 -> 665.384, capped 575 both. Deviation ledger L-2026-11-14-mmmDiff (create
  docs/refactor/DEVIATION_LEDGER.md with it). test_fsScoreCar/testQssIsOneDeterministicSolve restated (qss with
  mmmDiff=false == legacy coarse; default qss differs).
- carRegistry: TC slipTarget and tyre pressure rows REMOVED (registry consumers read every path; they exist only on
  cars with TC / a set pressure); designVariables adds them conditionally. App Vehicle page getNested(..., NaN).
- step3_scoreBuildCar.m now restores the warning state (it disabled all warnings for a following run_all_tests).
- Contexts re-saved: FS2027_ctx_v2 hash d27a56708b74ac21 (was 62f7d36ada87f803: only transfer.refCar.hash moved, from
  the 14 Nov driveline fields; every course Tmin identical), FS2027_ctx_v2_legacyFSG26 920ebf34f80070f4.
- Verified so far: full default suite 387/5/2 (the 5 were: buildCar chain path bug [fixed], 3 warning-state artefacts
  [fixed], Design page FE data [now assumption]); rerun of car + sweep + those tests 112/113 (Design page incomplete by
  design); STEP3 legacy bit-for-bit.
- Japan tracks: received and added (above).

## UPDATE 15 Nov 2026 (user away; working unattended on the laptop, "continue without stopping")
Commits today on refactor/mrsolve: d6254c7 Step 2 | 2970fdb FSAE-J tracks (ASE endurance tier B) | d2735d3 dashboard
M0+M1 (RunStore, stage views, MRSolve app, Runs + Lap pages) | 8a78101 score view schema 2 + first real run record
(runs/20261115T084227_db6442). Then Step 5 batch 1 = MR002G (committed 862faca, see the PM update).
- Decisions (user, 15 Nov): CFD discount as a distribution, most likely value (-> truncnormal mean 0.80 sd 0.10 on
  [0.60 1.00], downforce only); re-run the frame FE (-> 749 N m/deg, team FE on the MR002F wireframe); built-up
  unsprung model; driver skill 0.95. Standing: continue without stopping; only watch limits/usage when the user says
  "LUC".
- FOUND: the flat placeholder aero map (ClA 2.2) overrode the car's aero in every NON-scoring analysis (scoring used
  5.447 via aeroConfig): fixed in aeroMap (L-S5-flatMap). Results from non-scoring analyses before 15 Nov (14 Nov MMM
  table, ASE lap 78.5 s) used ClA 2.2 and need re-running [done, PM update].
- MR002G (tools/specs/makeMR002G.m -> writeChildSpec -> car/specs/MR002G.m): qss FSAA26 CV 579.698 uncapped / 559.215
  capped (MR002F 665.384 / 575). Per correction: cfd -23.4, torsion -2.1, unsprung -9.6, driver -50.5 (uncapped).
  Legacy STEP3 still 368.266106. Ledger: docs/refactor/DEVIATION_LEDGER.md.

## 0. What this work is
SimSuite (the team's MATLAB vehicle-simulation suite) has been refactored into, and renamed, **MRSolve**: one declarative car spec per
car, one scoring function on FS 2027 rules, "solvelines" (staged, cached, recorded runs), a job-queue worker, a new
dashboard and a separate static-events app. The user's standing rule: **never refactor out anything that can improve the
car** -- MRSolve must end more complete, robust, accurate and efficient than SimSuite. Features worth adding get added.

- **Plan of record:** Claude Doc "MRSolve Refactor: Codebase Map and Audit" (renamed 15 Nov) -- https://claude.ai/artifact/BdH2jt6MUPFigj9KifoCyG
  (docs container `560c0a88-e2fb-47b6-815c-3c99b2e50ffb`). Sections that matter: "Refactor plan v2", "Decisions in chat
  (8 Nov)", "Directions from 8 Nov (afternoon)", "Textbook review (8 Nov)" (23 adopted items). Read its comments too.
- **Repo:** `C:\Users\yoges\Documents\FSAE_SimSuite` on the user's laptop, branch **`refactor/mrsolve`**. `main` is
  untouched. Tag `refactor-baseline` = the pre-refactor state (everything archived/untracked is recoverable there).
- **Repo copy of this file:** `docs/refactor/STATUS.md` (same text). Design docs: `docs/refactor/dashboard_AUDIT.md`,
  `docs/refactor/dashboard_DESIGN.md`. Deviation ledger: `docs/refactor/DEVIATION_LEDGER.md`.

## 1. How to work with the user (standing instructions)
- **Pacing (14 Nov, supersedes the earlier stop-after-each-chunk rule):** continue without stopping; only check limits
  and usage when the user says "LUC" (Limits and Usage Conscious). When the user is away, take the reasonable reading
  of an open question, record it here, and keep committing verified work.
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
  (extract archives with `tar xzf X --overwrite`; neutralise a file by renaming it). Files can only be committed from
  the cloud workspace into connected folders (the repo is one; `Downloads` root is not). **Check md5 after every
  device_commit_files** (one write silently did not land on 15 Nov).
- **~60 s limit per MATLAB MCP call.** Never run long tests interactively (it blocks and can kill the session). Use
  `runTestsInBackground(subsetCellOrFolder, outName)` -> `tests/results/<outName>.log` while running, `<outName>.txt`
  when done; `runInBackground('script.m', outName)` for arbitrary scripts. Poll with device_bash. A long solveline run
  reports its progress in `runs/<id>/run.json` (stages(k).progress).
- After a MATLAB session restart: `cd` to the repo and run `setup` first (path is lost). New library folders need
  `addpath` in the interactive session (background MATLABs build the path fresh).
- Git runs through MATLAB `system('git ...')` (no git on the Linux side). Write commit messages to a temp file and use
  `git commit -F`. End every commit message with:
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>` and `Claude-Session: <session url>`. Check
  `git diff --cached --name-only` before committing (staged renames leaked into a commit once).
- `tests/results/`, `*.log`, `/jobs/`, `/runs/**` (except `runs/*/run.json`), `/runs/_cache/` are gitignored.
- The 7-DOF transient uses a MEX (`transientStep_mex`, built by `transientCompile`, MATLAB Coder). Any change to
  `transientDerivs`, `tireForces` or the model struct needs a rebuild; a stale MEX was the cause of a 53-vs-58 tyre
  field error earlier. If the .mexw64 is locked, rename it then rebuild.
- `test_fsScoreCar/testNoFilesystemSideEffects` snapshots repo files: run it **alone**, and edit NO repo file while any
  regression that includes it is running (tests/results is excluded from the snapshot).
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
| (Step 4) | **Step 4** solveline + run records + stage cache + job-queue worker; this STATUS file; staged archives | 27/27 (§4) |
| 0c0153f, 50c8314 | Features (clutch-pack LSD, ECU/TC, tyre box, road PSD, one MEX) + VERIFY B5-B8 | see 14 Nov update |
| a265d03 | mmdDiffYawMoment (diff in the MMM and stability gate) | legacy kept exact via mmmDiff flag |
| d6254c7 | **Step 2** (tests/dev retired, scorer + helpers moved, MRSolve naming) | 387/5/2 then fixes; legacy exact |
| 2970fdb | FSAE Japan tracks | ASE in lap_sim |
| d2735d3, 8a78101 | Dashboard M0 + M1; score view schema 2; first real run record | app tests |
| 862faca | **Step 5 batch 1**: flat-map fix, writeChildSpec, MR002G | 420/424 (misses unrelated) |
| 8b25022 | **Evaluate stage monteCarlo** | 36/36 + test_fsScoreCar 11/11; real run gate PASS |

### What each piece does (engineering summary)
- **Scoring (Step 1/1b).** `S = fsScoreCar(car, ctx, opts)`; fidelity `'legacy'` (reproduces the old robustPoints
  number exactly) or `'qss'` (one deterministic QSS solve). Context `FS2027_ctx_v2` (`buildScoringContext`) seals the
  course ensemble (50/50 real tier-A + generated), Tmin and Pmax, and is hashed (`scoringContextHash`, v2 hash
  d27a56708b74ac21). Default `TminSource 'FSAA26-CV'`: Tmin from the FSAA 2026 CV winners, transferred to each course
  by reference-car speed: `vWin(X) = vAnchor * vRef(X) / vRefPool`, `Tmin(X) = L(X) / vWin(X)` (`fsTminTransfer`),
  AX ratio 0.99. `'legacy-FSG26-scaled'` kept. Pmax from FSAA26 CV (`FSAA26_CV_Pmax.csv`: BP 75, Cost 100, Design 150,
  Skid 75, Accel 75, AX 100, Endurance 325, Efficiency 100); FS 2027 Table 1 values are the fallback. FSG26 EV Tmin is
  the "stretch" target. Analogy: the context is a sealed exam paper -- every car sits the same one, and its hash
  proves it. `fsScoreTimes(S.timesRaw, ctx)` reproduces the points of any score exactly.
- **Car spec (Step 3).** `car = buildCar('MR002F')` reads `car/specs/MR002F.m` (a flat list of path = value overrides on
  `carDefault`, plus hardpoint CSVs in `data/car/MR002F/`) and records a `specHash`. Replaces the old chain of
  sprint scripts that each patched the car. Naming: cars `MR###<letter>`; solves `F/R + number + letter + _reason`;
  lineage like git (main = MR002G, child of the frozen MR002F; children are generated by tools/specs/writeChildSpec).
- **Generator.** `generateRuleTrack` now has hairpins (150-200 deg turnarounds), <= 2 slaloms, FS 2027 D 6.1 / D 7.1
  80 m straights, width 3.0 m, `calibrate=false` default (courses are not tuned to the car), ruleset `'FS2027'`
  default with `'FSAE-legacy'` kept. All 16 feature statistics fall inside the real courses' p10-p90.
- **Track library.** `[tracks, w] = real_track_set(fullfile(root,'data','tracks'), 'endurance')`. Tiers A (scoring),
  B (half weight / sensitivity), X (not scoring: driverless loops, non-FS courses). See `data/tracks/README.md`.

## 4. Step 4: solveline (state at hand-off)
Files: `solveline/*` (`runSolveline`, `solvelineStages`, `stages/stageScore`, `stages/stageMonteCarlo`,
`stages/stageNotImplemented`, `runRecord{Create,Stage,Write,Read,Validate}`, `stageCache`, `submitJob`, `jobStatus`,
`cancelJob`, `worker/mrsolveWorker`, `slHeartbeatLoop`, `stopWorker`, helpers `sl*`), `tests/solveline/test_runSolveline.m`,
`tests/solveline/long/test_stageScore_MR002F.m`, `tests/solveline/toy/*`; `setup.m` excludes `runs/` and `jobs/` from
the path; `.gitignore` block "MRSolve Step 4".

Use: `[run, out] = runSolveline('MR002F', 'derive', struct('stages', {{'score'}}))`. Solvelines: derive | evaluate |
export | visualize. Each stage's output is cached by `code hash (stage file + deps) + input hash`, so a re-run with
unchanged code and inputs is a cache hit (< 60 s, fits one MCP call). Every run writes `runs/<id>/run.json`
(schema `mrsolve.run/1`, tracked in git so results are auditable). Long jobs go through the queue: `submitJob` ->
`mrsolveWorker` (persistent parpool, separate MATLAB) -> `jobStatus` -- this is the answer to the 60 s MCP limit.
Implemented stages: `score` (derive) and `monteCarlo` (evaluate); the others are `stageNotImplemented` stubs.

First verification (before the fix below): 26 pass, 0 fail, 1 incomplete (`testWorkerJobOnRealStage` needs
`data/scoring/FS2027_ctx_v2_legacyFSG26.mat`; now saved by the rerun job). It logged 33 onCleanup warnings:
`runSolveline`'s cleanup was a nested function reading `rec`, which MATLAB has already destroyed when the destructor
runs, so an abnormal exit would never have been marked `interrupted`. **Fixed**: the cleanup is now a local function
`markInterruptedOnExit(runDir, tRun)` that re-reads run.json from disk (every stage start/finish is a forced write, so
the disk copy is current). The same bug was in `mrsolveWorker`'s shutdown guard (shared `isShutDown`, `jobNow`,
`inflight`): **fixed** the same way -- local `workerAbnormalExit(d, wid, stopFile)` requeues this worker's jobs from
`jobs/running` and marks their runs interrupted (pool futures of an abnormal exit are not cancelled; their jobs re-run
from stage checkpoints). **Final verification: 27/27, zero onCleanup warnings** (`tests/results/step4_final.txt`).

Saved scoring contexts `data/scoring/FS2027_ctx_v2.mat` and `FS2027_ctx_v2_legacyFSG26.mat` (3 MB each) are
gitignored and regenerable: `saveScoringContext(buildScoringContext())` and
`saveScoringContext(buildScoringContext(struct('TminSource','legacy-FSG26-scaled')))` (~30 s each, run in the
background). Jobs reference contexts by name, so the worker needs them on disk.

Gap to close later: no test exercises the `interrupted` path (needs a stage that exits abnormally, e.g. a worker cancel).

## 5. Staged chunks
5.1 Features: INSTALLED (14 Nov, see update). 5.2 Dashboard: M0 + M1 installed (15 Nov); M2-M7 and the Statics app
remain. Design: `docs/refactor/dashboard_DESIGN.md`. Migration M0-M7: M0 foundation (RunStore, run.json reader,
shell), M1 Lap & events + Runs, M2 Robustness + Car/spec (decision impact, Monte Carlo, tornado), M3 Corners &
kinematics + Export/CAD, M4 Revisions, M5 Structure + Mass, M6 Setup + Aero map, M7 cut-over (old `FSAE_SimSuite.m`
app -> archive). Rule: pages only read run outputs, never solve. **Static-events app "MRSolve Statics"** (Business
Plan, Cost, Design per FS 2027) is §10 of that design.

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
- Level-2 driver-in-the-loop: later.
- FSAA endurance: > 23 laps (~22 km, winner 16.34 m/s); keep the ~1 km endurance lap target. (18 laps / 1222 m is FSG.)
- Default diff TBR, clutch-pack opt-in (14 Nov). Step 5: CFD factor distribution (mean 0.80), frame FE torsion,
  built-up unsprung, driver skill 0.95 (15 Nov).

## 7. Findings carried into Step 5 (deviation ledger)
- The old setup chain wrote 187 fields more than once (85 changed value). Status 15 Nov: ClA / aero map FIXED
  (L-S5-flatMap); torsion FIXED (749, L-S5-torsion); unsprung placeholder FIXED (built-up model); POSTX, gearbox and
  diff mass CLOSED after investigation (ledger "Queue triage"); rear upper leg RE-SCOPED to the inboard CV height
  question (open for the team).
- **Sim optimism:** MR002F maxed every dynamic event on FSAA26 CV scoring (575/575 capped). After the CFD factor and
  driver skill, MR002G is 559.2 capped (P10 534.9). Remaining causes: no TTC tyre data (tyre box next), whole-lap
  correlation to logged laps.

## 8. Next steps
1. Confirm state: `git log --oneline -10`, `git status --short` (expect only `Claude outputs/` untracked).
2. Tyre box as a Monte Carlo factor (tirePhysicalBox muY scale) -> MR002G P10/P50/P90 with tyre uncertainty.
3. monteCarlo stage view + dashboard M2 (Robustness page), then M3-M7 and the Statics app.
4. Inboard CV height from CAD -> bump / droop clearance sweep; rework stabilityIndexAtLimit (lock-state flips).
Later: level-2 driver in the loop; novel-concept model; logged-lap correlation.
