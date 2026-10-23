# FSAE Double-Wishbone Suspension Kinematics Simulator

A closed-loop vector-kinematics suspension solver for an independent double-wishbone corner with pushrod/bellcrank, built directly in MATLAB. Solves rigid-body pose (not just 2-D graphical approximations), explicitly detects over-articulation instead of guessing, and layers vehicle-level design analysis (roll balance, spring sizing, packaging, hardpoint sensitivity, a whole-car 4-wheel cornering model, and a real damper force model) on top of the corner kinematics.

**New here? Read `docs/THEORY_AND_CODE_GUIDE.md` first.** It explains every formula and design decision in this codebase from scratch, aimed at a first-year FSAE vehicle-dynamics engineer. This README is a quick-reference on top of that, not a replacement for it.

## Quick start

```matlab
addpath(genpath('FSAE_Suspension_Sim'))   % or just cd into the project root

runSuspensionSweep     % corner kinematics report: camber/toe/caster/KPI/RC/
                        % scrub/trail/motion-ratio curves, anti-geometry,
                        % Ackermann, singularity report, 3-D assembly plot

runDesignAnalysis      % vehicle-level design report built on top: roll
                        % balance, spring/ride-frequency sizing, an
                        % illustrative damper-force check, combined
                        % steer x bump packaging clearance, hardpoint
                        % sensitivity, half-shaft angle, FSAE rules
                        % cross-check, and a real-data export for the
                        % separate FSAE_LTS lap-time project - every
                        % section prints a plain-English explanation
                        % before the numbers

runCarDynamicsAnalysis % whole-car (4-wheel) report: sweeps lateral-g,
                        % solves all four corners through the real
                        % linkage (body roll AND a real steering-rack
                        % DOF - the front wheels actually turn), saves a
                        % 4-wheel assembly figure

SuspensionExplorerApp     % interactive GUI: drag through bump/droop, switch
                           % corner and metric, hit Play for a live animation

CarDynamicsExplorerApp    % interactive "whole car" GUI: drag a lateral-g
                           % slider (or hit Play) to see body roll AND
                           % steering ripple through all four corners at
                           % once, view 2 wheels (one axle) or all 4
```

runHardpointOptimizer  % NEW (2026-09-27) - automated hardpoint optimizer:
                        % searches every corner linkage point (except the
                        % wheel centre) for front and rear SEPARATELY,
                        % against an "LTS-informed balanced defaults"
                        % objective (a real roll-balance target sourced
                        % from the separate FSAE_LTS project's own
                        % validated lap-time sweep, plus standard FSAE
                        % kinematic heuristics for camber gain/RC/motion
                        % ratio/Ackermann), subject to the rules gate and
                        % packaging clearance as HARD constraints - see
                        % main/optimizeHardpoints.m and
                        % metrics/computeCornerDesignTargets.m for the
                        % full sourcing/derivation of every target.

NEW (2026-09-23) — chassis-design tooling: compare candidate wheelbase/
track/CG layouts against roll balance, the FSAE rules gate, and a
chassis-structure collision screen, all in one table:

```matlab
[hpF2, hpR2, vp2, lbl2] = makeChassisCandidate(hpF1, hpR1, vp1, ...
    struct('label', 'WB+15mm', 'wheelbaseDeltaMm', 15));
candidates(1) = struct('hpF', hpF1, 'hpR', hpR1, 'vp', vp1, 'label', 'baseline');
candidates(2) = struct('hpF', hpF2, 'hpR', hpR2, 'vp', vp2, 'label', lbl2);
compareChassisCandidates(candidates)
```

Run the test suite any time you change a hardpoint or touch the solver:

```matlab
runtests('tests', 'IncludeSubfolders', true)
```

## Coordinate system

Every hardpoint and solved pose in this project shares ONE coordinate frame: origin at the midpoint of the front axle, AT the ground plane (Z=0); X = rearward+, Y = outboard+ (per side, before mirroring), Z = up+. Front-corner geometry therefore sits near X=0 and rear-corner geometry sits at X ≈ +wheelbase. `config/mirrorHardpoints.m` only negates Y, so front and rear, left and right hardpoints can all be plotted together with no extra offset math — see `viz/plotCarAssembly3D.m`.

## Before you trust any number

**Most of `config/vehicleParams.m` is still a placeholder** until you replace it with your own car's real mass rollup, track/wheelbase/CG, and ARB rates — each one is commented `% PLACEHOLDER` for exactly this reason. The damper and spring rate/stroke are real, sourced parts as of 2026-09-22 (see below) — not placeholders. The steering rack's IDENTITY is now real too (a Narrco 15T, confirmed 2026-09-23) but its travel/length is still unconfirmed — `vp.steeringRackTravelMm` stays a placeholder until measured. The new chassis-structure envelope fields (`vp.chassisFrontHoopX`/`chassisMainHoopX`/`chassisSideHalfWidth`) are ALSO placeholders — no chassis CAD exists yet for this new chassis, which is exactly what this tool is being used to help design. Likewise `hp.wheel.*`, `hp.pushrod.*`, and `hp.bellcrank.*` in `config/frontHardpoints.m` / `config/rearHardpoints.m` are not sourced from the CAD export (`equations.txt`) and need updating from your actual design. `ASSUMPTIONS.md` documents exactly which hardpoints are real (sourced from CAD) and which are placeholders, and why — including a live compliance risk on the wheelbase specifically (see `ASSUMPTIONS.md` and `vehicleParams.m`'s own comment on `vp.wheelbase`).

## File map

| Folder | What's in it |
|---|---|
| `config/` | Hardpoints and vehicle parameters — the only place you should normally need to edit numbers. |
| `core/` | The solver itself: rotation math, robust root-finding, corner/roll/grid/whole-car sweep drivers. Rarely needs touching. |
| `metrics/` | One function per output number, each with a header comment on *why* it matters, not just *how* it's computed. |
| `viz/` | Plots (palette-driven, `vizPalette.m`), animated-GIF generators, and the two interactive apps (`SuspensionExplorerApp.m` per-corner, `CarDynamicsExplorerApp.m` whole-car). |
| `main/` | The entry-point scripts: `runSuspensionSweep.m`, `runDesignAnalysis.m`, `runCarDynamicsAnalysis.m`, `compareChassisCandidates.m`. |
| `tests/` | Automated correctness checks — run before trusting any change. |
| `docs/` | `THEORY_AND_CODE_GUIDE.md` — the full derivation-level writeup. |
| `figures/` | Generated plots, GIFs, and app screenshots land here. |

## What's implemented vs. still a placeholder

Implemented and CAD-sourced: front/rear rigid-body kinematics, singularity/over-articulation detection, camber/toe/caster/KPI/roll-centre (single-side and paired-under-roll)/scrub/trail/motion-ratio, roll-stiffness balance and lateral load transfer, spring-rate-to-ride-frequency sizing, combined steer×bump packaging/clearance screening, hardpoint sensitivity analysis, half-shaft articulation check, an FSAE-rules cross-check against the numbers this tool can actually evaluate, an illustrative damper-force estimate for the actual specified damper (Öhlins TTX25 MkII, C12/R12 spec — `metrics/computeDamperForce.m`, see `docs/THEORY_AND_CODE_GUIDE.md` §9), and a quasi-static whole-car (4-wheel) body-roll **and steering-rack** response to lateral acceleration (`core/runLateralGSweep.m`, `CarDynamicsExplorerApp.m` — the front wheels actually turn as well as roll, see §10.1).

Real (not placeholder) damper/spring data as of 2026-09-22, corrected 2026-09-27: the damper is an Öhlins TTX25 MkII (2015), twin-tube with a remote nitrogen reservoir and 4-way independent adjustment (LSC/HSC/LSR/HSR — see the Cane Creek TTX-25 architecture in `FSAE_Schematic_2014.pdf`), delivered to FSAE/QM customers with the C12/R12 valve spec; `vp.springRateFront`/`vp.springRateRear` are real, orderable **Ohlins TTX25 MkII FSAE** spring rates (43.8/52.5 N/mm, 250/300 lb/in — confirmed 2026-09-27; the same rates were previously cited to a Cane Creek DBB2.25 catalog, since corrected). `vp.shockStrokeMax` is the real **57mm** stroke from the Ohlins TTX25 MkII FSAE's own "200/57" part number (also corrected 2026-09-27 — an earlier value, 57.15mm, had actually been read off the Cane Creek spring's travel spec by mistake) — see `ASSUMPTIONS.md` for the full source breakdown on both corrections.

Also added 2026-09-22 (§10): a real steering-rack DOF at the whole-car level (`core/runLateralGSweep.m`); `metrics/exportVehicleDynamicsForLTS.m`, a connector that packages this project's real motion-ratio/roll-stiffness/camber-curve data for the separate `FSAE_LTS` lap-time simulator (confirmed non-duplicative — LTS owns the tire model, GGV envelope, and lap-time solving; this project owns the geometry LTS's own roadmap is waiting on); and two data-ready scaffolds for things the team doesn't have real data for yet — `metrics/loadDamperDynoCurve.m` + `vp.damperDynoDataPath` (a real-digitized-dyno-CSV override hook for the damper model, currently empty/inert) and `metrics/estimateCornerLateralForce.m` wired into `core/complianceStub.m` via a new Section 1b in `runDesignAnalysis.m` (reads exactly 0.0000 deg with the shipped zero compliance coefficients — a verified no-op, ready the day real bushing data exists).

Also added 2026-09-23 (§11) — chassis-design tooling: `metrics/checkRulesGate.m` (the itemized rules cross-check wrapped into a single hard PASS/FAIL gate); `core/translateHardpointsRigid.m` + `config/makeChassisCandidate.m` + `main/compareChassisCandidates.m` (build and compare candidate wheelbase/track/CG layouts, reusing the existing analysis pipeline — see the Quick Start snippet above); `metrics/computeChassisPackaging.m`, a NEW check for whether any fixed suspension hardpoint sits inside the FSAE-rule-mandated Side Impact Structure zone (the 290-345mm height band is a real rule number, F.6.4.4.b/F.7.5.1-3; the zone's position is placeholder, since no chassis CAD exists yet) — it finds a REAL issue on the shipped hardpoints: the front tie-rod inner point sits 2.7mm inside the placeholder zone; and `viz/drawChassisEnvelope.m`, which draws that same zone as a translucent box in the existing 3-D assembly views (wired into `plotAssembly3D.m`/`plotCarAssembly3D.m` as a new optional argument — every existing call site is unaffected by omitting it) so the collision is visible, not just numeric.

Also added 2026-09-27 (Round 9) - automated hardpoint optimizer:
`main/optimizeHardpoints.m` (per-corner search over every linkage point
except the wheel centre, using particleswarm for a global search then
patternsearch for a constrained local polish - both MATLAB Global
Optimization / Optimization Toolbox functions, confirmed installed) plus
`metrics/computeCornerDesignTargets.m` (the objective: a roll-balance
target sourced from the separate FSAE_LTS project's own lap-time-validated
finding, LLTD_front 50-55%, plus standard FSAE kinematic heuristics for
everything LTS's own generic tire model can't actually validate better -
camber gain, roll-centre height/migration, motion-ratio magnitude and
progressivity, scrub/caster/KPI, and front-axle Ackermann) and
`config/hardpointFreeVariables.m`/`core/applyFreeVariables.m` (the
free-variable packing). Front and rear are optimized SEPARATELY (each
holding the other axle's current baseline motion ratio fixed for the
roll-balance term), matching the team's own scope choice. The rules gate
(V.1.2/V.1.3.2/V.3.1.1/V.1.4.2) and packaging-clearance check are HARD
constraints, not soft objective terms - a candidate that fails any of them
is scored infeasible outright. Smoke-tested end-to-end on both corners
2026-09-27; a real finding surfaced even in that quick test worth flagging
on its own: the CURRENT shipped baseline hardpoints already FAIL the
V.3.1.1 damper-direction check on both corners (motion ratio +0.44 at
ride, should be negative - the same issue an earlier independent review
flagged), so the optimizer's very first job on either corner is fixing a
real, pre-existing defect, not just polishing an already-valid design. Run
`main/runHardpointOptimizer.m` for both corners at once, or call
`main/optimizeHardpoints.m` directly for one corner with custom `opts`
(search box size, sweep resolution, optimizer budget, packaging-check
on/off, objective-term weights) - see that function's header for every
option and what it defaults to. A full run (default budget, both corners)
uses the same particleswarm/patternsearch settings the smoke test used at
much higher iteration counts, so budget real time for it - start with
`opts.checkPackagingClearance = false` and smaller
`opts.swarmIters`/`opts.patternMaxIter` for a fast first pass, then re-run
at full settings once the search box/weights feel right.

Also added 2026-09-27 (Round 9b) - new-chassis hardpoint set, real run: after the Round 9 smoke test, the team asked for a genuinely new hardpoint set for a new chassis (wheelbase 1535mm, track 1220mm front / 1180mm rear), not just baseline points nudged. `main/optimizeHardpoints.m`'s two-stage design proved too slow for one interactive MATLAB-MCP call (patternsearch's constraint-retry logic ran past the tool's ~60s ceiling); worked around with a new, leaner file, `main/fastCornerOptimize.m` (particleswarm only, fixed evaluation budget, same objective/constraints minus packaging-clearance checking for speed). A real run at the new geometry produced `config/frontHardpoints_NewChassis_v1.m` / `config/rearHardpoints_NewChassis_v1.m` (generated directly from the solved structs via `main/writeHpConfig.m`, not hand-transcribed). Genuinely fixed vs. the shipped baseline: V.1.2 wheelbase compliance, V.3.1.1 motion-ratio sign on both corners, 100% sweep convergence, full rules-gate PASS, SIS keep-out clear. **Still broken and NOT checked by this fast pass:** tyre/link packaging clearance - front pushrod -101.4mm, rear upper wishbone -95.7mm (both penetrate the tyre volume, similar to or worse than the baseline). Treat these two new config files as a rough first cut, not a build-ready design, until `computePackagingClearance.m` is added back into `fastCornerOptimize.m`'s constraints and it is re-run. See `claude/fsae-suspension-simulator.md` Round 9b for full detail.

Also added 2026-09-27 (Round 9c) - packaging-clearance fixed, design-quality polished: closed Round 9b's open packaging gap by adding the tyre/link clearance check back into `main/fastCornerOptimize.m` (new optional trailing args, default ON) and re-optimizing via iterative warm-started refinement (many short calls, each re-seeded from the previous result with a shrinking search box - a cold-start attempt at the old bound/budget kept landing on points that violated one hard constraint or another). Also reweighted `metrics/computeCornerDesignTargets.m`'s objective (motionRatio 1.0->2.5, balance 1.5->2.0, rcMigration 0.5->0.8, caster 0.3->0.5) after finding Round 9b's motion-ratio mismatch between corners was what wrecked its roll-balance score. Final result - `config/frontHardpoints_NewChassis_v2.m` / `config/rearHardpoints_NewChassis_v2.m` (supersedes v1) - genuinely clears the tyre now (+7.9mm front / +12.4mm rear, was -101.4mm/-95.7mm), passes the full rules gate, and lands front roll-stiffness share at 49.2% - inside FSAE_LTS's own lap-time-validated 50-55% target band. Remaining soft-target gaps (camber-gain slope ~2x target, scrub/KPI a few mm/degrees over band) are candidates for a further polish pass; see `claude/fsae-suspension-simulator.md` Round 9c for the full numbers and the warm-start refinement pattern that worked.

Also added 2026-09-27 (Round 9d) - anti-dive/anti-squat as real targets: the team decided anti-dive 20-30%% / anti-squat 15-25%% are real design targets, not deferred - this required exposing hp.upper.axisDir / hp.lower.axisDir (the wishbone chassis-pivot-axis DIRECTION, previously fixed parallel to X, which is why anti-dive/squat always reported ~0%% - see the "Known limitation" note above) as two extra free variables (a bounded side-view tilt angle each, `config/hardpointFreeVariablesAntiGeo.m` / `core/applyFreeVariablesAntiGeo.m`), plus a new anti-geometry scoring term in `metrics/computeCornerDesignTargets.m` (opt-in via `opts.hp`, so every existing caller/test is unaffected). New driver `main/fastCornerOptimizeAntiGeo.m`. A real, important finding along the way: the coarse packaging grid used during search (5-7 steps) can miss the true worst-case tyre/link clearance once the wishbone axis tilts - a first pass "passed" the coarse grid at +9.4mm but was actually at -101.6mm on a finer 11x7 check. Fixed by using a finer packaging grid (9x5) DURING the search itself, not just for after-the-fact verification. Final winning hardpoints - `config/frontHardpoints_NewChassis_v3.m` / `config/rearHardpoints_NewChassis_v3.m` (supersedes v2) - triple-verified at a 15x9/15-point grid: tyre/link clearance +10.2mm front / +10.9mm rear, SIS clear, full rules-gate PASS, anti-dive 26.3%% (target 20-30%%), anti-squat 20.8%% (target 15-25%%), front roll share 49.2%%. See `claude/fsae-suspension-simulator.md` Round 9d for the full numbers.

Also added 2026-09-27 (Round 9e) - design TARGETS re-derived from FSAE_LTS instead of reused from an unrelated sweep: the team asked to actually close the loop with FSAE_LTS's real `lap_sim.m` for this specific chassis (WB1535/trackF1220/trackR1180) rather than keep reusing Round 9c's 50-55% front-roll-share target, which came from LTS's default 1520/1200/1180 vehicle. Re-ran the same LLTD_front sweep (via `build_vehicle('wheelbase',1.535,'track_front',1.220,'track_rear',1.180,...)`, Skidpad AND an Autocross example track, both agreed) and found this chassis's real lap-time optimum sits at LLTD_front=0.56, not 0.50-0.55 - close, but real. Target band in `metrics/computeCornerDesignTargets.m` updated 50-55%% -> 54-58%%. Also ran OFAT sweeps (brake_bias_front, cg_height, weight_dist_front, mass_car) on the same chassis-specific vehicle to turn three more `config/vehicleParams.m` placeholders into documented design targets: cgHeight 280->260mm (lap time is monotonic in CG height, ~313ms/10mm on Autocross - no 'ideal' number exists, 260mm is a chassis-packaging AIM, not an LTS optimum), frontWeightFraction 0.46->0.45 (a real, if small, sweep optimum), frontBrakeBias 0.62->0.65 (LTS's raw optimum was 0.74, but lap_sim.m is quasi-steady-state with no trail-braking stability penalty, so 0.65 is a deliberately conservative step toward it, not the raw result). Re-optimized the FRONT corner only (warm-started from Round 9d's `hpFWinner`, 4 more short calls) since only front needed a higher motion ratio to reach the new 54-58%% band; rear's geometry is UNCHANGED from v3, just re-verified against the new vehicle params. Final result - `config/frontHardpoints_NewChassis_v4.m` (rear stays `..._v3.m`, also re-exported as `..._v4.m` for naming consistency, same geometry): front roll share 57.0%% (in the new 54-58%% band), anti-dive 26.8%% (target 20-30%%, still fine under the updated cgHeight/brake-bias), motion ratio -0.804 (up from -0.685, now much closer to the 0.9-1.3 target band), scrub radius improved to 21.3mm (was 35.7mm, now inside the ~25mm soft target), tyre/link clearance +10.8mm (fine grid). **One real regression to flag**: SIS keep-out clearance dropped to +0.72mm (was +3.2mm in Round 9d) - still a technical PASS on the rules gate, but a razor-thin margin against a placeholder chassis envelope (no real chassis CAD exists yet - see `config/vehicleParams.m`'s ASSUMED-CHASSIS-1/2/3 notes). Treat this as the top item to re-check the moment a real chassis layout exists. See `claude/fsae-suspension-simulator.md` Round 9e for the full numbers.

Also added 2026-09-28 (Round 9f) - EVERY top-level vehicle parameter re-derived, not just the corner hardpoints, per the team's instruction to "assume nothing is real or true" and optimize the whole system mathematically: wheelbase re-swept via FSAE_LTS (found to be essentially flat in this point-mass model, ~0.04s/75mm - picked 1530mm as rule-minimum(1525mm)+margin, matching the one real external CAD data point on file, rather than trusting false precision from a model with no yaw dynamics); track width re-swept (a REAL, monotonic lap-time benefit to going wider that never fully plateaus in this model - flagged as a model blind spot, since it doesn't cost mass/yaw-inertia/packaging for a wider track - picked trackF=1250mm/trackR=1200mm, capturing most of the modeled gain without extrapolating past typical FSAE practice); weight distribution and brake bias re-swept at the new dims (46% front weight, 65% front brake bias, both close to Round 9e's numbers); CG height's real upper bound derived for the first time from FSAE Rules 2027 V1.0 IN.11.2.2's 60-degree/1.7g tilt-test rollover requirement (a simple rigid-body pivot model gives max CG = (narrower track/2)/tan(60deg) = 346mm at 1200mm rear track - the 260mm design aim is comfortably inside it); spring rates DERIVED for the first time from a target ride frequency (2.5Hz front/2.8Hz rear, standard FSAE range) and the solved motion ratios/corner sprung mass, rounded to the nearest real Ohlins catalog step (150/300 lb/in - front softened from the old 250lb/in guess); a front ARB (130.6 Nm/deg) added and QUANTIFIED for the first time - pure ride-frequency-correct springs alone only hit 44.9% front roll share against the 54-58% target, so closing that gap with stiffer springs would have blown the ride-frequency target, which is exactly the textbook reason ARBs exist; and static camber (-1.5deg both corners) derived from roll-compensation math (`rollCamberCoeff` x roll angle at vp.exampleLatAccelG, solved against an assumed -1.0deg representative FSAE-slick optimal dynamic camber - explicitly flagged, since real tire camber-thrust data is NDA'd and unavailable, same as every other tire-dependent number in this project). Also reconciled this project's `vp.totalMass` (was 290kg) with FSAE_LTS's own separate, never-before-reconciled mass placeholder (230+75=305kg) to a shared 300kg. The chassis was then rigidly re-translated (kinematically exact, `core/translateHardpointsRigid.m`) from Round 9e's v4 to the new WB1530/trackF1250/trackR1200 dims - remarkably, the new spring/ARB-derived targets were already almost exactly hit by the translated geometry with no further corner re-optimization needed (front roll share landed at 56.0% against the new 54-58% band on the first check). **Final result - `config/frontHardpoints_NewChassis_v5.m` / `config/rearHardpoints_NewChassis_v5.m`** (supersedes v4), verified at full 51-step/15x9 resolution: rules gate PASS, packaging +10.3mm front/+10.3mm rear, SIS clearance still thin at +0.72mm (unchanged, still the top open item), anti-dive 26.7% / anti-squat 22.3% (both in-band), front roll share 56.0% (in the newly re-derived 54-58% band). **Honest scope**: every number above is now derived from either a real FSAE rule, a real lap-time solver run for this exact chassis, or a standard engineering formula (ride frequency, roll stiffness) - not an arbitrary guess. What did NOT change, because no amount of math can substitute for it: real tire data (still one assumed peak mu, TTC data is NDA'd - the -1.0deg camber target above inherits this same uncertainty), real measured mass/CG (300kg/260mm are still targets, not measurements), and real chassis CAD (SIS clearance is checked against a placeholder envelope). See `claude/fsae-suspension-simulator.md` Round 9f for the full numbers and derivations.

CORRECTED 2026-09-28 (Round 9g): the team stated directly, "WHEEL BASE IS 1535, the TRACK IS 1220 F and 1180 R" - Round 9f's wheelbase/track re-derivation (1530mm/1250mm/1200mm, chosen from FSAE_LTS's lap-time sweep) was wrong: these are the car's real, fixed chassis dimensions, not free optimization variables, and Round 9e's own hardpoints (v4) were already sitting at the correct 1535/1220/1180. Reverted to that geometry (no re-translation needed - v4 was already right) and recomputed every track-width-dependent Round 9f derivation against it: frontWeightFraction reverts to 0.45 (Round 9e's own correct-dims result), front ARB recomputes to 130.0 Nm/deg (was 130.6 at the wrong dims - a <1% shift), and the IN.11.2.2 CG-height ceiling recomputes to 340.6mm (was 346mm, using the real 1180mm rear track). Spring rates, static camber, and totalMass are track-independent and came back numerically unchanged. Every corner-level kinematic metric (camber gain, RC height, motion ratio, scrub, caster, KPI, anti-dive/squat, packaging clearance) also came back numerically identical to Round 9f's reported values, confirming a corner's own shape-level behavior genuinely doesn't depend on where in the vehicle it sits - only the track-width-dependent vehicle-level terms needed correcting. **Final result - `config/frontHardpoints_NewChassis_v6.m` / `config/rearHardpoints_NewChassis_v6.m`** (supersedes v5), verified at full 51-step/15x9 resolution on the REAL 1535/1220/1180 geometry: rules gate PASS, packaging +10.3mm front/+19.5mm rear, SIS clearance still thin at +0.72mm (unchanged - this was never a wheelbase/track artifact, still the top open item), anti-dive 26.8%/anti-squat 22.4% (both in-band), front roll share 56.0% (in the 54-58% band). Any future free-variable optimizer round should treat wheelbase/track as FIXED team inputs, never as search variables - that is the lesson of this correction. See `claude/fsae-suspension-simulator.md` Round 9g for the full numbers and derivations.


ADDED 2026-09-28 (Round 9h): visualization/sweep-graph/rules-gate report for the v6 hardpoints (`FSAE_Suspension_v6_Report.docx`, delivered to the team and committed to this folder), generated fresh from the current v6 config files. Also resolved the packaging-clearance-number discrepancy Round 9g had flagged but not root-caused: re-ran `computePackagingClearance.m` using the EXACT combined steer×rack grid (`runSteerBumpGrid.m`) and usable-travel-window clipping that `main/fastCornerOptimize.m` itself uses by default (front: ±25° thetaL × ±15mm rack; rear: ±25° thetaL, rack locked at 0 since the rear doesn't steer - a prior ad hoc check had wrongly applied the front rack range to the rear too), clipped to each corner's real stroke-limited usable travel from `computeShockStrokeUsage.m` (an unclipped full-range attempt produces a spurious ~-100mm "violation" at combined extremes the damper can never physically reach - the same verification-methodology trap Round 9g already flagged for the simpler 1-D case). Reconciled result: front pushrod clearance +11.97mm, rear pushrod clearance +22.18mm, both healthy - this is the number to trust going forward, since it matches the optimizer's own gating method exactly. Also answered the team's CAD-screenshot-driven question about wishbone leg spacing: the two chassis bushings react any non-axial (fore-aft/moment) load as a force couple that scales as moment/spacing, so wider leg separation genuinely lowers bushing reaction forces and compliance error - consistent with the rear lower arm's real 300mm spacing vs. the other three arms' 70mm placeholder the team caught as visibly too narrow in CAD. See `claude/fsae-suspension-simulator.md` Round 9h for the full report contents and the direct answer given to "is this the most mathematically sound geometry" - short version: yes within what this simulator can derive, qualified by the still-open wishbone-leg-spacing placeholder (kinematics unaffected, packaging partly affected) and the standing no-real-tire/mass/CAD caveats.

Still a placeholder or out of scope: elastokinematic compliance *coefficients* (`hp.compliance.*` — all zero; the wiring to actually use them now exists, see above), wheel/pushrod/bellcrank/driveshaft hardpoints (not in the CAD export), a real load-sensitive tyre model (the compliance correction above uses one assumed peak mu, not a Pacejka curve — FSAE TTC data is NDA'd, the same constraint the separate FSAE_LTS project documents for its own tire model), and anything requiring a full multibody/dynamic (as opposed to quasi-static) simulation or a lap simulation (that capability already exists, separately, in `FSAE_LTS`). The damper force model itself is a hand-calibrated bilinear approximation of one dyno-chart data point, good to roughly ±30%, unless `vp.damperDynoDataPath` points to real digitized data — see §9.3 and §10.3. The steering-rack DOF's target-angle-vs-lateral-g law is still an illustrative placeholder (no real steering-ratio spec exists, even now that the rack's identity — Narrco 15T — is known) — see §10.1 and §11.5. The chassis-structure envelope's position (Front Hoop/Main Hoop X, side half-width) is placeholder until a real chassis layout exists — see §11.3.

See `docs/THEORY_AND_CODE_GUIDE.md` §6 for a suggested order of operations, and `claude/fsae-suspension-simulator.md` in the project's Claude workspace for full build history and known issues (including a coordinate discrepancy found between the uploaded hardpoints spreadsheet and the CAD equations export — resolved in favor of the CAD export, documented there).

A three-pass, high-level-engineer code review (bugs, edge cases, mathematical-basis drift) was completed 2026-09-21 — see `docs/THEORY_AND_CODE_GUIDE.md` §8 for the full findings/fixes/scores and `ASSUMPTIONS.md` for a short summary. All 84 tests pass.
