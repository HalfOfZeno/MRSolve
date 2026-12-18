# MR003 theory and methods (r0, 22 Nov 2026)

**Midnight Racing (RIT Dubai), FS Rules 2027 v1.0, car MR003 (spec MR003A).**

This document explains *why* the numbers in MR003 are what they are: the physics each model uses, the assumptions it makes, where the model lives in MRSolve or the CAD/cloud toolchain, how it was checked, and where the textbooks cover it. It is the companion to the operational handoffs (`C:\MR003_CAD\MR003_handoff_r2_22nov.md`, `MR003_master_handoff_r1.md`); it does not track status.

**How to read it.** Each topic follows the same pattern: *the idea* (usually with an analogy) → *governing equations* → *assumptions* → *in MRSolve / the CAD* (file and function names) → *validation done* → *textbooks*. Skip to the topic you need; §16 collects every validation in one table.

**Tags.** **[S]** sourced (rule, datasheet, file, textbook), **[C]** computed (by MRSolve, a named script, or in this document), **[A]** assumed (a judgement to be replaced). Frame utilizations carry the weld-basis tag *weld basis 305 assumed; T 3.2.4 180 MPa open*. Scores are quoted capped / uncapped / FSG on model B unless marked.

**Citations.** Textbooks are cited by author and chapter as they appear in the Project `Textbooks/` folder:
- Milliken & Milliken, *Race Car Vehicle Dynamics* (RCVD, SAE 1995);
- Guiggiani, *The Science of Vehicle Dynamics* (2nd ed., Springer 2018);
- Heißing & Ersoy, *Chassis Handbook* (Vieweg+Teubner 2011);
- Smith, *Tune to Win* (1978) and *Engineer to Win* (1984);
- Katz, *Race Car Aerodynamics* (Bentley 1995); Katz & Plotkin, *Low-Speed Aerodynamics* (2nd ed. 2001);
- Hucho, *Aerodynamics of Road Vehicles*;
- Shigley's *Mechanical Engineering Design* (Budynas & Nisbett, 10th ed.);
- EN 1993-1-8 (joints) and EN 1993-1-9 (fatigue).

Engine gas-dynamics references (Heywood; Blair) and the FE / statistics literature are named where used; they may not be in the Project folder.

**Caveat on chapter numbers.** This document was written from the laptop files without access to the textbook PDFs, so chapters are cited by topic and number from the standard editions. Check the number against the PDF before you quote it in a report.

---

## Contents
1. The one-car principle and the frames of reference
2. Tyres without TTC data
3. Load transfer, LLTD, roll stiffness and the anti-roll bar
4. Suspension kinematics
5. Springs, dampers and ride
6. The QSS lap simulator, the ggV envelope and the launch floor
7. FS 2027 scoring maths
8. Uncertainty: Monte Carlo, surrogates and sensitivity
9. Aerodynamics: aerofoils, wings, maps, ride height and CoP
10. Powertrain: restrictor, plenum, runners, exhaust, gearing, fuel
11. Structures: frame FE, torsion, utilization, welds, topology, plates, uprights, joints
12. Packaging and rules engineering
13. The CAD pipeline
14. Rendering and CFD-prep geometry
15. What is weakest (where to spend the next effort)
16. Validation register
17. Reference list

---

## 1. The one-car principle and the frames of reference

**The idea.** MRSolve keeps exactly one copy of every number about the car (`car` struct, `car/carDefault.m` or `buildCar(spec)`), one load-transfer function (`vd/four_corner_loads.m`), one kinematics solve (`car/carDerive.m`, cached by content hash) and one scorer (`scoring/fsScoreCar.m`). The lap sim and the kinematics code read the car through *adapters* (`build_vehicle`, `carVehicleParams`, `carToVp`) that hold no numbers. Think of it as a single ledger with many accountants: anyone may read it, but there is only one book, so two departments can never disagree about the wheelbase.

Every parameter carries a tag in `car/carRegistry.m`:
- REAL: measured, vendor or CAD data.
- DERIVED: computed from other inputs; don't hand-edit.
- TARGET: a design aim.
- PLACEHOLDER: a guess that must be replaced before it drives a decision.
- FIXED: team-set, never optimized.

That is the code-side twin of the [S]/[C]/[A] tags.

**Frames.**
- **Car frame:** origin at the front-axle centre on the ground; X rearward, Y left, Z up, mm. Hardpoints are left-corner; the right is the mirror Y → −Y.
- **SAE/ISO vehicle axes** (RCVD ch. 4; Guiggiani ch. 3) have X forward. MRSolve's X-rearward choice makes every station along the car a positive number, which is convenient for frame stations, at the cost of a sign flip when you compare with a textbook figure.
- **SolidWorks copies** are right-handed with Y_sw = −Y_car (`_rh` files, §13.3).
- **Signs:** SAE camber (negative = top of tyre inboard). Toe-out is positive (project convention). Lateral cases are a left turn.

---

## 2. Tyres without TTC data

**The idea.** The tyre is the only part of the car that touches the road, and every grip number in the lap sim flows from it. Without Tire Test Consortium data, MRSolve does not pretend to know the Hoosier R35B curve. It builds a *physically anchored prior* (a best guess with a stated uncertainty box) and designs so the decision holds across the box. An analogy: you don't know tomorrow's weather, so you pack for the forecast but check that the trip still works if it rains.

**Governing equations.**
- Pacejka Magic Formula (MF 5.2 form; `tires/tireForces.m`, `pacejka_fx.m`, `pacejka_fy.m`):

  F = D sin(C arctan(Bx − E(Bx − arctan Bx))), with x the slip angle α (lateral) or slip ratio κ (longitudinal).
  - D is the peak, μ(Fz)·Fz.
  - B is stiffness, C is shape, E is curvature.
  - BCD is the cornering stiffness at zero slip.
- **Load sensitivity** (why load transfer costs grip):

  μ(Fz) = μ0 [1 − s (Fz/Fz0 − 1)], floored at 0.05 (`tire_peak_forces.m`).

  Because μ falls with load, the pair of tyres on an axle makes less total force when load moves from the inner to the outer tyre. Picture two people sharing a load: the stronger one tires faster as you pile more on him.
- **Combined slip:** in the QSS solver this is applied at axle/vehicle level as a friction ellipse (`combined_ax_limit.m`, n = 2):

  ax,avail = ax,straight · √(1 − (ay/ay,max)²).

  The transient model uses the full MF combined-slip weighting.
- **Camber:** a camber-thrust and peak-μ term on the lateral limit (`tire_peak_forces(…, camber_deg)`, `camber_to_ground.m`, `camber_toward_turn.m`). This is why the kinematics' camber-to-ground in roll shows up in lap time.
- **Physical parameterization:** `tirePhysicalParams` / `tireFromPhysical` take physical knobs (peak μ_y, μ_x, load sensitivity, cornering stiffness, peak slip) and refit the MF coefficients. The MC and sensitivity stages perturb the physical knobs ('muY'), and every perturbed tyre is a consistent MF set.
- `tireValidity` clamps queries outside the fitted envelope and warns once per session.

**Assumptions.**
- The MR003 prior (`tire_params_prior`) is an asphalt-anchored Hoosier-class 13-inch set [A, physics-anchored; README "Designing without the data"].
- The robustness study found that **grip level moves the score by about ±120 points**, and nothing else in the tyre box moves it by more than 8 [C README]. So designs are compared by *ranking across the box* (`tyreRobustness`, `R.winRate`), never by absolute points.
- In the MR003 Monte Carlo, tyre grip is **held** at nominal (`tires.gripUncertainty.active = false`, the lead's decision of 15 Nov, "until TTC data arrive") [S e145]. The MC spread therefore *excludes* the largest uncertainty. Read it as "given the tyre".
- Tyre pressure is not modelled (12 psi hot, tune 10–14 psi [A, FSAE practice]).
- The thermal model exists but is OFF with placeholder numbers.
- Tyre vertical rate 135 N/mm [S setup sheet basis].

**Validation done.** `tireModelChecks` (MF identities, symmetry, peak location), `tireEnsemble` scenarios; the old guide's LTS acceptance tests. There is no correlation to real R35B data: that is the biggest open physics item in the suite.

**Textbooks.**
- RCVD ch. 2 (tyre behaviour: slip angle, load sensitivity, camber thrust, the friction circle) and ch. 14 (tyre data treatment, nondimensionalization).
- Guiggiani ch. 2 (mechanics of the wheel with tyre) and ch. 10–11 (brush and Magic Formula models).
- Smith, *Tune to Win* ch. 2 (tyres: the coefficient of friction falls with load, the tyre's view of the car).
- Heißing & Ersoy ch. 2 (tyre forces in driving dynamics).
- Pacejka, *Tire and Vehicle Dynamics* (the MF reference; not in the Project folder).

---

## 3. Load transfer, LLTD, roll stiffness and the anti-roll bar

### 3.1 Load transfer
**The idea.** Mass at the CG accelerating sideways is like a heavy backpack on a cyclist leaning into a turn: the higher the backpack, the harder it pushes down on the outside. Load transfer is set by mass, CG height, acceleration and track or wheelbase. The *springs and bars only choose which axle carries it*, not how much there is in total.

**Equations** (`vd/four_corner_loads.m`, the three-term Milliken form; lapsim guide §6):
- Static plus aero:

  Fz,f0 = Fz,f,static + F_down·CoP; Fz,r0 = Fz,r,static + F_down(1 − CoP).

  Here **CoP = the front-axle share of downforce**, the MRSolve convention, not a distance.
- Longitudinal: ΔFz,x = m·ax·h / L (front unloads under acceleration, loads under braking).
- Lateral, split into a geometric and an elastic part:
  - Roll axis height at the CG: h_ra = h_RCf + (h_RCr − h_RCf)(1 − w_f).
  - Geometric (through the links, instant, independent of springs): ΔFz,y,geo,f = Fz,f (ay/g) h_RCf / t_f, and likewise at the rear.
  - Elastic (through roll, reacted by springs and bars): ΔFz,y,el,f = LLTD_f · m·ay·(h − h_ra)/t_f, and with (1 − LLTD_f) at the rear.

  The outside tyre of each axle gains half its axle's transfer and the inside loses it; loads are floored at zero (wheel lift).
- **Assumption:** the elastic term uses total mass, not sprung mass. That slightly overstates the elastic share; unsprung mass is about 15–20 % of an FS car [S lapsim guide §6.3a]. `unsprungModel` / `applyUnsprungModel` carry the unsprung masses for the transient model and the loads.

### 3.2 LLTD and why it is the balance knob
LLTD_f (lateral load transfer distribution, front share) is the single highest-value number in the QSS model. Because μ falls with load, the axle carrying more than its share of load transfer saturates first:
- LLTD_f > front weight fraction → the front saturates first → understeer.
- LLTD_f < front weight fraction → oversteer.
(RCVD ch. 18; Smith *Tune to Win* ch. on load transfer.)

`build_ggv`'s `balance_indicator` tracks this. In the scorer the bars are chosen by `bestArbMMM` so that the yaw-moment diagram is trimmed at the limit (§6.3), so the scorer always drives a balanced car.

**Roll stiffness from springs:** K_φ,s = ½·k_w·t² per axle (k_w the wheel rate, t the track), in N·m/rad; ×π/180 for per degree. For MR003 [C e141]:
- wheel rates 51.8 / 45.2 N/mm, tracks 1.25 / 1.21 m → spring roll stiffness **706 / 578 N·m/deg**;
- with the scorer's bars 262 / 500 → total **968 / 1078 N·m/deg**;
- rigid-chassis LLTD_f from stiffness = 968 / 2046 = **0.473** [C, this doc].

**Roll gradient:** φ/ay = m_s·g·(h − h_ra) / (K_φf + K_φr). Low roll gradient protects aero platform and camber.

### 3.3 Chassis compliance and LLTD (why torsional stiffness matters)
**The idea.** The frame is a torsion spring between the two axles. If it is soft, the axle springs can't "talk" to each other: the front can't hand load to the rear through the chassis, and the LLTD drifts from the spring split toward the sprung-mass split. It is like steering a boat with a rubber tiller; the rudder (the bars) still works, but less of what you do with your hand arrives.

**Equations** (three-spring model; `vd/chassisComplianceLLTD.m`, enabled by a finite `car.chassis.torsionalStiffness_NmPerDeg`):
- With the roll moment M applied at front/rear in proportion to the sprung mass (front share a), and K_c the chassis stiffness:

  (K_f + K_c) φ_f − K_c φ_r = a M
  −K_c φ_f + (K_r + K_c) φ_r = (1 − a) M
  LLTD_f = K_f φ_f / M.

- As K_c → ∞, LLTD_f → K_f / (K_f + K_r). As K_c → 0, LLTD_f → a.
- MR003 numbers [C, this doc; K_f 968, K_r 1078, a 0.42]:

  | Chassis | LLTD_f |
  |---|---|
  | rigid | 0.473 |
  | K_c 925 (r6.3e welded braces) | 0.454 |
  | K_c 874 (bolted MH braces) | 0.454 |
  | K_c 500 | 0.446 |

  The chassis is only about 0.45× the total roll stiffness, so it already absorbs about 0.02 of the balance range. Going from welded to bolted braces costs almost nothing more (0.001). The bars can re-trim the balance; what you lose with a soft chassis is *authority* (each N·m/deg of bar buys less LLTD) and sharpness of response.
- The marginal-returns tool `marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', …)` finds where more stiffness stops paying. The MR003 decision to target about 800 N·m/deg came from that reasoning, and the frame mass goal of 25–28 kg [S lead] drove the light frame.
- Rule of thumb in the literature: chassis stiffness should be several times the roll-stiffness difference between the axles (Deakin et al., SAE 2000-01-3554; RCVD ch. 21 discusses frame stiffness and roll).

### 3.4 Anti-roll bar theory
**The idea.** A bar is a torsion spring that only works when the two wheels move differently. It adds roll stiffness without adding heave (ride) stiffness. That lets you set the balance (LLTD) and the roll gradient independently of the ride frequency and the aero platform.

**Equations** (ARB workstream `susp_r2\arb\` scripts `arbcore.py`, `arbsize.py`; MRSolve setup `car.setup.arb*`):
- **Bar torsional rate:** k_t = G·J/L_b, with J = π(D⁴ − d⁴)/32 for a tube.
- **Blade bending in series** (adjustable blades: stiffness changes with blade angle). The compliance form is

  1/k_total = 1/k_t + 2/k_blade(θ), k_blade = 3EI/ℓ³ at the effective lever, projected for skewed blades.
- **Roll stiffness at the wheels:** K_φ,ARB = k_t·(MR_ARB)²·(t²/ℓ_arm²)… In the code it is the bar rate × (angle of bar twist per radian of body roll)², with the motion ratio computed through travel from the actual linkage (rocker → drop link → blade). A velocity ratio squared appears because both force and displacement go through the lever (energy conservation: k_wheel = k_spring·MR²).
- **Stress:** τ = T·c/J in the bar; σ = M·c/I in the blade.
- **Sizing:** the blades see high stress at the soft setting (≈ 370 MPa at 1.5 g) [C trial sizing]. Spring steel or Q&T 4130 is needed (4130 per MMPDS Fty 517 MPa, G 75.8 GPa [S]).
- **Design load:** the max-lateral FE ggV case is 1.84 g (from the pickup Fy sum / m_s·g) [C], above the 1.5 g brief; stress is reported at both.

**Linkage quality criteria** (DE layout search, `search2.py`):
- **Transmission angle ≥ 45°** between drop link and blade/rocker arm. Below this the link pushes more along the arm than around it, and friction and rate non-linearity grow. It is the same reason you push a door near the handle and at right angles to it.
- **Rod-end misalignment ≤ 18°** against the HXAM-4T rating of 23° [S Pegasus 3064-4]. In the refined model only the *swing* component counts: the link-end pins are set at ride to the projection of the rotation axis onto the plane normal to the link, so static misalignment is zero and misalignment = |axis · link| × swing.
- **No falling rate** in roll or bump: a rising rate is stable; a falling rate makes the car feel like it gives up at the limit.
- **Clearance ≥ 5 mm** to everything swept [A, by analogy to T 2.6.4; no FS rule covers ARB parts]. The obstacle set includes the frame, tabs, wishbones, bodywork, feet of three drivers, pedals, steering r1d, engine, plenum, IE H2a and drivetrain. The rocker, damper and pushrod are swept per pose.
- **Range:** the scorer's rear optimum sat on its 500 N·m/deg search bound, so the hardware range must reach at least 750 [S PERF_001]. A bound-active optimum means the true optimum is outside the box: widen the box before trusting the number.

**Validation.** `kin2.json` reproduces MR 0.888 F05C / 1.016 RR5 at ride, matching the MRSolve setup sheet [C]. Kinematic roll centres by the contact-patch velocity method, F 46.8 / R 51.8 mm [C], against MRSolve's 52.1 / 48.0 [C e146]. They are different constructions (instant-centre vs velocity method), so expect a few mm.

**Textbooks.**
- RCVD ch. 16 (ride and roll rates; roll stiffness from springs and bars; the wheel-rate/MR² relation), ch. 18 (wheel loads and load-transfer distribution), ch. 23 (compliance, incl. frame).
- Guiggiani ch. 3 (load transfer; the role of roll centres and no-roll centres) and ch. 9 (handling with roll motion).
- Smith, *Tune to Win* chapters on springs and anti-roll bars.
- Heißing & Ersoy ch. 3 (stabilizers / anti-roll bars as chassis components).

---

## 4. Suspension kinematics

**The idea.** A double-wishbone corner is a spatial four-bar linkage. As the wheel moves, the upright pivots about the two ball joints, the tie rod pulls it round its kingpin axis, and every geometric quantity (camber, toe, roll centre) is a consequence of where the eight to ten hardpoints sit. MRSolve solves the closed loop exactly rather than using 2-D swing-arm approximations, because the 3-D effects (toe change, steer-bump coupling) are what bite.

**The solve** (`kinematics/core/`; guide `docs/kinematics_THEORY_AND_CODE_GUIDE.md` §1–3):
- Each wishbone rotates about its inboard axis (Rodrigues' rotation, `rodriguesMatrix.m`).
- Given the lower-arm angle (the travel input), the upper-arm angle is found so the ball-joint distance is preserved, and the upright's spin about the ball-joint line is found so the tie-rod length is preserved.
- Those are 1-D root finds (`robustFzero.m`: bracket scanning, an explicit "no solution" result rather than a silent wrong answer, continuation along a sweep to stay on the right branch).
- The ranked optimizer (`opt/ranked/solveCornerR.m`, `solveTravelR.m`) uses the same closed form. The steering-r1d and ARB workstreams re-implemented it in Python (`tromodel.py`, `arbcore.py`) and matched MRSolve (r1c reproduced: Ackermann 10.25 %, toe at +30 mm 0.745°, outer lock 23.36° [C]).

### 4.1 The quantities and their equations
- **Camber gain** dγ/dz (deg/mm) and **camber in roll**. The wheel's camber to the ground in roll is γ_g = γ_static + γ_kin(z) ± φ (body roll). A camber gain that partly cancels roll keeps the outside tyre upright (RCVD ch. 17; Smith ch. on geometry). Static camber MR003: **F −3.03° / R −1.58°** [S MRSolve kin_F/R_heave.csv at zero travel]. The upright r2 bearing bore is machined at this static camber.
- **Roll centre** (front view): intersect each side's instant centre (the wishbone lines, `swingArmLine2D`) with the line from that instant centre to the contact patch; the RC is where the two contact-patch lines cross (`computeRollCenterFV`). Under roll the two sides are asymmetric (`computeRollCenterPaired`, the mirroring sign derivation in the guide §5.1). MR003 RC at ride **F 52.1 / R 48.0 mm** [C e146]; the corner solves clamped RC into a band (commit 29fefb5). A higher RC means more geometric transfer (instant, no roll) and more jacking.
- **Bump steer** (toe vs wheel travel): the tie rod's outer point must move on the same arc as the upright's steering-arm point. It does that only when the tie rod's instant centre coincides with the wishbones' instant centre in side and front views (the classic graphical rule; RCVD ch. 19; Smith). MR003: bump steer RMS **F 0.321° / R 0.031°** over ±30 mm [C e146]; r1d 0.352° on the workstream model.
- **Ackermann:** percentage of the geometric ideal, Ack = (δ_i − δ_o)/(δ_i,ideal − δ_o) with ideal cot δ_o − cot δ_i = t/L. FS cars run partial Ackermann because at the limit the inner tyre is lightly loaded and its ideal slip angle differs (RCVD ch. 19; Guiggiani ch. 5, kinematics of cornering). MR003 keeps about **10 %** by the lead's decision (21 Nov); r1d gives **9.1 %** at full rack [C SUS_007].
- **Steering ratio and lock:** rack 101.65 mm per pinion rev [S NARRco]; r1d rack-to-wheel 0.869°/mm; handwheel ±95.6° at the ±27 mm stops; overall ≈ 3.96:1 [C]. Lock outer / inner **23.65 / 24.60°** at ride.
- **Turning diameter (D 1.1.10)** is the smallest circle the *whole vehicle* fits in, so it is measured at the outermost corner swept (the FW r4 endplate corner), not at the wheel. Result: 8.94 m ≤ 9 m (28 mm radius margin) [C]. The rule-feature track generator uses 9 m hairpins (D 11 features), and `rules/hairpinSteerNeed.m` gives the outer-wheel angle needed.
- **Anti-geometry:** anti-dive and anti-squat come from the side-view instant centre of the wheel carrier. Anti % = tan(θ_IC) / (h/L) × (brake or drive share) (RCVD ch. 17; Guiggiani ch. 3). They reduce pitch under braking or drive, which protects the aero platform (a 43 % front-wing loss under pitch has been reported in FS literature [S `Claude outputs\FS aero ranges and novel concepts.md`]). The cost is a harsher bump response and jacking. Computed in `kinematics/metrics/` (anti-geometry) and `hardpointFreeVariablesAntiGeo`.
- **Motion ratio:** MR = dx_damper/dz_wheel (velocity ratio, through travel). Wheel rate k_w = k_s·MR² (energy, RCVD ch. 16). MR003: **0.888 F05C / 1.016 RR5** at ride [C e146]. A rising MR gives a rising rate.
- **Rocker transmission angle:** the angle between pushrod and rocker arm (and rocker arm and damper) should stay near 90°, with a 45° floor in the ARB work [A design rule, standard linkage practice]. That keeps the force ratio steady and avoids the toggle (dead-centre) position.
- **Scrub radius, mechanical trail, kingpin inclination, caster:** from the kingpin axis (LBJ–UBJ line) to the contact patch (`kinematics/metrics`). They set steering feel and the self-aligning torque.
- **Half-shaft plunge and angle:** `chassis/halfShaftSweep.m`, `cvPosesR.m` against the RCV tripod limits.
- **Tie-rod elevation / rod-end angle:** NARRco T15 rack ends allow about 10° [S]. r1d needed about 10.5°, so the inner rod end became an HXAM-5T (22° maximum misalignment) [S Timken/Pegasus].

### 4.2 The ranked (lexicographic) optimizer
**The idea.** Instead of mashing every target into one weighted sum, the optimizer satisfies targets in order of the points they are worth, like a tiered exam: pass the steering-authority paper first, then improve bump steer *without failing it*, then camber gain, and so on. Each stage optimizes its own target under the constraint that every earlier target stays within its band.

**Where:** `opt/ranked/lexOptimize.m`, `seedCornerR` (generic seed), `rankedTargets` / `rankedParams`, `jointPolish`, `evaluateCornerR` (row order documented in the Project doc `Handoffs/MR003_MRSolve_session_handoff_r1.md` §3), `evaluateActuationR` (pushrod, rocker and damper placement for the lightest catalogue spring at the ride-frequency target), constraints `cornerConstraints` (from the frame stations: corner boxes, cockpit intrusion `cockpitIntrusionR`, tyre clearance `tyreClearanceR`). The stage order comes from `rankingStudy(V2)`, which measures what each geometry quantity is worth in event points on the actual car.

**Validation.** The r77/r78 corner solves reproduce under the frame-derived constraint set [S commit b2a4482]. The steer-sense bug was found and fixed in `67f1362`.

**Textbooks.**
- RCVD ch. 17 (suspension geometry: instant centres, roll centres, camber gain, anti-features) and ch. 19 (steering systems: Ackermann, bump steer, scrub, trail).
- Guiggiani ch. 3 (suspension first-order analysis, roll centres) and ch. 5 (kinematics of cornering).
- Heißing & Ersoy ch. 3 (wheel suspensions, kinematics and elastokinematics; steering).
- Smith, *Tune to Win* (suspension geometry chapter).

---

## 5. Springs, dampers and ride

**The idea.** Springs hold the car's attitude (ride height, and therefore aero) and set the ride frequency. Dampers decide how fast the car gets there, which is critical in transients. Ride frequency is a car's heartbeat: too slow and the aero platform wanders; too fast and the tyre skips over bumps.

**Equations.**
- Wheel rate k_w = k_s·MR²; ride rate in series with the tyre k_ride = k_w·k_t/(k_w + k_t).
- Natural frequency f = (1/2π)·√(k_ride/m_s,corner).
- MR003 [C e141]: springs 65.7 / 43.8 N/mm (375 / 250 lb/in [S]) → wheel rate 51.8 / 45.2 → ride rate 37.4 / 33.9 N/mm (tyre 135 N/mm) → **4.25 / 3.34 Hz**. The implied sprung corner masses are 52.4 / 77.0 kg [C, this doc, by inverting f]. That is consistent with a 42 % front share of the sprung mass.
- The "front springs ×1.5" ride-height package (master handoff r1 §6) came from dynamic floor clearance (T 2.2.1 at peak lap-sim loads, minima floor 6.3 / skid 6.4 / fences 8.2 mm [C]) plus packers at 25 mm wheel travel on all four corners.
- **Damping ratio** ζ = c/(2√(k·m)). Targets ζ_LS 0.675, ζ_HS 0.35 [C e141 setup sheet] are typical race-car choices: near-critical in low speed for platform control, softer in high speed for bump compliance (RCVD ch. 22; Smith).
- **Öhlins TTX25 MkII** force model: `kinematics/metrics/computeDamperForce.m`, built from the real dyno curves [S `_TTX25 MkII Dyno N vs mmps.pdf`, `TTX_25 Dyno_M.pdf`], digitized ±15 % [C]. Clicks: LS from closed, HS turns from open. `tuneDampers` picks clicks on the transient manoeuvres; the e141 setup sheet gives front LS 4 / HS 0.5 (rebound HS 3.5), rear LS 5 / HS 0 (rebound LS 4 / HS 2.5).
- **Spring catalogue:** `db_springs.pdf` [S]; `car/matchSprings.m`, `springSetupR`.

**Textbooks.** RCVD ch. 16 (ride rates, frequencies), ch. 21–22 (springs; dampers); Smith *Tune to Win* (springs and shocks); Heißing & Ersoy ch. 3 (springs and dampers).

---

## 6. The QSS lap simulator, the ggV envelope and the launch floor

### 6.1 Quasi-steady-state (QSS) lap simulation
**The idea.** At every metre of track the QSS asks a purely algebraic question: what is the fastest the car could be going here, given that it must also have been able to accelerate out of the corner behind and must be able to brake for the corner ahead? It is like planning a road trip with speed limits: you mark the limit at each bend, then work backwards from each bend to see where you must start braking, and forwards to see how quickly you can accelerate after it. The real speed is the lowest of the three.

**Algorithm** (`lapsim/lap_sim.m`; lapsim guide §10):
1. **Track** as curvature κ(s) (built segments, rule-feature generated courses `generateRuleTrack`, or GPS imports).
2. **Apex speeds:** v_apex(s) = the speed where the lateral demand v²κ equals ay,max(v) (`apex_speeds.m`, a fixed point because ay,max rises with v through downforce).
3. **Backward integration (braking):** from each apex backwards, v_{i−1}² = v_i² + 2·|ax,brake(v, ay)|·Δs, with ax from the friction ellipse at the local lateral demand (`backward_integration.m`).
4. **Forward integration (traction/engine):** v_{i+1}² = v_i² + 2·ax,drive·Δs, with ax limited by engine thrust through the gearbox, traction and the ellipse (`forward_integration.m`, `accel_ax_limit.m`).
5. v(s) = min(apex, backward, forward); time = ∫ ds/v.

- **Racing line** (optional, `computeRacingLine.m`): minimum curvature/time within the lane with a car-width margin (0.3 + width/2), a sparse linear solve with a ridge term (guide §11). All stored MR003 numbers are centreline numbers unless stated.
- **Driver:** `car.driver.skill` scales the envelope the driver uses (0.95 nominal [A, with ±0.025 uncertainty]). That is how "a human drives" enters the score.

### 6.2 The ggV envelope
**The idea.** The ggV is the car's "menu" at each speed: how much lateral g, acceleration g and braking g are available together. Speed matters because downforce grows with v², so the menu gets bigger as you go faster.

**Construction** (`build_ggv.m`, `build_ggv_surface.m`; guide §7):
- **Lateral limit at speed V:** iterate. Guess ay; compute aero (converged with ride height, §9.6), static + aero + transfer loads per corner (`four_corner_loads`), each tyre's μ(Fz, γ)·Fz, and the axle sums; the new ay = ΣFy/m. Repeat to a fixed point. It must be iterated because the loads depend on ay, and ay depends on the loads.
- **Forward acceleration:** the same loop with ΔFz,x, capped by the engine force at the speed (`wheel_force_at_speed`), the driven-axle traction, and the LSD (`lsdQssAxle`).
- **Braking:** front/rear tyre limits with the actual brake bias (not ideal bias; guide §13.3), capped by the hydraulic hardware (`brake_torque_capacity`, GP200, MC bores, pedal force).
- **Combined:** the simultaneous-load-transfer surface (`build_ggv_surface`) solves ax and ay together rather than via the ellipse, where enabled.

### 6.3 Yaw-moment calibration (MMM)
A point-mass envelope cannot know whether the car can *rotate* at its limit. The suite's answer:
- The Milliken Moment Method / yaw-moment diagram (`lapsim/transient/yawMomentDiagram.m`, `mmdOneSided`): sweep body slip β and steer δ, and find the maximum ay at which the yaw moment can still be trimmed to zero.
- `bestArbMMM` picks the bar pair (inside `ctx.barSearch.box_NmPerDeg`) that maximizes that trimmed ay at the calibration speeds.
- `ayCalibration` scales the QSS lateral limit to match it.

So a car with a poor balance is penalised even in the point-mass sim. The analogy: the QSS is a sprinter's top speed; the MMM checks the sprinter can also turn the corner without falling over.
(RCVD ch. 8, the Moment Method; Guiggiani ch. 7, handling of race cars.)

### 6.4 Gearing, shift points and the launch floor (model A vs model B)
- Engine torque (§10) → gearbox ratios (PC37 gearbox [S ledger]) × primary × final drive (13/52) × driveline efficiency → wheel force (`wheel_force_at_speed.m`, `gear_total_ratio`, `rpm_from_speed`, `shift_schedule`). The QSS picks the gear with the highest wheel force at each speed, which is why the shift points land near the limiter for a choked engine (upshifts at 13,500–14,400 rpm [C e141]): past the torque peak, power is nearly flat, and the next gear's force at the lower rpm is still lower.
- **The launch floor.** Below the speed where 1st gear's natural rpm falls under `launch_rpm`, the model holds the engine at `launch_rpm` by clutch slip, so the wheel force is the force at `launch_rpm`.
  - **Model A** (`launch_rpm_auto = true`): `launch_rpm` = the restricted-torque peak (11,101 rpm on d2). Every corner slower than the 1st-gear sync speed (47.5 km/h at 13/52) is driven as if the clutch were slipped at peak torque. That is not how a driver drives a hairpin.
  - **Model B** (22 Nov default, in `scoring/private/fsEventTimesQSS.m`): only Acceleration keeps the slip launch (a real standing start); the rolling events use `launch_rpm = min_usable_rpm + 1`, so the clutch is engaged above about 17 km/h.
  - The effect is shown in §7.4 and in `C:\MR003_CAD\closeout\MR003A_PERF_001_FloorGearingSetupFuel.md` §2. Model A inflated (d2) by −0.46 / −3.66 / −3.23 points [C e147]. It also made shorter gearing look better (more corners on the artificial floor). Under B the uncapped score is flat from 13/52 to 13/56: **keep 13/52**, carry 54T as the spare.
  - Partial in-corner slip at 6000 / 8000 rpm gives +0.56 / +1.29 uncapped over B [C], a bracket for what a skilled clutch or a launch-control map could be worth.
- **Analogy:** model A is a cyclist who can always pick the perfect gear for every hairpin with no time lost; model B makes him keep the gear he is in.

### 6.5 The 7-DOF transient model
`lapsim/transient/`: a two-track model with body yaw, roll, pitch, heave and four wheel spins; MF combined slip with relaxation; driveline and engine inertia; a preview driver (0.25 s, 1000°/s handwheel rate, 40 ms delay [A]). It is used for stability (step steer, slalom, trail-braking entry), damper tuning and the yaw-moment diagram, not for scoring (`'7dof'` scoring is not implemented). The MEX build is blocked by Windows Application Control, so it falls back to MATLAB code.

**Validation.** LTS acceptance tests (guide §1–10); `bfeTests`-style unit tests per module; `tests/lapsim/`; restricted-engine β = 1 sanity check (< 2 % of stock at low rpm); model B reproduces e147 (expected re-score 572.07 / 600.40 / 409.19, still to be confirmed by a MATLAB run).

**Textbooks.**
- RCVD ch. 1 (the problem; lap time as the objective), ch. 8 (MMM), ch. 18 (wheel loads).
- Guiggiani ch. 7 (handling of race cars, optimal lap concepts).
- OpenLAP / OpenTRACK documentation (the QSS method family; not in the Project folder).
- Smith, *Tune to Win* ch. 1 (lap time from cornering, braking and acceleration).

---

## 7. FS 2027 scoring maths

### 7.1 Dynamic events (D 9.1.1, Table 9)
**Equation** [S FS 2027 D 9.1.1]:

SCORE = (Pmax − Pmin)·((Tmax − Tteam)/(Tmax − Tmin))² + Pmin, with Tteam capped at Tmax.

| Event | Tmax | Pmin | Pmax (FS 2027 Table 1) | Pmax (FSAA 2026 handbook) |
|---|---|---|---|---|
| Acceleration | 1.7 Tmin | 0.05 Pmax | 50 | 75 |
| Skidpad | 1.35 Tmin | 0.05 Pmax | 50 | 75 |
| Autocross | 1.4 Tmin | 0.1 Pmax | 100 | 100 |
| Endurance | 1.5 Tmin | 0.1 Pmax | 250 | 325 |

[S FS 2027 Table 9; FSAA maxima from `fsScore2027` header, Endurance Pmin 32.5 confirmed against published FSAA results.]

**A 1.2.8** bounds each discipline: 0 ≤ P ≤ Pmax [S].

**The shape matters.** The score is quadratic in the time margin to Tmax.
- dP/dT = −2(Pmax − Pmin)(Tmax − T)/(Tmax − Tmin)².
- Near Tmin, a second is worth about 2(Pmax − Pmin)/((f − 1)·Tmin) points, where f = Tmax/Tmin. For endurance (f = 1.5, Pmax 325) that is 2 × 292.5/(0.5·Tmin) = 1170/Tmin points per second of *total* endurance time.
- The slope halves when you are halfway to Tmax. Fast teams gain the most per second, like a steep hill near the summit.

**Capped, uncapped, FSG.**
- `fsScore2027` deliberately evaluates the formula *without* the cap below Tmin, so an optimizer still sees gains beyond the benchmark (*uncapped*).
- The competition prediction applies A 1.2.8 (*capped*).
- *FSG* re-scores against the FSG 2026 (EV-only) winners as a stretch benchmark.
- MR003 is near the capped ceiling: the capped per-event P50 is [72.54, 75, 100, 325] [C e145]. So **engine and aero gains show mainly on the uncapped and FSG scales**, which is why all three are always quoted.

**Per-course scoring.** The FS2027_ctx_v2c context scores each autocross and endurance course against its own Tmin and weights them (`fsScoreTimes`, `perCourse`). The courses are real tier-A layouts plus rule-generated ones (D 11 / D 12 feature bands).

### 7.2 Efficiency (D 9.4)
[S FS 2027 D 9.4.1–9.4.2]:
- EF = T²·E, with T the uncorrected endurance driving time (s) and E the corrected fuel mass (kg).
- SCORE = Pmax((EFmax − EF)/(EFmax − EFmin))², EFmax = 2·EFmin, EF clamped to EFmax.

`fsEfficiency2027` reproduces FSAA 2026 CULS = 19.4 points [S validation]. Not in the MR003 totals (EFmin not in the context). Points against EFmin/EF_team: 0.8 → 56.3, 0.9 → 79.0 [C e141].

### 7.3 Statics
Business Plan, Cost and Manufacturing, and Engineering Design are not scored in MRSolve. The lead plans a separate app for them.

### 7.4 Exchange rates (how many points a lever is worth)
Central differences of `fsScoreCar` (`stageSensitivities`, bars frozen at the optimum unless 'free'):
- older MR003 values (guide only): −1.25 to −1.53 points/kg, −11.4 points/m² CdA, +16.6 points/m² ClA [S master handoff r1];
- aero endplate study: +0.87 points per +1 % car ClA, −0.18 per +1 % CdA, −1.09 per +0.02 CoP [S r3 validation];
- intake air 25 → 40 °C: −1.94 uncapped / −0.25 capped [S master handoff r1 §5A].

**Note:** an exchange rate is only meaningful with its setup assumption stated (Smith, *Engineer to Win* ch. 18 on design trade-offs; RCVD ch. 1). That is why the stage reports 'frozen' or 'free' bars.

**Textbooks.** FS Rules 2027 v1.0 (A 1.2.8, D 9, Tables 1 and 9). RCVD ch. 1 (performance objectives).

---

## 8. Uncertainty: Monte Carlo, surrogates and sensitivity

### 8.1 Why a surrogate
One `fsScoreCar` call takes about 120–130 s (bar search, grip calibration, every course) [S e145 timings]. A direct 20,000-sample Monte Carlo would take a month. The score is a smooth function of a few uncertain inputs *except* where the rules bend it (the A 1.2.8 caps, the efficiency formula), and those bends are in the points, not in the times. So MRSolve fits the **event times** and applies the rules exactly afterwards. The stage's own analogy: you don't crash-test every car off the line; you crash a planned few, fit how deformation scales, and check the fit against a test you left out.

### 8.2 The method (`solveline/stages/stageMonteCarlo.m`; MR003 shadow `runs\_dev\mhb\rad\mc_mr003_d2.m`)
1. **Design:** a face-centred central composite design (CCF) over the coded factors z ∈ [−1, 1]: 2^k corners + 2k face centres + 1 centre = 15 cars for k = 3 (`ccfDesign`). Each design point is a full `fsScoreCar`, with the bars re-optimized (the team re-tunes for the car it has).
2. **Surrogate:** each event time (accel, skidpad, each autocross course, each endurance lap, fuel per lap) is fitted with a full quadratic in z (`quadSurrogate`): y = b0 + Σ b_i z_i + Σ b_ij z_i z_j + Σ b_ii z_i². A CCF supports exactly this model.
3. **Gate:** leave-one-out (PRESS) prediction errors at every design point, *scored through the points formula*, must be ≤ 3 points on the uncapped total. MR003 d2: **0.38 points** [C e145].
4. **Sampling:** 20,000 seeded truncated-normal samples (`truncnormSample`, seed 1, inverse CDF on [lo, hi]); predicted times go through `fsScoreTimes`, so caps and per-course weights apply exactly.
5. **Variance share:** the variance of the capped total with one factor sampled and the others at their means, normalized. This is a *main-effect ranking*, not a Sobol index (interactions excluded).

**Factors (MR003)** [S e145]:
- CFD downforce factor 0.80 ± 0.10 on [0.6, 1.0]: the low-order aero is expected to over-predict, see §9.
- CdA factor 1 ± 0.075 on [0.85, 1.15]: there is no published CFD drag correlation error, so this is a numerical band [A].
- Driver skill 0.95 ± 0.025 on [0.90, 1.00] [A].
- Tyre grip held (§2).
- Factors are sampled independently (no evidence for a lift/drag error correlation; stated in the output).

**Result (d2, model A)** [C e145]:
- capped mean 566.85 (P10 552.17, P50 571.78, P90 573.14);
- uncapped mean 603.72, sd 27.04 (P10 567.93, P90 639.21);
- variance share (capped) driver 0.83, downforce 0.17, CdA 0.01.

**Reading it:**
- The capped distribution is skewed: it is pinned against the ceiling on the good side, with a long tail on the bad side.
- The driver dominates the capped score; the downforce dominates the uncapped spread.
- The **longest lever outside the car is driver training**, and inside it the aero correlation.

**The mcApply fix.** In the tracked path the CdA factor didn't reach the map-based aero (two designs differing only in CdA scored identically in e106). The shadow `mcApply` scales the map CdA tables, and a pre-test now scores the centre point at CdA lo and hi and aborts if they match (607.86 vs 600.17 uncapped in e145 [C]). The lesson: *every factor needs a "does it move the answer" test before you trust a Monte Carlo*.

### 8.3 Gaussian-process surrogates
**The idea.** A quadratic decides the shape of the answer before seeing the data. A GP only assumes smoothness, on a length scale it learns per factor. So a knee in one corner of the box (a tyre grip "cliff", the yaw-balance non-linearity in front weight fraction) does not bend the fit everywhere else.

**Equations** (Rasmussen & Williams 2006, ch. 2, 4, 5):
- y(z) = h(z)ᵀβ + f(z) + ε, with f ~ GP(0, k), a linear basis h, and noise ε ~ N(0, σ²).
- **ARD Matérn 5/2 kernel:** k(r) = σ_f²(1 + √5 r + 5r²/3)·exp(−√5 r), with r² = Σ (z_i − z_i')²/ℓ_i².
- **Prediction:** mean k_*ᵀ(K + σ²I)⁻¹(y − Hβ) + h_*ᵀβ.
- The fitted noise absorbs the small jumps of a re-optimized setup (the bar search hopping between near-equal optima, about 0.5 points).

**Where:**
- `util/stats/gpSurrogate.m` (one GP per response; LOO refit with the full-fit hyperparameters held, R&W §5.4.2);
- `sweep/gpSurface.m` (drop-in for `responseSurface`, hold-out R², RMSE and max error, then refit on all samples), used by the Step 6 layout-mass solve (`stageLayoutMass`, `adaptiveSurface`) because the calibrated points are not quadratic in the layout inputs;
- `fitrgp` (Statistics and Machine Learning Toolbox).

**Validation:** the hold-out statistics are stored with each surface (`G.R2hold` vs `G.R2quadHold`), so the GP has to beat the quadratic on held-out data.

### 8.4 Sensitivities, tornado and marginal returns
- **Central differences:** dP/dx ≈ (P(x+h) − P(x−h))/2h, second-order accurate and unbiased by curvature (`stageSensitivities`; levers and steps in the `stageSensitivities.m` header).
- **OFAT tornado:** `carSensitivity`.
- **Global:** `carGlobalSensitivity` (Latin hypercube, Sobol indices).
- **Marginal returns:** `marginalReturns`, `marginalReturnsRanked` plot points against the cost of a lever (kg, money) and find the knee where investment stops paying. Read it together with the MC and the tornado (the lead's requirement): a lever with a big tornado bar but a flat marginal curve beyond the current value is already "bought".

**Textbooks.** Rasmussen & Williams, *Gaussian Processes for Machine Learning* (2006). Montgomery, *Design and Analysis of Experiments* (CCF / response surfaces). Saltelli et al., *Global Sensitivity Analysis* (Sobol). RCVD ch. 1 (sensitivity as a design tool). None are confirmed in the Project folder.

## 9. Aerodynamics: aerofoils, wings, maps, ride height and CoP

**The idea.** A racing wing is an upside-down aircraft wing that trades a little drag for a lot of grip. At FS speeds (mean autocross speed about 15 m/s) every N of downforce is worth roughly μ N of extra tyre force, without adding mass. The design problem is to get the most downforce for the drag, put its centre where the balance wants it (CoP), and keep it steady as the car pitches, rolls and yaws. MR003 did this *low-order first*: panel and vortex-lattice methods with viscous corrections, cross-checked against AVL and the literature, then a CFD-ready geometry for the aero team. A useful mental model is a tailor working from measurements before the first fitting. The cut is right in proportion, but the fit (absolute ClA) is only confirmed when the customer (CFD/track) tries it on.

### 9.1 Aerofoil selection: the S1223 → FX74-CL5-140 blend
**The question.** FS wings run at low Reynolds number. A 137 mm flap at 15 m/s is Re ≈ 1.35 × 10⁵ [S `Claude outputs\FS aero ranges and novel concepts.md`, Kirchberger 2023]. At that Re the laminar separation bubble dominates, and high-lift sections behave very differently from their published high-Re data.

**Parents** [S Project doc `Research/Aero_design_workflow_for_MR_cars.md`]:
- **Selig S1223:** Cl,max > 2 at Re 2 × 10⁵, designed for low Re. Very aft-loaded and thin at the trailing edge.
- **E423** and **Wortmann FX74-CL5-140:** high-lift sections with more thickness and a gentler stall.

**Blending.** A blend is a convex combination of two aerofoils' coordinates at common cosine-spaced stations: y(x) = (1 − f)·y_A(x) + f·y_B(x). It is the INTE-equivalent of XFOIL's interpolation (`blends.py`). The blend fraction f is the design variable. The protocol per blend [S same doc]:
- PANE (repanel);
- TGAP to the as-built trailing-edge thickness required by T 2.4.1;
- polars at Re 1–5 × 10⁵ and at **Ncrit 5 and 9** (a dirty and a clean free stream; e^N transition);
- fractions 0 to 1.0, plus extrapolations 1.1–1.3.

**Metrics:**
- Cl,max at the *worst* Ncrit (design for the dirty day);
- Cl/Cd at the design Cl;
- Cm (it drives the mount and flap-actuator loads);
- stall margin (deg between the design and stall angles);
- maximum thickness (spar depth and stiffness, T 2.4.1 practice).

The main plane needs Cl tolerance and stall margin. The flaps want thinner sections with a good leading-edge radius (they live in the main's slot flow).

**Polars:** NeuralFoil (a neural-network surrogate of XFOIL-class viscous results) at the equivalent angle, Re, Ncrit and TE thickness.
- Check [S Project doc `MR002F/MR003_aero_toolchain_bundle.py.txt`]: NeuralFoil S1223 at Re 2 × 10⁵ gives Cl,max **2.253 (Ncrit 9) / 2.162 (Ncrit 5)**, against the Selig & Guglielmo measured ≈ 2.2.

**Result: f = 0.4 (40 % FX74-CL5-140)** [S same doc]:

| Role | Worst-Ncrit Cl,max S1223 → blend f 0.4 |
|---|---|
| FW main | 2.217 → **2.291** |
| RW main | 2.213 → **2.293** |
| Flap | 2.187 → **2.221** |

| Metric | S1223 → f 0.4 |
|---|---|
| Stall margin | 8.8° → **10.7°** |
| L/D at design Cl | 76 → **86** |
| t/c | 0.121 → **0.127** |

- **Why not further?** At f ≥ 0.6 the flaps lose Ncrit-9 Cl,max (2.169). The E423 blends lose Cl,max in every role [S].
- **The intuition:** the S1223 brings the low-Re lift; a share of the FX74's thicker, rounder leading edge buys stall margin and a little thickness, at no Cl,max cost up to about f 0.4. Think of it as blending a sprinter with a middle-distance runner: 60/40 keeps the start and adds stamina; 40/60 starts losing the start.

**Gap in the record:** the raw sweep logs (`blend_sweep.log`, `rw_sweep.json`, the polar files) were never saved. Only the code (in the toolchain bundle) and these summaries survive. **Regenerate them** when the aero toolchain is ported to MATLAB, and keep the outputs this time.

### 9.2 Multi-element wings: why slots work, and the rigging
**A. M. O. Smith's five high-lift effects** (Smith, *High-Lift Aerodynamics*, J. Aircraft 1975, summarized in `Research/Multi_element_wing_optimisation.md` [S]; Katz ch. on wings):
1. **Slat effect:** the upstream element's downwash lowers the downstream element's peak suction.
2. **Circulation effect:** the downstream element raises the upstream element's circulation, which is why a flap helps the main.
3. **Dumping effect:** the main's trailing edge sits in the high-velocity flap flow, so it dumps its boundary layer at a higher velocity and can recover more pressure.
4. **Off-surface pressure recovery:** the wake recovers pressure away from the wall.
5. **Fresh boundary layer** on each element.

The analogy: a relay race. Each runner (element) starts with fresh legs (a new boundary layer), and the hand-off zone (the slot) lets the next runner carry the baton (the pressure rise) further than one runner could.

**Rigging guidelines** [S `Research/Multi_element_wing_optimisation.md`]:
- gap 1.5–3 % c, overlap 1–3 % c, main 4–6°;
- FW flap 10–30° (final flap 25–50°);
- RW flap 1 20–30°, final 35–60° (CFD up to 70°);
- stall near an overall 25°. E423 three-element 29/70°; 28/60° best without stall.

**MR003 settings** [S aero map r3 geometry CSV, `aero_map_MR003_r3.zip`]:
- FW: chord 500 mm (57 / 43 % main/flap), span 1420 mm; flap holes **L 20° / M 24° / H 32°** on a pivot at 12 % flap chord (X −514.21, Z 163.20 at hFW0 90); cut-flap zone |Y| < 223.5 mm (the flap removed under the nose, the lead's fix for the nose-floor clash); r4 adds hole L at 28° in the car (`MR003A_AER_004_FrontWingHoleL`).
- RW: three elements, holes **M 8/24/46°**, **H 8/24/54°**; span 1384 mm between endplate inner faces; main LE X 1490.9, lowest point Z 760; endplates X 1470.9–2048, Z 710–1090.
- Rules boxes: T 8.2.1 (< 1100 high; FW endplate < 350), T 8.2.2 (RW endplate > 700), T 8.2.3 (RW TE limit X 2055.8 at the loaded radius), T 2.1.3 / T 2.1.4 keep-outs ahead of and behind the tyres [S r3 geometry CSV notes].

### 9.3 The low-order toolchain (Python, to be ported to MATLAB)
[S `MR002F/MR003_aero_toolchain_bundle.py.txt`; working copies on the build container `/home/claude/aero2/`, `aero_cad_r1/`; MRSolve side `aero/aeroVlmGround.m`, `aeroMapParts.m`, `runs\_dev\aero_r3\`, `aero_r4\`.]

| Module | What it does | Check |
|---|---|---|
| `panel2d.py` | 2-D linear-vortex panel method (Katz & Plotkin ch. 11), multi-element, ground by mirror image | NACA 0012 at 5°: Cl 0.6015 / 0.6026 / 0.6029 at 81 / 161 / 321 nodes (inviscid ≈ 0.60) |
| `blends.py` | aerofoil blending on common cosine stations + NeuralFoil polars at Ncrit 5 and 9, as-built TE | S1223 Cl,max 2.253 / 2.162 vs measured ≈ 2.2 |
| `section.py` | viscous multi-element section: each element's in-situ inviscid loading is mapped to an **equivalent isolated angle** by matching its pressure-recovery ratio U(0.9c)/U_max; NeuralFoil gives the viscous/inviscid ratio there; iterative **decambering** feeds the viscous loss back into the other elements' circulation (Smith's circulation and slat effects) | against published 2-D RANS (S1223-family 3-element 4/28/60°, Cl 3.43, Loução et al. 2022) it gives 2.36: conservative at high flap angles; at 25/45° closer (≈ 2.9). The first version (Cl equivalence) was rejected because it ignored the dumping effect |
| `vlm.py` | 3-D horseshoe vortex lattice with ground image and endplates | AR 5 flat plate: 4.01–4.08 /rad vs lifting-surface theory ≈ 3.9–4.0; span efficiency e 1.02–1.04 |
| `nlvlm.py` | nonlinear strip coupling: each strip's 2-D viscous polar drives a decambering correction of the VLM (arXiv 1501.04983 class) | reproduces the linear VLM with a linear polar (0.6271 vs 0.6272) |
| `wing3d.py`, `ge.py` | 3-D wing and ground-enhancement law E(h/c) | RW with 0.36 m endplates: 3.525 /rad vs Hoerner + Helmbold 3.61 |

**Method in one line:** inviscid in-situ loading (panels) → viscous correction per element at its equivalent isolated angle → viscous decambering coupled back → 3-D by nonlinear strip VLM with ground image and endplates → induced drag in the Trefftz plane.

**Known bias:** the slot dumping effect isn't credited, so the method is **conservative near stall** (2-D). In 3-D the opposite risk dominates: no wake, leakage, tyre wake or interference, so the 3-D numbers are **optimistic in situ**. Example: the best RW in the design box gave ClA 2.30 (total chord 0.76 m at 8/24/54°), flagged optimistic against published FS rear wings of 0.47–1.22 *in situ* [S toolchain bundle]. A 2-D Cl is only an upper bound: 3.43 in 2-D became 1.28 as a 3-D FS wing (Loução 2022) [S]. This is why the MC carries a CFD downforce factor of 0.80 ± 0.10.

### 9.4 The AVL cross-check
[S `MR003/aero/MR003_aero_avl_crosscheck_r0.md`; decks and logs on the laptop, `FSAE_SimSuite\runs\_dev\avl\`, 60 files (AVL 3.52).]

| Case | Ours | AVL |
|---|---|---|
| AR 5 flat, α 5°, CL | 0.3503 (8×20) / 0.3461 converged (16×60) | 0.3439 |
| CDi | 0.007699 / 0.007663 | 0.007614 |
| e | 1.015 / 0.995 | 0.989 |
| RW b 1.39, c 0.60, EP 0.36 m, 4 mm gap, in ground: CLα (/rad) | 3.525 / 3.336 (12×40) | 3.240 |
| same, no endplates | 2.943 / 2.843 | 2.799 |
| EP gap 0.5 / 20 mm | 3.721 / 3.190 | 3.497 / 2.983 |
| FW h/c 0.30, CDi | 0.003315 | 0.003313 |

- FW ground enhancement E(h/c) at h/c 0.24 / 0.30 / 0.40 / 0.60 / 1.0 / 2.0: ours 1.726 / 1.553 / 1.383 / 1.221 / 1.104 / 1.033; AVL 1.717 / 1.547 / 1.379 / 1.218 / 1.102 / 1.032.
- Yaw downforce ratio at 3° / 6°: 0.9970 / 0.9880 ours, 0.9970 / 0.9881 AVL.

**Conclusions** [S]:
- The ground law (h/c ≥ 0.24) is confirmed to 0.5 %.
- The default lattice over-predicts RW lift by 6 %, so rev A onward uses nc ≥ 10, ns ≥ 30.
- Induced drag is right; no factor needed.
- Endplate gap matters: 4 → 20 mm costs 8 %, 4 → 0 mm gains 13 %. This is why the endplate-to-element seal is a CAD detail worth getting right.
- Yaw costs about 1.2 % at 6°.
- AVL needs `COMPONENT 1` on every surface, or the endplates come out unloaded (a tool pitfall: the B_fn.txt log above shows the endplates at CL −0.0000).

### 9.5 Ground effect
**The idea.** Near the ground the air under the wing is squeezed and speeds up, so suction rises. Get too close and the boundary layer on the suction side separates and the force collapses. The ground is like a second wall in a nozzle: helpful until the passage is so narrow that the flow chokes and separates.
- **Image method:** the ground is modelled by a mirror-image wing (Katz ch. on ground effect; Katz & Plotkin).
- **Enhancement law** E(h/c), checked against AVL above.
- FW 2-D ground sweep: two-element peak at **h/c 0.06–0.07**, against Zerihan's measured 0.066–0.079 [S toolchain bundle; Zerihan & Zhang, J. Aircraft 2000]. Post-peak loss about 8 % at 0.7 h_pk [S].
- FS front wings sit at 40–60 mm, above the peak for a 350–450 mm chord, so they run on the enhancement side [S FS aero ranges doc].
- MR003's FW true static low point is **80 mm** (T 2.1.4: nothing ahead of the front tyres below 75 mm at static), with a family of maps over hFW0 80–100 (r3), 60–80 (r4).

### 9.6 Aero maps, ride-height sensitivity and the converged state
**Map format** (`aeroMapFamily(<index csv>)`, `aeroMapSelect(fam, cfg, hFW, fwHole, rwHole)`, `aeroMapFromTable`):
- each map is ClA, CdA, CoP (+ ClA_F, ClA_R, z_drag) on a front × rear ride-height grid (hF_mm, hR_mm);
- the family is a lookup over the choices left to MRSolve: configuration (full / front / wings), static front-wing height hFW0, and the flap holes L/M/H;
- `CoP` is the front-axle share of downforce and already includes the parts' drag pitching moment (convention 'cop'), so z_drag must not be applied on top;
- front-wing-only maps have a true front share above 1 (unclamped grid kept).

**Converged aero** (`aero/aero_converged.m`): at each speed V and longitudinal acceleration ax:
1. downforce compresses the suspension (`heave_travel`, the same travel the camber model uses, wheel rates and packers);
2. the lower ride heights change the coefficients (`aeroMap`);
3. iterate to a fixed point (four passes; contraction is fast because wheel rates are high).

The returned CoP goes into `veh.aero.CoP_front_frac`, so the load transfer and camber see the same split. This is how pitch under braking moves the balance in the lap sim. The guide warns that a 43 % FW loss under braking pitch moves the balance rearward exactly at turn-in [S FS aero ranges doc]. Hence the attention to anti-dive, front springs ×1.5 and the packers.

**Static references:** map reference hF 35 / hR 45 mm. On the raised MR003 car, true static FW height = h + 15.4 [S master handoff r1]. **The map family carries the old rev B undertray/body constants.** For like-for-like scores the wing parts are swapped into the BA1 body-aero car (`runs\_dev\mhb\rad\r3score.m`, `r4score.m`).

**Static (hF 35, hR 45) map values r3 vs rev B, full car, FW 90** [S `MR003_aero_r3_map_status.md`]:

| Map | r3 ClA / CdA / CoP | rev B |
|---|---|---|
| FMRM | 6.018 / 1.709 / 0.459 | 5.968 / 1.724 / 0.453 |
| FLRM | 5.890 / 1.599 / 0.443 | 5.526 / 1.512 / 0.389 |
| FHRH | 6.081 / 1.875 / 0.504 | 5.986 / 1.858 / 0.488 |

The car (d2) through the BA1 body-aero model: **ClA ≈ 7.89, CdA ≈ 2.13, CoP ≈ 0.44** [C, low fidelity, r4score / e133].

### 9.7 Centre of pressure and balance
**The idea.** If the downforce's centre sits ahead of the CG's share, the extra grip at speed goes mostly to the front and the car gets pointier as it goes faster. Behind, it gets lazier. For a balance that doesn't change with speed, the aero front share should be near the static front weight fraction (≈ 0.42) *after* allowing for the tyre load sensitivity and LLTD. That is the zero-ΔLLTD condition the yaw-moment calibration handles.
- MRSolve's CoP studies (`optimizeCoP`, `aero_cop_r0/r1.txt`, `scoringCop`) found forward CoP is a gain up to about **0.42 capped / 0.45 uncapped** [S master handoff r1]. The FW r4 holes trade CoP for ClA: fw.M CoP 0.448.
- CoP is the main reason the FW height is chosen from a family by MRSolve rather than fixed by the aero designer: the FW height is also set by the chassis pickups and ride-height package (the lead's 16 Nov decision).
- CoP migration with speed (≈ +8 points front from 50 to 80 km/h in one FS study, low confidence) and with yaw/steer is noted in the FS aero ranges doc. It is not modelled beyond the ride-height map and the 3°/6° yaw factors.

### 9.8 Body, floor and cooling aero (BA1)
- **Floor** (`aero/aeroFloor.m`, `aeroFloorDefaults`, `aeroFloorShape`, `aeroFloorRules`): a 1-D channel per lateral zone between floor and ground. Continuity uh = const; Bernoulli with an inlet loss and skin friction to the throat; diffuser recovery Cp_e − Cp_t = η(u_t² − u_e²) to the exit at base pressure Cp_b. Solved for the throat speed:

  u_t² = (1 − Cp_b) / (1 + λ − η(1 − (h_t/h_e)²)).

  - η and Cp_b are calibrated on Senior & Zhang's 17° bluff-body diffuser (Cp −2.15 / −2.33 / −2.60 at h/d 0.382 / 0.318 / 0.217; base −0.19) [S].
  - Force reduction below the max-downforce height h = 0.7·d·θ (Ruhrmann & Zhang 2003) [S].
  - Edge leakage and the spanwise load shape come from an inviscid VLM of the floor over a ground image (`aeroVlmGround`).
  - The floor is a ground-effect pump: the diffuser pulls air through the throat like a chimney draws air through a fireplace.
- **Body drag** (`aeroBodyDrag`, `aeroBodyDefaults`): a component CdA build-up (Hucho's component method: wheels, driver, frame and suspension members, bodywork).
- **Cooling** (`aeroCoolingCore`, `aeroCoolingDuct`, `aeroCoolingDesign`):
  - Heat rejection Q = ε·C_min·(T_coolant,in − T_air,in), with ε(NTU, C_r) for the core type and NTU = UA/C_min.
  - Duct momentum drag D = ṁ(V∞ − V_exit) plus the internal pressure loss.
  - MR003 Config A: twin 330 × 350 × 32 mm cores in series, SPAL 10" puller, pod inlet 0.0693 m² per side, exit 0.056 m², **25.17 kW** on the 9-course average, cooling CdA **0.0507 m²** [C e059 / rad_AB_r1].
  - Core Darcy/inertial coefficients for CFD are not in hand (supplier ΔP–velocity curve needed) [S CFD README].

### 9.9 Loads for the mounts
`structure/aeroMountLoads.m` (pitch-moment sign fixed 20 Nov). RW design for the S1 swan neck: 687 N downforce at 31.73 m/s, plus 159 N per side, combined with 3 g bump and 2.45 g braking [S structures_r2 PROGRESS]. FW: the F1 arm r3 carries the FW cantilever moment through a 60 mm bolt spacing (r2's M4 pair saw 5.9 kN against 4.2 kN ultimate) [C FRM_008].

### 9.10 Validation status and what CFD must answer
- **Done:** panel convergence; NeuralFoil vs measured S1223; VLM vs lifting-surface theory; nonlinear VLM vs linear; endplate CLα vs Hoerner/Helmbold; AVL cross-check (ground law to 0.5 %, induced drag); ground peak vs Zerihan; floor calibrated on Senior & Zhang.
- **Open:** absolute ClA in situ (wake, interference, separation, tyre wake). CFD geometry r1 is ready: `C:\MR003_CAD\cfd\README_MR003_CFD_r1.md` (§14.2) has 15 and 25 m/s, a ride-height sweep on the map grid, and yaw 3/6°. Report ClA, CdA, CoP, per-component forces and radiator mass flow, then re-centre `aero.cfdFactor`.

**Textbooks.**
- Katz, *Race Car Aerodynamics* (wings, multi-element wings, endplates and aspect ratio, ground effect, underbody and diffusers).
- Katz & Plotkin ch. 11–12 (panel methods), ch. on vortex lattice.
- Hucho (vehicle drag build-up, cooling drag).
- McBeath, *Competition Car Aerodynamics* (qualitative).
- Smith, *Tune to Win* (aero chapter: downforce and balance).
- Literature: Selig & Guglielmo 1997 (S1223); A. M. O. Smith 1975 (high-lift); Zerihan & Zhang 2000 (ground effect); Senior & Zhang 2001, Ruhrmann & Zhang 2003 (diffusers); Loução et al. 2022 (2-D vs 3-D FS wing).

---

## 10. Powertrain: restrictor, plenum, runners, exhaust, gearing, fuel

### 10.1 The restrictor: why a 20 mm hole caps the engine
**The idea.** CV 1.7.2 forces all intake air through a 20.0 mm throat [S]. Once the air there reaches the speed of sound, no amount of engine suction can pull more through: the throat is "choked". It's a turnstile at a stadium exit; past a certain crowd, the flow through it is fixed, however hard people push.

**Choked mass flow** (isentropic nozzle; Heywood App. C; Anderson, *Modern Compressible Flow* ch. 5):

ṁ* = Cd·A·p0·√(γ/(R·T0))·(2/(γ+1))^((γ+1)/(2(γ−1))).

- With γ 1.4, R 287, p0 101,325 Pa and A = π(0.01 m)²: **74.5 g/s at 25 °C, 72.7 g/s at 40 °C** (Cd 1) [C, this doc; matches master handoff r1].
- The critical pressure ratio p*/p0 = (2/(γ+1))^(γ/(γ−1)) = **0.528** [C].
- Hot air costs flow as 1/√T0. That is why intake air temperature is worth −1.94 uncapped points from 25 to 40 °C [S], and why the filter is fed cold air away from the radiator exit.

**MRSolve engine model** (`powertrain/engine/restrictor_model.m`, `engine_torque_restricted.m`, `engine_friction_torque.m`, `fit_restrictor_params.m`; lapsim guide §8.1):
- **Indicated torque from the stock dyno:** T_ind = T_stock + T_fric. `cbr600rr_dyno.csv`: Akrapovič SuperFlow chassis dyno, 2006 stock bike, 2,800–14,400 rpm, crank torque after a 0.92 bike drivetrain correction [S guide]. Origin details are not recorded in the Project.
- **Air demand** at manifold pressure p_m: ṁ_d = β·P_ind·isfc·AFR·(p_m/p0). β is the team intake+exhaust breathing relative to stock.
- **Venturi with diffuser recovery:** the throat pressure is below the manifold pressure. p_throat = p0 − (p0 − p_m)/(1 − η_rec).
- **Supply:** the subsonic isentropic formula, or ṁ* once p_throat/p0 ≤ 0.528, times a pulse factor for the pulsating 4-cylinder flow.
- **Equilibrium:** p_m solves pulse·supply(p_m) = demand(rpm, p_m) (`fzero`).
- **Torque:** from the delivered air, minus friction, minus the extra pumping work (p0 − p_m)·V_d/(4π).
- The old model (a hard ceiling at a lumped Cd 0.62) is kept behind `ep.legacy_restrictor_model` for reproducibility.

**Coefficients and their status:**
- Cd: ISO 9300 toroidal-throat nozzle, Cd = 0.9959 − 2.720·Re^−0.5 ≈ **0.990** at Re 2.6 × 10⁵ [S quoted from memory in the master handoff; **confirm in the standard**]. The model uses 0.97 [A].
- η_rec 0.85, pulse 0.92, β 0.86 [A placeholders]. β was fitted to a digitized restricted pull valid only at **4,200–9,600 rpm**, which does not overlap the lap band.
- Suite base: 66.2 kW at 12,950 rpm, choke onset about 13,050–13,250 rpm, 0.0665 kg/s [C].
- **Sensitivities (uncapped):** η_rec 0.85 → 0.70 / 0.90: −5.4 / +1.0; pulse 0.88 / 0.95: −3.8 / +1.8; Cd 0.97 → 0.99: +1.4; β 0.86 → 0.82: −4.5 [C]. These outweigh any runner-length change, so the **nozzle, the diffuser recovery and the intake air temperature are the long levers** on the engine side.
- **Upper-bound sanity check** [C/A, this doc]: 74.5 g/s air at AFR about 12.8 [A, rich for power] is 5.8 g/s fuel. At 44 MJ/kg [S, gasoline LHV] and brake efficiency about 0.28–0.30 [A], that is **72–77 kW**. The suite's 66 kW sits sensibly below that bound.

**Diffuser.** Downstream of the throat, a conical diffuser recovers dynamic head:
- ideal Cp,ideal = 1 − (A_t/A_e)²; the real recovery is η·Cp,ideal;
- the half-angle trades length against separation; 3–6° is the range FS restrictor CFD favours (Raj 2016: 4° best; Singhal 2013: 6°) [S master handoff r1 §5A];
- plenum r1: **4.5° half-angle × 139.8 mm, Ø20 → Ø42** (area ratio 4.41, Cp,ideal 0.949) [C plenum r1 note], on a 30° forward stack tilt chosen by a tilt × half-angle scan (`difscan.py`) for ≥ 20 mm clearance to the bellmouths and walls.
- η_rec has not been computed (needs 2-D axisymmetric CFD).

### 10.2 The plenum
**The idea.** The plenum is a lung between a narrow windpipe (the restrictor) and four hungry cylinders. It must be big enough that each cylinder's gulp doesn't drag the pressure down for the others, but small enough that the throttle responds.

**Equations:**
- **0-D filling and emptying:** dp_m/dt = (R·T/V)(ṁ_in(p_m) − Σ ṁ_cyl(t)).
- MRSolve's 0-D model gives the mean restrictor flow at **0.996 of steady at 1.2 L, 0.999 at 2 L, 1.000 at 4 L and above** [C master handoff r1]. Above about 2 L the volume buys no steady flow in 0-D. Its cost is throttle lag: refill about **91 ms at 6.0 L, 73 ms at 4.8 L** [C].
- **Helmholtz resonance:** the plenum with runners as necks resonates at f_H = (c/2π)·√(A/(L_eff·V)). Large plenums push it below the operating band.

**Decision.**
- 6.0 L net is reserved (Hamilton & Lee, SAE 2008-01-3007, 600 cc four with a 20 mm restrictor: gains continue beyond 8 × V_d [S]).
- A removable PVC-foam volume block (1.200 L) tests 4.8 vs 6.0 L [S plenum r1].
- OpenWAM (1-D gas dynamics) is to decide.

**Structure** (plenum r1 §3): panels as plates with all edges fixed (Roark Table 11.4 case 8), design suction −60 kPa (measured −40 kPa × 1.5, Cambridge FS) [S]; CFRP wet layup E 45 GPa, allowable 120 MPa [A]. Panel ratios to allowable 1.09–1.38 [C].

### 10.3 Intake runner tuning
**The idea.** When an intake valve closes, the moving air column slams to a stop and a pressure wave runs back up the runner. It reflects at the open bellmouth as a rarefaction, returns as compression, and if it arrives as the valve next opens (or just before it closes), it rams extra charge in. It is like pushing a child on a swing at the right moment in each cycle.

**Equations:**
- Organ-pipe / wave-action view: the round-trip time 2L/c must match a fraction of the cycle.
- Helmholtz view per cylinder: N_tune ∝ (c/K)·√(A/(L·V_cyl,eff)), with K the order of the tuning (2.0–2.2 used; Engelman's correlation, as in the master handoff).
- MR003: runners Ø38.6 × **200 mm** (reserve 230) tune **10,552–11,608 rpm**; 230 mm tunes 10,032–11,035; 150 mm tunes 11,636–12,800 [C, K 2.0–2.2, port 70 ± 20 mm, c at 40 °C] [S master handoff r1 §5A].
- **Why shorter than published CBR600RR runners (250–300 mm):** those tune for 5,000–11,000 rpm, but MRSolve's lap sim spends full throttle at 10,250–14,250 rpm (mean 11,434 AX, 11,682 END) [C]. Tune for where the car actually lives, like choosing tyres for the track, not the brochure.
- Lap-sim effect of the tuned set: 53.5 → 57.4 N·m at 11,000 rpm; **+2.03 uncapped, +0.04 capped, +1.48 FSG** [C].
- Bellmouths: elliptical, about 10 mm lip, 20 mm protrusion into the plenum (smooth entry, lower loss, a defined acoustic open end).
- Top-entry stack gives the most even cylinder-to-cylinder flow (Claywell et al.) [S].

### 10.4 Exhaust wave tuning
**The idea.** The exhaust does the swing trick in reverse. The blowdown pulse travels to the collector, reflects as a suction wave, and if it returns during valve overlap it scavenges the cylinder.

**Equations:**
- **Bell's primary length:** P = 850·(180 + EVO)/N − 3 (inches; EVO in ° BBDC). At EVO 40°, 345 mm → N = **11,277 rpm** [C, this doc reproduces 345.0 mm]. ±5 mm costs nothing; ±10 mm at most about 0.1 points [C].
- **Junction reflection** (linear acoustics): at an area change the reflection coefficient is R = (A1 − A2)/(A1 + A2) for the pressure wave in pipe 1. 4-2-1 (pairs 1-4 and 2-3, which fire 360° apart in order 1-2-4-3) gives −0.41 / −0.40 at two speeds; 4-1 gives one stronger −0.66 [C].
- **MR003 H2/H2a:**
  - primaries 38.1 × 0.9 SS304, ≈ 345 mm; secondaries 44.45, ≈ 95 mm (2nd reflection ≈ 9,230 rpm, below the band); collector 50.8;
  - slip joint at (1240.9, −178.0, 227.0) decoupling engine-fixed headers from the frame-hung tail;
  - tail 842 mm to a transverse 125 × 300 can behind the rear bay;
  - mandrel bends at 1.5 D;
  - the H2 tail moved the 3rd-order reflection to about 9,520 rpm, outside the lap band. The tail effect's sign is unknown (no tail term in the model): OpenWAM.
- **Heat shield** (CV 3.1.3; 1-D heat model `shield_heat2.py`, pipe wall 550 °C [A], ambient 35 °C):
  - a vented two-layer shield (polished Al reflector + perforated guard) runs at **44 °C**, under the 55 °C / 10 s touch limit (BS EN 13202) [S/C];
  - sealed, it runs at 100–107 °C and fails;
  - ventilation, not gap size, is what matters: convection carries the heat away like a chimney, and a sealed box just cooks.
- **Rules:** T 2.1.3 rear keep-out margin 28.9 mm (H2a); CV 3.1.2 outlet ≤ 450 mm behind the rear axle and ≤ 600 mm high (margins 68.4 / 110.8 mm H2a) [S IE_002].

### 10.5 Gearing and the launch floor
See §6.4.
- **Final drive choice:** the QSS sweep (e140, model A) peaked at 13/52; under model B (e147) 13/52 stays best on capped (+0.18 over 13/54) and uncapped (+0.02); FSG prefers 13/56 by +0.12 [C]. Top speed at redline 149.8 km/h at 13/52 [C].
- **Theory:** short gearing raises wheel force at low speed (corner exits) and costs top speed and an extra shift. With a choked engine the power curve is flat near the top, so the optimum is broad. Never choose gearing on model A: the artificial floor rewards short ratios.

### 10.6 Fuel
- `fuelModelSI`: fuel = ∫ BSFC·P dt over the endurance trace, BSFC field 400 g/kWh [A, uncalibrated until MaxxECU logs], ρ 0.745 kg/L [S/A].
- MR003: 3.87 L weighted over 11 courses, **4.20 L worst** (stage1i_gen2, 22 laps), FSG 2023 layout 3.80 L [C e141]. Endurance about 22 km [S FS 2027 D 7.1.3].
- Fuel scales linearly with BSFC, so the tank is sized on the worst course (usable ≥ 5.07 L, FUEL_001) with a BSFC break-even.

**Textbooks.**
- Heywood, *Internal Combustion Engine Fundamentals* (ch. 6–7 gas exchange and intake/exhaust flow; App. C compressible flow through a restriction).
- Blair, *Design and Simulation of Four-Stroke Engines* (wave action, tuning).
- Smith, *Tune to Win* / *Engineer to Win* (gearing; exhaust practice).
- RCVD ch. 20 (driveline).
- ISO 9300 (critical-flow venturi nozzles; not in the Project folder).
- Roark's *Formulas for Stress and Strain* (plates).

## 11. Structures: frame FE, torsion, utilization, welds, topology, plates, uprights, joints

### 11.1 The frame as a space frame of beams
**The idea.** A tube frame is a 3-D truss that is welded, so its joints also carry bending. Triangulated bays carry loads mostly as axial force (stiff and light); an untriangulated bay has to bend its tubes (soft and heavy). The design rule "pickups on nodes, bays triangulated" is the structural version of "carry the shopping in a backpack, not at arm's length".

**Governing equations** (`structure/bfe/bfeElement.m`, `bfeBuild`, `bfeSolveStatic`, `bfeSolveTorsion`):
- The 12-DOF 3-D Euler–Bernoulli beam: axial EA/L, torsion GJ/L, two Hermite bending planes 12EI/L³ etc.; rotated to global axes with T = diag(λ, λ, λ, λ).
- Round tube: A = π/4(D² − d²), I = π/64(D⁴ − d⁴), J = 2I.
- Assembly K·u = F. End releases by static condensation, k' = k − kC(CᵀkC)⁻¹Cᵀk (`mhbRelease.m`). This models pinned engine bosses, ball-jointed bolted braces and the pin-pin rack housing.
- A cubic Hermite beam is *exact* for end-loaded members, so no mesh refinement is needed for a node-loaded frame [S/C FRM_007 §4].

**Torsional stiffness** (`runs\_dev\mhb\mhbTorsion.m`, `structure/frameTorsionFE.m`):
- A 1000 N·m couple is applied as vertical forces on the suspension host-node pairs (front PL, PU, F7, F8; rear CL, CU, PB, PM, opposite sense). The model is free-free with only a 3-2-1 rigid-body restraint (M1_L xyz, M1_R xz, PB_L z), whose reactions are ≈ 0.
- **K = T²/(2U) = T/Δθ**, with Δθ the force-weighted mean of the front-minus-rear pair rolls (uz,L − uz,R)/(yL − yR).
- **Why free-free:** a test that clamps the rear pickups over-constrains the rear bay and over-reads K by 27–37 % [S `mhbFrameFE.m` note on MR004].
- **Where the stiffness comes from** (strain-energy split, r6.3e engine in): 40 % axial / 41 % bending / 19 % torsion. The biggest shares are the side-bay diagonals F8–M1 (8.0 % each), the FH braces BT–FB (5.4 %), the lower rails F1–FL1 (4.2 %) and the FBHS BT–F8 (4.1 %) [C FRM_007]. The engine adds about 86 N·m/deg (+10 %), and that depends mostly on the boss joints (pinned vs welded ±5 %), not on the block stiffness (±0.5 %).
- **Results:** r6.3e **925.3 / 839.6 N·m/deg** (engine in / out) [C e062]; r6.3g6 922.7 / 837.1 [C FRM_008]; bolted MH braces modelled as ball-jointed: −5.6 % / −4.8 % [C].
- **Limits:** rigid centre-line joints and no joint offsets. Tube ovalization at real joints lowers K; finite joint size raises it. Only a physical twist test settles the absolute value. Report it as "925 welded braces / ≈ 874 removable" until the brace joint is designed.

**Inertia relief** (`mhbStrength.m`):
- A car in a corner is not bolted to anything: the applied pickup loads are balanced by the car's own inertia.
- Solve the 6×6 rigid-body equations [M, −m c×; m c×, J_O]·[a; α] = [ΣF; ΣM] for the rigid-body accelerations, then add −m_i(a + α × r_i) at every node. The 3-2-1 supports then carry essentially nothing (7 × 10⁻⁹ N in the check) [C].
- **The 22 Nov bug:** 53.1 kg of engine *stand-in tube* mass was lumped onto the bosses (the zeroing used `role` instead of `cls`). The resultant is unchanged, but the distribution moves; fixed, F1_R–FL1_R goes 0.959 → **0.970** [C FRM_007 §6.3]. A good reminder that stand-in members are mathematical scaffolding, not mass.

**Load cases** (`structure/frameLoadCasesFE.m`; 14 cases):
- 6 lap-sim ggV peaks (max lateral, max braking, combined braking + lateral on the friction ellipse at 45°, traction…), each as the inner and outer wheel;
- 8 one-wheel design cases (3 g bump; 3 g + 2 g curb);
- pickup forces at the host nodes with the tab-offset moment, plus chain pull.
- Combined braking + lateral governs 70 of 110 members [C].
- The lead's view that the loads are over-assumed is recorded; revisit after the freeze with the damage-tolerant design basis (§11.8).

### 11.2 Utilization, the gusset credit and buckling
- **Stress:** σ_VM = √((|N|/A + M·c/I)² + 3τ²), τ = T·c/J, c = D/2 (no transverse shear: adding 2V/A changes U by < 0.3 % [C]).
- **Allowable:** Sy 305 MPa ÷ 1.5 (recurring ggV cases, 203.3 MPa) or ÷ 1.15 (rare design cases, 265.2 MPa) [S `mhbR63e2.m`, the MR003 criterion]. The factors follow the lead's design basis (successful-team practice and EN 1993 partial factors); they are judgement values of the design basis, and were documented as such in the MR005 basis.
- **Gusset credit** (`bfeGussetCredit.m`): the bending moment varies linearly along a member between its end moments. A gusset of length g moves the critical section to min(80 mm, L/2) from the node, where the moment is lower. U at the node end is reported as `util` to mark the hot ends that need gussets. The r6.3e worst member F1_R–FL1_R is U_node 1.078 → **U_tip 0.959** [C]; 17 members are > 1 at a node and all ≤ 1 at the gusset tip; 0 FAIL [C].
  - Analogy: a gusset is a splint on a finger joint. The bone still bends, but the peak moves out of the joint to where the bone is whole.
- **Buckling:** Euler P_cr = π²EI/(K·L)², K 0.8 (partially restrained welded ends [A, standard frame practice]), SF 2 on the unfactored compression. L is the run between brace points (collinear 2-element nodes merged, `bucklingLengths`). Worst r6.3e: F1_L–F1_R (19.05 × 0.889) at **0.239** [C].
- **Analogy for K:** a column with welded ends is a ruler held firmly in two fists. It buckles in a shorter wave than one balanced on two fingertips (K = 1).

### 11.3 The weld basis (T 3.2.4): the biggest open structural question
[S FS 2027 T 3.2.4]: the SES must use E 200 GPa, Sy **305 MPa**, Su 365 MPa for *non-welded continuous* material, and Sy **180 MPa**, Su 300 MPa for *welded, discontinuous material such as joint calculations*.

**The argument.**
- The MRSolve criterion checks the gusset-tip section, 80 mm from the node. That section sits in continuous parent tube outside the weld and its heat-affected zone, so 305 MPa is defensible *for the rule-check member stress*.
- But the node end itself is a welded joint, and there the 180 MPa basis applies. At 180 MPa, **21 members exceed 1, worst 1.63** (F1_R–FL1_R) [C FRM_007].
- What the gussets really do is take the weld out of the peak-moment section. Whether the gusset weld (and the tube-to-tube weld under it) passes at 180 MPa is exactly what a joint calculation must show.

**The lead's decision (21 Nov):** 305 assumed, flagged. **Resolution paths:**
1. An FS rules question on how T 3.2.4 applies to gusseted joints.
2. Joint-level checks (weld throat stress with the gusset load path; EN 1993-1-8 §4 directional method for fillet welds).
3. Upsizing the 21 members where 180 governs.
4. Normalized 4130 with a post-weld procedure (alternative material, T 3.4 documentation).

Every utilization carries the tag until this is closed.

### 11.4 SES and Table 2
`rules/sesTubeCheck.m` checks each primary member against Table 2 [S FS 2027 T 3.2.1]:

| Member group | Min wall | Min A | Min I |
|---|---|---|---|
| Main and front hoops, shoulder harness bar | 2.0 mm | 173 mm² | 11,320 mm⁴ |
| Impact structure, front bulkhead, roll hoop bracing, harness attachment | 1.2 mm | 119 mm² | 8,509 mm⁴ |
| Front bulkhead support, main hoop bracing supports | 1.2 mm | 91 mm² | 6,695 mm⁴ |

- T 3.2.5: tubing under 1.2 mm wall or under 6,695 mm⁴ is non-structural for compliance [S].
- MR003 hoops 30 × 2.0: A 175.9 / I 17,329 [C]. That is **zero wall margin**: any negative wall tolerance fails, so measure the stock.
- The tube family is 1¼ in (31.75 × 1.245) for the impact/bracing class, 1 in (25.4 × 1.245) for FBHS/MHBS, ¾ in (19.05 × 0.889) for non-primary, plus 31.75 × 2.108 where needed [S skeleton].
- The SES spreadsheet (`2026-FSAE-Structural-Equivalency-Spreadsheet_Steel-Tube_v1.3 1.xlsx`, Project file) is the official equivalence method. The rules audit r3b reports 49 rule members PASS T 3.2.1 on nominal size [C].

### 11.5 Topology optimization (SIMP)
**The idea.** Start with a block of material, and let the optimizer remove what isn't working, like water carving a river bed. Where the load wants to flow, material stays; elsewhere it is eroded.

**Equations** (Bendsøe & Sigmund 2003; the 88-line formulation of Andreassen et al. 2011):
- Element density ρ_e ∈ [0, 1]; stiffness E_e = E_min + ρ_e^p (E_0 − E_min), p = 3 (penalization pushes densities to 0 or 1).
- Minimize compliance c = Uᵀ K(ρ) U subject to K U = F and Σρ_e v_e ≤ V*·V.
- Sensitivity ∂c/∂ρ_e = −p ρ_e^(p−1)(E_0 − E_min) u_eᵀ k_0 u_e.
- Density filter (radius r_min), then a **Heaviside projection** for crisp 0/1 designs.
- Optimality-criteria update.
- Multiple load cases: a weighted sum, or the envelope.

**In MR003** (`/home/claude/str2/topo2d.py`, `fe_plate.py`; `C:\MR003_CAD\structures_r2\MR003A_DRV_003_*`):
- Carrier plates r2: 2-D SIMP over 30 cases (r6.3e engine-end forces × 1.5 / 1.15, chain 8,909 N, an overrun bound), volume-fraction sweep 0.15–0.30.
- **Topology is not design.** The density field was *re-interpreted* as lug rings plus six straight members (lines and arcs, R6 fillets), because morphological opening dropped thin members. The FE was then re-run on the exact B-rep ("FE = STEP").
- Constraints added after topology: **minimum member width 12 mm** (14 mm for M1), **FoS ≥ 1.5**, **buckling SF ≥ 2** (a stiffness-to-weight topology knows nothing about buckling) [S lessons].
- Result: **0.427 kg per plate vs 0.636**, min FoS 1.52 over 30 cases, buckling SF 5.2 [C].
- SolidWorks topology (uprights) is only practical from the UI with Intel Direct Sparse.
- Fusion generative design was proposed for the uprights (the lead has Fusion).

### 11.6 Plate buckling and sandwich face wrinkling
- **Plate buckling** (plane-stress P2 FE + Morley plate buckling eigenproblem, `fe_plate.py`):
  - Closed form for a simply supported plate under uniform compression: σ_cr = k·π²E/(12(1 − ν²))·(t/b)², with k ≈ 4 for long plates.
  - Validation: a 245 × 40 × 8 mm strip pinned gives 20.8 kN against Euler 20.1 kN [C]. Carrier plates r2 buckling SF 5.2.
- **Sandwich face wrinkling** (S1 swan neck, CFRP skins on a foam core): the compressed skin buckles into the core at a short wavelength. A common estimate is σ_wr ≈ 0.5·(E_f·E_c·G_c)^(1/3) (Hoff & Mautner).
  - The S1 r1 outline **fails wrinkling, FoS 0.41**, at the hook re-entrant corners, where stress concentrates.
  - r2 fixes: larger corner fillets (R40/R12), 2.0 mm faces, Rohacell 110 core [A]. Candidate **r2k**: wrinkle FoS 1.89, compression 1.86, buckling 1.53, 0.650 kg/neck, 39 Hz lateral mode [C].
  - Pocketing the neck cost 8× fore-aft stiffness. Material removal in a sandwich is not free the way it is in a solid plate.
  - Analogy: a sandwich panel is an I-beam whose web is foam. Squeeze the top flange hard enough and it ripples into the soft web, long before the flange itself would yield.

### 11.7 Upright and hub FE
- **FE:** scikit-fem quadratic (P2) tetrahedra, gmsh meshes, algebraic multigrid (pyamg) solver (`/home/claude/upr2/fe.py`).
- **Validation:** cantilever tip deflection 2.795 vs 2.812 mm (Euler–Bernoulli + Timoshenko, −0.6 %); root stress 116 vs 112–120 MPa; a free-free 3-2-1 support with balanced loads gives 2.809 mm [C uprights_r2 PROGRESS].
- **Loads:** 30 rows per corner (joints, caliper, bearings in the wheel frame), including braking 1.9 g (BRK19B), lateral 2.0 g with inner lift clipped (LAT20), combined 45°, 3 g bump, traction, and a unit Fy. They are run as the **envelope of two mass bases** (d2 315.71 kg and the 320.76 kg file) [C]. A careful habit when the basis is uncertain: design to the worse.
- **Geometry:** the bearing bore is machined at the static camber; the wheel group is built in the wheel frame; arms are 2.5-D extrusions minus 3-D swept keep-outs (tie rod, pushrod, half shaft, caliper, rim).
- **Reading FE stress:** iteration 0 (braking) gives a 99.99th-percentile stress of 297 MPa (FoS ≈ 1.5) but a **1,097 MPa hot spot**. A single-node peak at a re-entrant corner or load-application point is usually a singularity, not a real stress. It is judged by mesh convergence at that spot, by distributing the load properly, and by the fillet.
- **Hub checks** [C]:
  - Wheel-stud slip: the clamp friction μ·n·F_preload must exceed the braking torque / pitch radius → 1.5× / 2.1×.
  - Spline shear utilization 0.16.
  - Bearing static safety s0 = C0/P0 (ISO 76; SKF guidance s0 ≥ 1 for normal duty) → 1.4 front / 1.6 rear.

### 11.8 Joints, fasteners and fatigue
- **Bolted primary structure:** T 10.1.4 requires edge distance e/D ≥ 1.5 [S]. The AIP option A side bolts at Y ±189 gave 1.31 (fail) and were moved to ±187.0 for 1.54. That tightened the IA side clearance to 0.16 mm at the IA tolerance, one reason the welded AIP B was chosen [C IA_001].
- **Positive locking:** T 10.2 [S]. ISO 7042 all-metal prevailing-torque nuts qualify. **Nord-Lock washers are not a positive lock** under T 10.2.2 (a new RULES_004 finding on the CV 1.3.3/1.3.4 brackets).
- **Bolt shear:** 0.6·Rm·A_s per shear plane (EN 1993-1-8 Table 3.4, α_v 0.6; ISO 898-1 property classes). The F1 r2 M4 pair: 4.21 kN each, overloaded by the FW cantilever moment (5.9 kN demand). Arm r3 doubles the lever between bolts (60 mm), cutting the bolt force to 2.21 kN (FoS 1.90 ultimate) [C FRM_008].
- **T 3.19.4** (aero ahead of the bulkhead): 95 kN plus the mounting failure load ≤ 120 kN → 111.9 kN [C IA_001].
- **Fatigue:** EN 1993-1-9 detail categories (FAT) with partial factor γMf. `structure/frameFatigueSpectrum.m` builds the spectrum from the lap traces.
  - The team chose **damage-tolerant design** for safety-critical parts (lighter parts), with crack inspection about every 500 km [S lead].
  - The MR005 final-frame basis "relaxed the knobs" (FAT 71 gusseted nodes, 550 km, γMf 1.0, 15 mm kerb), recorded as a team decision while the basis file labels γMf 1.0 "not justified" [S MR005 handoff]. Keep that tension visible.
- **Rod ends:** check static radial rating, misalignment angle (HXAM-5T 22°, HXAM-4T 23°) and the clevis fit.
- **Steering tie rods** (r1d): force × 1.27 with the shorter arm (≈ 1.63 kN); Euler 14.1 kN, SF ≈ 8.6 [C].

**Textbooks.**
- Shigley ch. 3–5 (stress, deflection and stiffness incl. columns/Euler buckling, static failure), ch. 6 (fatigue), ch. 8 (bolted joints, preload, slip), ch. 9 (welded joints), ch. 11 (rolling bearings).
- EN 1993-1-8 (joints: bolt shear, fillet welds), EN 1993-1-9 (fatigue FAT classes).
- Smith, *Engineer to Win* (materials, welding and heat-affected zones, fasteners, fatigue and stress concentration).
- RCVD ch. 23 (frame stiffness requirements).
- Heißing & Ersoy (wheel carriers and bearings).
- Bendsøe & Sigmund, *Topology Optimization* (2003); Andreassen et al., *Struct. Multidisc. Optim.* 43 (2011).
- Timoshenko & Gere, *Theory of Elastic Stability* (plates); Zenkert, *An Introduction to Sandwich Construction* (wrinkling).
- Cowper 1966 (shear coefficient, used in the Timoshenko variant).

---

## 12. Packaging and rules engineering

### 12.1 Envelopes and keep-outs
**The idea.** Every part needs a "personal space bubble" that includes how it moves. MRSolve and the cloud tools represent parts by the simplest shape that is still conservative, and check distances between bubbles rather than between detailed CAD.
- **Capsules:** swept spheres along a segment (radius r around a line). Distance = segment-to-segment distance − r1 − r2. This is cheap, exact for tubes, and the format of the intake/exhaust intent (`MR003_ie_capsules_revH2.csv`, `chassis/ieEnvelopes.m`).
- **Convex hulls:** of the engine and drivetrain (`engineEnvelopes`; the CFD envelopes). They are conservative (they overfill), so a pass is a pass and a fail may be a false alarm.
- **Swept volumes:** moving parts are sampled over the motion grid:
  - wheel travel −25…+32.7 mm × rack −27…+27 mm (410 poses for steering r1d) [S SUS_007];
  - rocker, damper and pushrod per pose for the ARB;
  - the union, or the minimum distance over poses, is checked.
  - Tools: trimesh/manifold3d booleans for interference volume (e.g. "H1 tail had 248 cm³ inside T 2.1.3"), and point-to-mesh distances.
- **Corner boxes and stations:** `chassis/frameStations`, `frameCornerBoxes`, `cornerConstraints(Window)`. The frame stations are derived from the pickups (`stationsFromPickups`). The corner solver sees the frame as constraints, and the frame follows the pickups (the pickups-first principle).
- **Build tolerance:** `chassis/buildTolerance.m` adds the ISO 13920 class B tolerance to every gate and packaging row in `checkFrameRules` [S], so "pass" means "passes with design margin + build tolerance".
- **Clearance rules used:**
  - T 2.6.4: ≥ 5 mm radial clearance from non-rotating parts to the rim, static and dynamic [S]; r1d tie rod 10.3, pushrod 6.2 mm [C].
  - T 2.1.3 / T 2.1.4 keep-outs around the tyres [S].
  - T 2.2.1: ≥ 30 mm static ground clearance [S]; dynamic checked at peak lap-sim loads.
  - The team's 5 mm tube-gap rule for exhaust tubes [A].
  - 15 mm part-to-tube (MR002 CAD practice, `checkFrameRules opts.clear_mm`) [A].

### 12.2 The impact attenuator geometry (T 3.17)
T 3.17.2 requires the IA to give ≥ 100 high × 200 wide for 200 mm ahead of the bulkhead, and **no part of that volume more than 350 mm above the ground in any ready-to-race configuration** [S].
- At the CAD attitude the box top was 336.5 mm. With the front static +10 mm ride height, pitching about the rear axle (wheelbase 1550) lifts the front by 15 mm, and with the IA drawing angle tolerance (22.1°) the top reached 352.8–353.8 mm: a fail [C IA_001].
- The fix lowered the bulkhead: −6 mm (r6.3g6) gives 3.43 mm nominal / 2.22 mm with tolerance [C FRM_008].
- **Lesson:** a rule that says "any ready-to-race configuration" means checking at the true static attitude, the adjuster extremes and the part tolerances, not at the CAD pose.
- The standard IA is drawing FSAE-IA-12 rev A (Impaxx 700 foam, 14 × 12 × 10 in) [S]. The adhesive must give ≥ 24 MPa (T 3.17.7) [S]; the product choice (DP460-class [A]) is open.

### 12.3 Ergonomics templates
- **Percy (T 4.3)** [S FS 2027]: two 200 mm circles joined by a 490 mm line, plus a 300 mm head circle (280 mm shoulder-to-head line in the skeleton check), positioned per T 4.3.4.
- The helmet must stay 50 mm inside the line between the hoop tops. The skeleton macro reports 87.8 mm on the hoop-top centre lines (check on the tube tops in CAD) and hip-to-pedal-face 921.3 mm (≥ 915) [S MR003_1 report].
- `rules/cockpitTemplates.m` holds the T 4 cockpit templates.
- **Real drivers:** ANSUR II 95th-percentile male, 5th-percentile female and a tall driver in pose B (95th M: knee 107°, ankle 119°, trunk–thigh 80°) [S compliance r3]. The rules template fixes only the torso and head, so sourced anthropometry is needed for legs and arms (§13 of the master handoff: guessed limb lengths misled an earlier iteration).
- Checks: harness angles (T 4.4 / T 4.5, `MR003_harness_angles_r3b.json`), steering-wheel position (T 2.8.6 ≤ 250 mm behind the FH, T 2.8.8 wheel top not above the FH top) [C r3b], knee and foot keep-outs, gloved reach to the QR, buttons and clutch (seat-buck check sheet r1).
- Analogy: Percy is the rulebook's crash-test dummy. ANSUR is the real population you're designing for.

### 12.4 The rules audit
`compliance_r3\MR003_rules_audit_r3b.md`: 84 rule rows, **34 PASS, 26 PASS-with-condition, 1 FAIL (lap/anti-sub anchorage T 4.5.3/4.5.4, parked), 23 OPEN** [S]. PASS-C rows carry their conditions (zero wall margin on hoops; FBHS reading of the rack mounts as a rules question; aero/IE concept level).

**Textbooks.** FS Rules 2027 v1.0 (T 2, T 3, T 4, CV, T 8, T 10). Heißing & Ersoy (package and ergonomics). Gordon et al., *ANSUR II* (2012 anthropometric survey) [S].

---

## 13. The CAD pipeline

### 13.1 Skeleton CSV → weldment (the frame)
**The idea.** The frame CAD is *generated*, not drawn. MRSolve exports one text file describing every node, member, hoop, suspension link and tab. Three SolidWorks macros then turn that text into a 3D sketch, a weldment and trimmed tube ends. Change the skeleton, rerun, and the CAD follows, like a recipe card rather than a hand-made cake.

**Skeleton schema** (`cad/bfeExportSkeleton.m`, `exportSkeletonCSV.m`; read by `slSkeletonRead.m`):
- `#` comments;
- `META,key,value` (rev, car, ruleset, criterion, K, tube/gusset/total mass, changes);
- `PARAM` (wheelbase, tracks);
- `POINT … NODE` rows (named nodes: BB/BT bulkhead, F*/FA* front hoop, M*/MT main hoop, PL/PU/CL/CU/PB/PM pickup hosts, EA–ELb engine bosses, D* diff, FW* wing mounts…);
- `MEMBER` (end nodes, class, OD and wall in columns 7–8, utilization columns 10/11 from the FE);
- `HOOP` (control points and bend radius; the FH has an R150 bend);
- `LINK` (suspension links, 49 rows);
- `TAB` (pickup references: bolt axis and pickup-to-foot node).
- Both sides are explicit (_L/_R).
- **Pitfall:** META text containing commas is quoted, and the reader kept the quote (the e142 gate bug; fix in `C:\MR003_CAD\closeout\proposed_code\MR003A_SW_001_TrackedFixes.md`).

**Macros** (`C:\MR003_CAD\mac\`, run through the cscript COM runner `C:\MR003_CAD\mac\runmac.vbs`):
1. **MR003_1_Skeleton:** draws points, members and hoops as 3D sketch entities; Percy checks (hip–shoulder 489.97 vs 490 template, shoulder–head 280.05 vs 280, hip-to-pedal 921.3 ≥ 915) [S report].
2. **MR003_2_Weldment:** structural members on custom profiles (`…\weldment profiles\FSAE\MR003\<OD>x<wall>.SLDLFP`); each hoop as one bent body from its segments.
3. **MR003_3_Trim:** trims each member end against the members and hoops it meets, and logs node offsets from hoop centre lines (e.g. "M3_L is 0.759 mm from the centre line of Main Hoop"). The collinear butt-joint fix (FL1–FL2) brought r6.3e to 72 trimmed / 0 failed.

The main hoop nodes sit on the sharp polyline, not on the bent centre line, in both MRSolve and the CAD. The sub-mm offsets the trim log reports are that difference.

**Tabs:** generated in the cloud (`tabs_r6p3f.py`): 52 plates + 18 doublers at true tube sizes, tabs bolting normal to the wishbone plane (lead decision 20 Nov), tab window 17.1–23 mm for the MM-5 rod ends (derived, not user-set) [S].

### 13.2 Native parametric parts (recipes)
- The lead wants every in-house part as a native SLDPRT with a feature tree, not a dumb STEP body.
- Recipe CSVs (`C:\MR003_CAD\native\macros\*_native.csv`) describe each part as features:
  - `PART` (name, family, frame, source STEP, note), `MAT` (SolidWorks material), `GV` (global variables, e.g. `t_CP 8`), `PROP` (process notes: "waterjet from DXF, then bore D100 H7 and ream D14 H7 with both blanks clamped");
  - `PLANE`, `SK` (sketch), and sketch entities (`C` circle, lines, arcs), then extrudes and cuts.
- Families N01 Tabs … N10 Wings (`MR003_N0x_*.swb`), about 122 recipes, replay-checked: each recipe is rebuilt in cadquery and its volume must match the source STEP within ±0.5 %.
- In SolidWorks a native part replaces the imported body in place, with a volume/CG check.
- Not yet run; the final chain makes recipes for the final geometry first (step 0), and N11 may be needed for 3-D machined parts (uprights).

### 13.3 STEP exchange and handedness (`_rh`)
- **Why there are two copies of everything.** The car frame (X rearward, Y left, Z up) is a **left-handed** coordinate system: the ISO 8855 vehicle frame (X forward, Y left, Z up) is right-handed, and flipping X makes it left-handed. CAD kernels work in right-handed space.
- So the SolidWorks copies use (X rearward, Y_sw = −Y_car, Z up), which is right-handed. The geometry is mirrored in XZ (cadquery `.mirror('XZ')`), suffix `_rh`.
- Consequences:
  - a left part becomes a right part in the other frame, so labels must follow;
  - any handed feature (threads, helical springs, text) is mirrored;
  - to measure an `_rh` file in car coordinates, mirror Y back.
- The CFD STLs and the render meshes are in the car frame. The release index says which, per file.
- **STEP structure:** multibody parts with named, coloured bodies (XCAF names read back in `tess.py`). The release batch converts STEP-as-assembly imports into single multibody parts (runtime 438 on `GetBodies2` otherwise).
- **Mass properties:** SolidWorks assigns a default 1000 kg/m³ when no material is set, so the index computes mass as V·ρ with a stated basis per row (e.g. CFRP skins as area × 0.65 kg/m² [A]) [S index columns `mass_basis`, `sw_material_assigned`].
- **Release naming:** `MR003A_<CODE>_<NNN>_<What>` in one flat folder, with the index `MR003A_ASM_000_Index.csv`. A new convention `MR003-<SYS>-<ITEM>-<KIND>-r<NN>` is coming; until it is adopted, name new files neutrally.

**Textbooks.** Not a textbook topic. The SolidWorks API help (`C:\MR003_CAD\mac\cwapi\` holds the Simulation API pages), the cadquery/OCP documentation, and ISO 10303 (STEP).

---

## 14. Rendering and CFD-prep geometry

### 14.1 Rendering
- **Tessellation** (`E:\MR003_render\tess.py`, cloud):
  - B-rep faces are triangulated to a linear deflection (chord error) of 0.25 mm and an angular deflection of 0.12 rad. The linear term bounds the gap between the true surface and a flat triangle; the angular term keeps small fillets and tubes round.
  - Quadric-error decimation caps each (subsystem, material) group at 250k triangles, preserving silhouettes.
  - Output: PLY in metres, car frame, named `<sub>__<mat>.ply`; `ply5\` overrides `ply4\` by key.
  - Gaps in rendered bodywork can be tessellation cracks between faces at a coarse tolerance (the bodywork was once meshed at 1.0 mm): re-tessellate finer before blaming the CAD.
- **Scenes** (`build_all.py`, `build_showcase.py`): a car empty at −X 0.775 m (centred on the wheelbase), per-wheel steer/spin empties at the wheel centres (rolling radius 0.256 m), materials from `materials.py` (PBR: base colour, metalness, roughness, clear coat, carbon weave), subsystem groups for the explode offsets (`EXP`).
- **Engines:**
  - EEVEE (rasterized, fast) for the 40 s showcase: 1920 × 1080, 24 fps, 960 frames.
  - Cycles (path traced) on CUDA for the photoreal turntables: 64 samples with adaptive sampling and OIDN denoising, about 17–22 s per frame on the GTX 1650 [S].
- **Encoding:** ffmpeg in the cloud; `device_commit_files` splits large zips under 50 MB.

### 14.2 CFD-prep geometry (`C:\MR003_CAD\cfd\`, `build_cfd.py`)
- **Requirements for a mesher:** every component closed, watertight, 2-manifold and free of self-intersections (checked with manifold3d and trimesh, counts in `MR003_CFD_r1_parts.json`).
- Components may overlap on purpose: they are meant for a surface wrapper (Star-CCM+ wrapper, Fluent fault-tolerant meshing, snappyHexMesh). A single union is optional.
- **Attitude** [C README]:
  - car (d2) static ride height, sprung parts pitched nose-up by asin(10/1550) = 0.370° about the rear-axle ground line;
  - wheels at the loaded radius 255.83 mm with a flat contact patch (5.8 mm deflection);
  - FW low point Z 58.8 and floor Z 33.3 in this file (T 2.2.1 ≥ 30) [C README].
  - The 80 mm FW true-static figure (§9.5, setup sheet 80.4) is quoted on a different basis from this file's 58.8 mm (map reference vs CFD attitude/geometry). **Reconcile the two** before you quote either in a report.
- **Simplifications** (README §6): closed-disc wheels, convex-hull engine and drivetrain, concept-level wing details. Suspension links pitch with the body (up to about 10 mm offset at the outboard joints).
- **Boundary conditions:**
  - moving ground at V;
  - rotating wheels ω = V/r (r 0.2558 m);
  - radiator cores as porous zones, Darcy–Forchheimer: ΔP/L = (μ/α)·v + C2·½ρv². The coefficients come from the core supplier's ΔP–velocity curve (not in hand);
  - fan as a momentum source if wanted.
- **Suggested runs** (README §3):
  - 15 and 25 m/s (mean AX speed about 56 km/h);
  - a ride-height sweep −20 / −10 / 0 / +10 mm front and 0 / ±10 mm rear, matching the MRSolve map grid;
  - yaw 3° and 6°.
  - Report ClA, CdA, CoP, the pitching moment about the front-axle ground point, per-component forces and core mass flow.
- **Expected outcome:** lower ClA than the low-order map (§9.3–9.5) [C/A]. The comparison then re-centres `aero.cfdFactor` (MC factor 0.80 ± 0.10).

---

## 15. What is weakest (where the next effort pays most)

Ordered roughly by points at stake (longest levers first):

1. **Tyre data.** A ±120-point grip uncertainty is held out of the MC. Get TTC data (or a Hoosier R35B dataset) and fit `fitTireModel`.
2. **Aero correlation.** The CFD downforce factor carries 17 % of the capped variance and most of the uncapped spread. Run the CFD r1 geometry and then track tests (coast-down, pressure taps).
3. **Driver.** 83 % of the capped variance. Driver training is the single biggest lever on the capped score.
4. **Weld basis (structural risk, not points).** At T 3.2.4's 180 MPa, 21 members exceed 1. Get a ruling and do joint-level checks.
5. **Mass basis.** The 5 kg / 14 mm CG-height disagreement between two files moves loads and points (about −1.3 to −1.5 points/kg). Rebuild from SolidWorks mass properties with material densities assigned.
6. **Engine breathing coefficients** (η_rec, pulse, β, Cd): worth up to ±5 uncapped points. Restrictor CFD, OpenWAM, and eventually a dyno run.
7. **Load cases and joint stiffness.** The loads are MRSolve's own and may be conservative; the beam K ignores joint flexibility. A twist test and strain gauges on the first frame.
8. **BSFC** (fuel, efficiency): calibrate from MaxxECU logs.

---

## 16. Validation register

| Model | Check | Result | Source |
|---|---|---|---|
| Frame beam FE (MRSolve bfe/mhb) | independent Python 3-D beam FE on the same definitions | K 925.6 / 839.8 vs 925.3 / 839.6 (+0.02 %); U within 2.4 × 10⁻⁴; buckling equal | FRM_007 [C] |
| Independent beam element | closed-form cantilever, skewed 3-D axis, Timoshenko, propped cantilever with release | machine precision (≤ 6 × 10⁻¹⁴) | FRM_007 §4 [C] |
| Plate FE + Morley buckling | pinned strip 245 × 40 × 8 | 20.8 kN vs Euler 20.1 kN | structures_r2 [C] |
| Upright P2 FE | cantilever tip / root stress / free-free | 2.795 vs 2.812 mm (−0.6 %); 116 vs 112–120 MPa; 2.809 mm | uprights_r2 [C] |
| Corner kinematics (Python) vs MRSolve | r1c reproduction | Ack 10.25 %, toe +30 0.745°, outer 23.36° | SUS_007 [C] |
| ARB kinematics | MR at ride | 0.888 / 1.016 = setup sheet | arb PROGRESS [C] |
| QSS model B | reproduce e147 at 13/52 | expected 572.07 / 600.40 / 409.19 (**MATLAB re-run pending**) | SW_001 |
| `leadingNumber` fix | Python emulation on the r6.3e META | NaN → 29.93 | SW_001 [C] |
| MC surrogate | leave-one-out scored through the points | 0.38 points max (gate 3) | e145 [C] |
| MC CdA factor | lo/hi pre-test | 607.86 vs 600.17 uncapped (factor active) | e145 [C] |
| Efficiency formula | FSAA 2026 CULS | 19.4 = published 19.4 | `fsEfficiency2027` [S] |
| Restrictor choked flow | closed form | 74.5 / 72.7 g/s at 25 / 40 °C | this doc [C] |
| Bell primary length | formula at 11,277 rpm | 345.0 mm | this doc [C] |
| Panel method | NACA 0012 at 5°, 81–321 nodes | 0.6015–0.6029 vs ≈ 0.60 | toolchain bundle [S] |
| NeuralFoil polars | S1223 Cl,max Re 2 × 10⁵ | 2.253 / 2.162 vs ≈ 2.2 measured | toolchain bundle [S] |
| Multi-element viscous section | 3-element 4/28/60 RANS | 2.36 vs 3.43 (conservative) | toolchain bundle [S] |
| VLM | AR 5 flat plate | 4.01–4.08 /rad vs ≈ 3.9–4.0; e 1.02–1.04 | toolchain bundle [S] |
| Nonlinear VLM | linear-polar limit | 0.6271 vs 0.6272 | toolchain bundle [S] |
| Endplate wing | Hoerner + Helmbold | 3.525 vs 3.61 /rad | toolchain bundle [S] |
| VLM vs AVL 3.52 | CL, CDi, e, ground law, yaw | ground law within 0.5 %; RW CLα +6 % at default lattice (fixed by nc ≥ 10, ns ≥ 30) | AVL cross-check [S] |
| Ground-effect peak | FW 2-element | h/c 0.06–0.07 vs Zerihan 0.066–0.079 | toolchain bundle [S] |
| Floor model | calibration | Senior & Zhang 17° diffuser suction | `aeroFloor` [S] |
| Blend sweep raw data | — | **not saved: regenerate** | gap |
| CFD of the car | — | **not done** (geometry r1 ready) | gap |
| Tyre model vs data | — | **no data** | gap |
| Frame twist test | — | **frame not built** | gap |

---

## 17. Reference list

**Rules and standards**
- Formula Student Rules 2027 v1.0: A 1.2.8; T 2.1.3–2.1.4, 2.2.1, 2.6.4, 2.8, 2.9; T 3.1–3.4 (Table 2, T 3.2.4–3.2.5), 3.8, 3.14, 3.17–3.20; T 4.2–4.6; T 7.3; T 8.2; T 10.1–10.2; CV 1.3, 1.7, 1.8, 2.2, 3.1–3.2; D 1.1.10; D 7.1.3; D 9.1.1 and Table 9; D 9.4.
- ISO 9300 (critical-flow venturi nozzles); ISO 13920 (welding tolerances); ISO 76 (bearing static load rating); ISO 898-1; ISO 8855 (vehicle axes); EN 1993-1-8, EN 1993-1-9; BS EN 13202 (hot-surface touch limits); drawing FSAE-IA-12 rev A.

**Textbooks (Project `Textbooks/` folder)**
- Milliken & Milliken, *Race Car Vehicle Dynamics*: ch. 1, 2, 4, 8, 14, 16–23.
- Guiggiani, *The Science of Vehicle Dynamics*: ch. 2, 3, 5, 7, 9, 10–11.
- Heißing & Ersoy, *Chassis Handbook*: driving dynamics, wheel suspensions, springs, dampers, stabilizers, steering.
- Smith, *Tune to Win*; *Engineer to Win*.
- Katz, *Race Car Aerodynamics*; Katz & Plotkin, *Low-Speed Aerodynamics*.
- Hucho, *Aerodynamics of Road Vehicles*.
- Budynas & Nisbett, *Shigley's Mechanical Engineering Design*: ch. 3–6, 8, 9, 11.

**Other references named in the work** (may not be in the Project folder)
- Pacejka, *Tire and Vehicle Dynamics*.
- Heywood, *ICE Fundamentals*; Blair, *Design and Simulation of Four-Stroke Engines*; Anderson, *Modern Compressible Flow*.
- Rasmussen & Williams, *Gaussian Processes for Machine Learning* (2006).
- Bendsøe & Sigmund, *Topology Optimization* (2003); Andreassen et al. 2011.
- Roark's *Formulas for Stress and Strain*; Timoshenko & Gere; Zenkert; Cowper 1966.
- A. M. O. Smith, "High-Lift Aerodynamics", J. Aircraft 12 (1975).
- Selig & Guglielmo 1997 (S1223); Zerihan & Zhang 2000; Senior & Zhang 2001; Ruhrmann & Zhang 2003.
- Loução et al. 2022; Kirchberger 2023 (TU Wien FS CFD); Carreira 2022 (FST10e).
- Hamilton & Lee, SAE 2008-01-3007; Raj 2016; Singhal 2013; Claywell et al. (FS intakes).
- Deakin et al., SAE 2000-01-3554 (chassis stiffness).
- Gordon et al. 2012 (ANSUR II).

**Project docs used for §9** (quoted to this session by the coordinator): `MR002F/MR003_aero_toolchain_bundle.py.txt`, `Research/Aero_design_workflow_for_MR_cars.md`, `Research/Multi_element_wing_optimisation.md`, `MR003/aero/aero_map_MR003_revA.md`, `MR003/aero/MR003_aero_avl_crosscheck_r0.md`.

**Laptop sources** (read-only): `C:\MR003_CAD\` (handoffs, `closeout\`, `structures_r2\`, `susp_r2\`, `uprights_r2\`, `compliance_r3\`, `ie\plenum_r1\`, `aero\`, `cfd\`, `native\`, `mac\`, `MR003A_release\`); `C:\Users\yoges\Documents\FSAE_SimSuite\` (source and `docs/` theory guides, `runs\_dev\`); `E:\MR003_render\`; `ReferenceComponents\_claude_view\` (aero map zips).

*Written 22 Nov 2026 by the MR003 documentation workstream. Chapter numbers are cited from the standard editions without opening the PDFs in this session; check them before quoting them in a formal report.*
