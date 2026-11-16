# Step 7: Corners stage (`corners`, plan stage 4) design

16 Nov 2026. Status: draft for review. Decisions marked **DECIDE** are the user's. The stage is built after the Step 6
frame-station release (run `s6_lmopt10`, production margins) is accepted.

Plan of record: "MRSolve Refactor: Codebase Map and Audit", architecture stage 4. The roadmap line in STATUS
(15 Nov, late night) reads: *reproduce r77/r78 first, then a points-weighted simultaneous solve; CV plan + elevation
angle and plunge over every pose, plus half-shaft clearance, as constraints.*

## What the stage decides (outputs)
- **Corner hardpoints** for the front and rear left corners (mirrored), mm, in the car frame (origin at the front-axle
  midpoint on the ground, X rearward, Y left, Z up):
  - wishbone inboard and outboard points;
  - tie rod (front) and toe link (rear);
  - pushrod, rocker and damper (the actuation stages).
- **Track widths, front and rear (NEW variables).** Wheel-centre Y has been a team input until now. The wheelbase
  stays frozen at 1550 mm, as decided in Step 6.
- **The kinematic curves the scorer actually reads** (`carDerive` → `transientBuildModel`):
  - roll-centre heights versus roll;
  - camber, toe and motion ratio versus travel;
  - anti-dive, anti-squat and anti-lift.

  `fsScoreCar` therefore scores a corner directly. The points objective needs no proxy.
- **Constraint set as spec data**, derived from the stations by `chassis/cornerConstraints.m(S, car)` (new):
  - per-point boxes;
  - hoop couplings;
  - actuation boxes and keep-outs;
  - the toe-link post.

  Until now these values lived only in the archived `archive/sprints_2026-11/tests/dev/dev_mr002f_corner.m`, which
  hand-derived them from the MR002E stations. `MR002F.solveConstraints` lists them as "unknown".
- **CV report over every pose:**
  - inboard articulation (shaft against the diff output axis, car Y);
  - outboard articulation (shaft against the wheel spin axis, which camber and toe rotate);
  - plunge.

## Why the corners must be re-solved: Step 6 moved the frame under them
Run 20261115T231502_dd83d9 (the margin re-run will move these by a few mm):

| Station | MR002E (r77/r78 were solved here) | Step 6 candidate | What it does to the corner |
|---|---|---|---|
| Front hoop X | 416 | **74.5** | FURAI / FLRAI sit on the FH plane. MR002F's front rear legs swept 414 mm behind the axle, and the inner tyre at lock hit them: tyre clearance 5.0 mm was the active row, Ackermann was forced to 0 %, and the band was relaxed to [0 100]. Moving the FH forward frees that room. |
| Main hoop base X / lean | 1238.9 + 3.5 / 8.0° | **1093.5 / 9.49°** | RUFAI / RLFAI sit on the leaned MH plane, 145 mm further forward. That gives a longer rear wishbone base (toe control, lower pickup loads). |
| Rear post X | 1720 | 1720 | RURAI / RLRAI and the toe-link post rail (MH base → post). |
| Engine | MR002E ENGBOX [1141 1629; ±230; 81 640] | dz −5.8, pitch −3.8° about the countershaft | The rear actuation keep-out becomes the posed engine cloud (`partGeometry`), not the old box. |
| Diff | X 1712 (CAD row) | X 1635.5 (dd 85.5), dz −3.4 | The inboard CV point (diff flange) and the diff + sprocket keep-out. |

The r77/r78 hardpoints in MR002G were solved against the MR002E stations. Against constraints derived from the new
stations, their hoop couplings fail by design, so `gMax >> 0` is the expected result.

## Objective
Expected FS 2027 points (`fsScoreCar` 'qss', ctx FS2027_ctx_v2c), with every hard constraint met. One scorer rule:
priced targets must come from the MRSolve scorer.

The existing ranking (`reports/ranking/ranking.mat`, read by `rankedTargets`) was computed with the LEGACY lap sim
(`build_ggv` + `lap_sim` + `scoring/points_*`). Its prices are stale twice over:
- they come from a different scorer;
- they were computed on a different car (pre-calibration, flat aero map, pre-v2c).

**DECIDE A: how the corner is priced.**
1. **Recommended:** a ranked lexicographic solve with stage prices from a NEW ranking on `fsScoreCar` v2c ("ranking
   v2"), then a simultaneous front + rear polish. The polish objective is a GP surrogate (`adaptiveSurface`, as Step 6)
   of `fsScoreCar` points over the quantities the scorer reads:
   - roll camber F/R, RC height F/R, RC migration F/R;
   - anti-dive F, anti-squat R;
   - heave camber F/R;
   - track F/R.

   Corners are cheap (about 2 min per axle per ranked solve). Scores are dear (about 38 s each), so the surrogate
   carries the scoring.
2. Ranked solve only, with the re-priced targets. Simpler and faster, but it cannot trade front against rear (for
   example, front roll camber against rear RC height).
3. `fsScoreCar` inside the swarm. Exact, but about 38 s × thousands of evaluations: days.

## Constraints (hard)
- **`opt/ranked/evaluateCornerR` rows:**
  - pose validity over heave, roll and steer;
  - apex angles and pivot inclination;
  - kingpin length;
  - upright points inside the rim;
  - heave camber limit;
  - **tyre clearance at lock ≥ 5 mm**;
  - ground clearance and cockpit intrusion;
  - travel inside the damper stroke (FS T 2.5.1: ≥ 50 mm usable, ≥ 25 mm jounce);
  - outer-wheel lock for the 9 m turning diameter (FS D 1.1.10 / D 6.1.1; the code still cites the FSAE D.11.1.1.d);
  - trail > 0;
  - lower front leg on its post;
  - **hoop couplings within ±2 mm** (ISO 13920 class B) on the Step 6 planes;
  - toe-link post tab window 17.1–23 mm off the tube surface;
  - toe-link load ratio;
  - upright statics.
- **`evaluateActuationR`:**
  - rocker lever ≤ 100 mm;
  - keep-outs ≥ 15 mm (pedal box, rack, posed engine, diff + sprocket);
  - host-tube tabs 17.1–23 mm;
  - motion ratio for the target wheel rates;
  - progression 1.05.
- **NEW, CV over every pose (rear).** Poses: heave over `car.design.travelDesign_mm` [−30 30] × roll up to the roll at
  the car's limit lateral acceleration. Step 6 swept pure heave at a fixed wheel-centre Y; the corner stage has the real
  wheel path, with camber gain and scrub.
  - Inboard articulation ≤ 11° (the release margin) against the 12° typical tripod rating. 22° is reported, from
    `chassis.cvMaxAngle_deg`.
  - Outboard articulation within the outboard joint's rating.
  - Plunge ±12 mm.
  - Half-shaft clearance ≥ 25 mm to the exhaust envelope and ≥ 15 mm to the frame tubes and wishbones.
- **NEW, bump steer and rear toe curves HARD** (user, 16 Nov: "be careful aiming for pro-Ackermann, as it can cause the
  other geometry to suffer"):
  - front bump steer ≤ 0.02° RMS over ±25 mm (team, 5 Nov: "don't compromise on any solves");
  - rear toe change over travel held at its ranked value.
- **Ackermann is SOFT:** a low-weight band of 0–50 %, ranked LAST (unpriced).
  - Evidence: `s7_ack` on v2c moves the limit by only +0.1 % at 8 m/s and nothing above 12 m/s; 0 → 100 % is worth
    +0.24 pts.
  - Veneri & Massaro (VSD 2020): parallel → 100 % moves FSAE lap time 0.1–0.4 %.
- **Track widths:**
  - FS T 2.9.2: the smaller track ≥ 75 % of the larger;
  - FS T 2.9.3: the tilt test (IN 7);
  - tyre-to-body and envelope checks.

## Method (order of work)
1. **`cornerConstraints(S, car)`.** Port the dev script's derivation, with each value traced to a station:
   - USIS band (FS T 3.15.1);
   - hoop-base band;
   - FH plane (front) and leaned MH plane + rear post (rear), each ±2 mm;
   - front-bay rail lines;
   - rack box (above the master cylinders or above the pedals);
   - pedal-box keep-out and the FS T 3.20.1 bulkhead push;
   - actuation box ahead of the FS T 4.2.1 sweep;
   - rear toe-link post rail;
   - engine cloud and diff + sprocket keep-outs.

   Test: on the MR002E stations it returns the logged r77/r78 values (rack box [−405.7 125 297.8; −283.2 230 436.6],
   USIS band [351.1 399.7], base band [82.7 200] front / [80.7 84.7] rear, bulkhead X −444.6, toe-link box
   [1267.8 214.3 78.7; 1694.6 345.5 351.1]).

   **DONE 16 Nov 2026.** `chassis/cornerConstraints.m` and `tests/chassis/test_cornerConstraints.m` (4 tests) return
   every logged box exactly.
2. **Reproduce: the gate for the stage code.**
   - (a) The frozen r77/r78 corners under `cornerConstraints(MR002E stations)` give `gMax ≤ 1e-6` and the logged
     metrics:
     - front: rcHeight 52.0, rollCamber 0.5721, bumpSteer 0.0482, caster 2.75, KPI 8.25, scrub 41.79, trail 21.0,
       anti 30.48, Ackermann 0.0, tyre clearance 5.0, MR 0.902;
     - rear: MR 0.980.
   - (b) The actuation stage from the r75 / r65 seeds reproduces MR 0.902 / 0.980.

   r77/r78 are the last links of a chain (r65 → … → r75_st74 / r65_lbd → actuation-only r77/r78), so (a) + (b) is the
   faithful reproduction. A from-scratch chain re-run is not.

   **(a) DONE 16 Nov 2026.** The frozen corners evaluate under the recovered constraints to the saved `d1` metrics and
   the constraint count of the solve's `.mat`, within 1e-6, and both are feasible. The test compares the saved
   `da1` motion ratio and progression too. (b) is the next step.
3. **Ranking v2 on `fsScoreCar` v2c.** Each priced quantity is swept through a scalar override of the derived curves
   (the hook goes in `carDerive` → `transientBuildModel`, as `rankingStudy` did for the LTS fields), with bars
   re-optimised at each point. Output: Points(value) per quantity → stage targets and tolerances
   (`marginalReturnsRanked`).
4. **Ranked solve per axle on the Step 6 stations.** Two seeds (generic and the car's own corner), nStarts 12; about
   2–3 min per axle. Then `jointPolish`.
5. **Simultaneous front + rear polish** against the surrogate (option A1), with track widths free. Hard constraints as
   above.
6. **Direct `fsScoreCar`** of the result against MR002G and the Step 6 candidate. Then a robustness pass on
   `stageMonteCarlo` (cfdFactor and driver sampled; grip held until TTC).
7. **Gate and child spec.** The gate: every row of every pose passes and the CV limits hold. Then the next lineage
   spec via `writeChildSpec`, and the hardpoint table for CAD (CSV + SolidWorks macro variables, host tube per pickup).

## Data needed from the team
- **CV joints:** the inboard tripod model (rated articulation and plunge), the outboard joint rating, and the outboard
  joint centre offset from the wheel centre (hub / upright design).
- **Upright:** caliper envelope inside the rim, and hub bearing stack width (`rp.upright` inside-rim check).
- **Steering:** rack travel and C-factor of the chosen rack (current `rp.rackTravel` is the carried default).
- **Tyre:** loaded radius and width at the design pressure (TTC data due within the week; grip held at nominal).

## Risks
- **Coupling between stations and pickups.** The team process (MR006, 5 Nov) put the suspension axes first and let the
  frame follow. MRSolve now fixes the stations first (Step 6: mass, CG, rules), then fits pickups to the station planes
  within ±2 mm. If the best corner wants a plane a few mm off, Step 7 reports the requested station shift instead of
  violating the coupling. A Step 6 ↔ Step 7 iteration (or the outer whole-car optimiser) closes it.
- **Front-hoop position.** With FH X 74.5 the hoop is 74.5 mm behind the front axle:
  - front rear legs nearly in line with the ball joint (short, light, high anti-dive authority from Z alone);
  - rack and steering column room under the FS T 2.8.8 rule (wheel top ≤ FH top);
  - dash / steering-wheel position. The FS T 2.8 rows in `checkFrameRules` cover the rule side; the column geometry is
    a CAD check.

## Pickups define the chassis (user, 16 Nov 2026)

Decisions:
- "Corners choose in window".
- "the chassis was always meant to be defined by the pickups".
- Pricing: re-price on the MRSolve scorer, plus the F/R polish (DECIDE A answered: option 1).
- The next lineage spec is **MR002H**.

**What Step 6 hands over.** Step 6 (`layoutMass` optimize, `opts.window`) returns its pick plus a **station window**.
The window comes from one-variable slices around the pick, each checked with the full rules. A slice keeps the
contiguous range that stays legal and within 1 pt of the pick on the points surface (`opt.window`; the curves are kept
so any threshold can be applied). Step 7 places the hoop and post planes inside that window from the pickups.

**Why the window is real freedom.** A wishbone's kinematics depend only on its inboard pivot *axis*. Sliding a pickup
along that axis changes none of these:
- roll camber;
- roll-centre height and migration;
- anti-dive / anti-squat;
- bump steer.

It changes only the leg loads, the leg-to-tyre clearance at lock and the tube the pickup lands on. So, inside the
window:
- the hoop moves in X to meet the axis;
- the pickup slides along the axis to meet the hoop;
- the tab window (bolt centre 17.1-23 mm from the tube surface, ISO 13920 class B inside it) gives the radial freedom.

**Implementation.**
1. `cornerConstraintsWindow(S, W, car)`. Start from `cornerConstraints(S)`, then widen the X range of the station-plane
   boxes to the window:
   - front hoop: FURAI / FLRAI, within ±tol of the window's FH X range;
   - main hoop plane: RUFAI / RLFAI, along the leaned plane over the MH base X range (lean held at the pick);
   - rear post: RURAI / RLRAI.

   The existing hoop couplings keep each pair on one plane (±2 mm). The solver therefore chooses the plane position, and
   the frame follows the pickups.
2. **Node rule by construction.**
   - FLRAI at the FH base node; RLFAI at the MH base node (`lowBase`, ±2).
   - FURAI / RUFAI in the USIS band, i.e. at the USIS node of each hoop.
   - Front-leg pickups on the front-bay posts PL-PU, whose X follows the pickups.
   - Rear-post node heights PB / PM / PT follow the pickup Z (member logic r0 §4).
   - Rockers and damper eyes on their own triangulated nodes (`hostTab` rows).
   - Anything that cannot sit on a node adds members.
3. **Tube length in the objective.** Added members (front-bay post length, rocker / damper nodes, any strut that makes
   a load point a node) are priced at the mass exchange rate (−1.6 pts/kg; a 300 mm C tube is ~0.22 kg, ~0.35 pts).
   The F/R polish objective is: points from the kinematics (scorer surrogate) − points of the added tubing and of the
   moved station mass (Step 6 surface) − the yaw-inertia price.
4. `stationsFromPickups(cF, cR, S, B, v)` derives the station variables from the solved pickups:
   - FH X = the mean X of FURAI / FLRAI;
   - MH base X from RLFAI;
   - the post X from RURAI / RLRAI. This needs a new Step 6 variable `dPost`; the post is fixed at L + 170 today.

   One Step 6 re-check at those stations (rules, packaging, mass, CV over every pose), then the MR002H child spec.
5. **Tolerances (ISO 13920 class B, `buildTolerance`).** Hoop planes ±2; USIS band ±2; keep-outs 15 + 2; tyre clearance
   at lock 5 + 2 (pickup position); CV articulation + atan(4/L); plunge + 4.

**Rev A coupling to watch** (from the rev A envelope check at the lmopt11 stations):
- The tailpipe (route R1) passes through the rear lower lateral PB x at the post base.
- The inboard CV must stay ≥ 150 mm high.

The member-logic chat owns the first item.
