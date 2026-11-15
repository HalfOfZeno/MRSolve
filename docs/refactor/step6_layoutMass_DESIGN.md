# Step 6 — Layout + mass stage (`layoutMass`, plan stage 3) — design

15 Nov 2026. Status: design for review, then build. Plan of record: "MRSolve Refactor: Codebase Map and Audit",
Architecture stage 3 and the 15 Nov answers to the open questions (frame order A–E).

## What the stage decides (outputs)
- **Stations:** front bulkhead / impact-attenuator station, front hoop X, main hoop X and lean, cockpit block shift,
  driver hip height, wheelbase (V 1.2 ≥ 1525 mm) — `chassis/frameStations` variables `dxD dzH dFH dMH lean L`.
- **Powertrain block:** engine X gap `gE` (existing), and NEW engine height `dzE` and engine pitch `thE` (rotation about
  car Y of the CBR600RR point cloud and its four mount bosses); diff X `dd` (existing) and NEW diff height `dzd`.
  The diff output flange centres are therefore OUTPUTS — they are the inboard CV points the Corners stage uses.
- **Component positions** of the free components inside `mass/layoutEnvelope` (fuel, radiator, electrics, exhaust
  muffler, misc) — existing.
- **Mass properties:** total mass, CG height, front fraction, Izz / Ixx / Iyy (`mass/massProperties`), built-up
  unsprung model (`mass/unsprungModel`), frame mass and torsional stiffness from the beam FE fit.
- **Envelopes for the Corners stage:** the viable region of every pickup = regulation envelope (front bulkhead / IA
  sizes, cockpit templates T 4.1–4.2 and Percy T 4.3 as the minimum inboard reach including tube OD and tab size,
  FS rule zones) ∩ keep-outs (engine, diff, rack, damper clouds; intake, exhaust envelopes) ∩ station-integration
  preference (pickups on existing stations / multi-function members where possible).

## Objective
Expected FS 2027 points from `fsScoreCar` ('qss', the sealed context), via a response surface over the quantities the
lap sim actually sees — [front fraction, CG height, total mass, wheelbase, torsional stiffness] per aero configuration
(none / front / full) — minus a yaw-inertia price (the QSS cannot see Izz; priced from the transient slalom), the
P10 option once the Monte Carlo layer is wired in. The surface is REBUILT with `fsScoreCar` (the existing
`optimizeFrameLayout` surface predates it; one scorer rule).

## Constraints (hard)
- FS 2027 frame rules (`rules/checkFrameRules`): hoops, bracing, side impact, bulkhead, cockpit templates, Percy.
- Packaging: engine / diff / rack / damper clouds vs frame tubes and each other (≥ 15 mm), engine drop-out path,
  diff sprocket above the rear-post lower lateral, chain centre distance and scatter-shield room (T 7.3).
- NEW — CV joints: half-shaft plan AND elevation angle at static and over the full heave / roll travel (≥ 25 mm
  jounce, 50 mm usable travel, T 2.5.1), and plunge (length change) over travel, each within the CV joint's rated
  articulation and plunge. HARD constraint (user, 15 Nov 2026) at TYPICAL published values until the joint is chosen:
  articulation <= 12 deg (RCV FSAE kit, Design Judges guide), 22 deg reported (Taylor small tripod, the spec's
  chassis.cvMaxAngle_deg), plunge +/- 12 mm (GKN motorsport plunging joints +/-8..20). Implemented in stageLayoutMass
  evaluate mode (pure-heave sweep over car.design.travelDesign_mm); the corner stage replaces the sweep with every pose.
  The inboard point is the CAD diff row (user: hpRear.driveshaft.inboardPoint [1520 60 155.8] is a stale placeholder).
  MR002F/G: static plan angle 19.6 deg (diff 162 mm behind the axle) -> FAILS; the re-solve must bring the diff to within
  ~50 mm of the axle line.
- NEW — intake and exhaust: envelopes for the restrictor / plenum / runners above the engine and the header / collector
  / muffler route, moving with the engine pose. DATA NEEDED: intake and exhaust layout intent (or envelopes).

## Method
Existing `opt/optimizeFrameLayout` pattern (search on algebra over the surface, patternsearch multistart, rules as
penalised constraints, beam-FE torsion fit), extended with the new variables and constraints, wrapped as
`stageLayoutMass(spec, in, rc)` with a gate (rules pass; weight distribution and CG within the sourced target band;
CV constraints satisfied) and a view for the Mass & layout dashboard page (M5: `vizMassLayout`, `vizMassBudget`,
`vizLayoutLoop`). Legacy mode reproduces MR002F's stations exactly (no search) so the stage can run on the current car.

## Status (15 Nov 2026, late)
- Part 1 DONE: `solveline/stages/stageLayoutMass.m` evaluate mode (registered), tests/solveline/test_stageLayoutMass.m.
  MR002G verdict: 4 frame / packaging rows fail with tolerance (helmet 48.2 < 50, belt -20.007, heel -6.9 mm, rim 2.9 mm),
  half shafts outside the CV limits (19.9 deg over travel). The user trusts the rule layer; the helmet line will be
  measured in CAD (not blocking).
- Scorer: FS2027_ctx_v2b scores the car's own CoP (L-S5-aeroCop), so front fraction and CoP are SEPARATE surface inputs.
- Part 2 next: the surface over [frontFraction cgH mass wheelbase K CoP] (tests/results/s6_surface_job.m: 64 LHS + 16
  hold-out, GP, wide bar box), after the bar-search check (s6_bargrid_job.m: the CoP scan jumps ~20 pts between bar
  corners).

## Order of work
1. Response surface with `fsScoreCar` (stage-cached; ~35 scores).
2. Wrap `optimizeFrameLayout` as the stage; legacy mode reproduces MR002F; tests.
3. Engine / diff pose variables (height, pitch) moving clouds and mounts; CV plan + elevation angle and plunge over
   travel; intake / exhaust envelopes.
4. Gate + view + Mass & layout page.

## Frame mass (15 Nov sensitivity)
MR002G: frame row 32.8 kg vs the < 28 kg gate; dP/dm_frame = −1.63 pts/kg uncapped, −1.18 capped (bars frozen).
Frame member logic for the beam FE is to be defined with the team (open question 3) — a dedicated session.
