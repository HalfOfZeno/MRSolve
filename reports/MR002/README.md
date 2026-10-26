# MR002 — MR001 re-solved on the frame-driven pickup constraints (26 Oct 2026)

`carMR002()` = `carMR001()` (same ledger, setup candidates from run 4) + the CAD iteration's constraints
(`car/carMR002.m`) + `MR002_geometry.mat` (the designed corners). Script: `tests/dev/dev_mr002_design.m`
(`MR002_FRONT=keep` reuses the last front). Per-point pickup boxes: `car.chassis.cornerBoxFront_mm / cornerBoxRear_mm`
(`opt/ranked/rankedCornerVariables.m`).

Constraints: front upper-rear leg on the front hoop at the upper-SIS node (416, ±212.5, Z 339..394); front lower-rear leg
on the front-hoop LEG (416, ±212.5, Z 83..200 — run 1 at the base Z <= 110 cost caster −4°, anti-dive 1 %, Ackermann −88 %);
rear upper-front leg on the main hoop (1223, ±270, Z 339..394); rear lower-front leg at the main-hoop base (1223, ±270,
Z 83..200); both rear-arm rear legs on the brace post X 1660 (ASSUMED) straddling the half-shaft (Z >= 316 / <= 196);
rack X −290..−150, |Y| <= 135, Z 205..225; front pickups |Y| 212..225, rear |Y| >= 265; wheelbase / tracks fixed.

## Runs
- run1: both feasible; front caster −4.3, anti-dive 0.7 %, KPI 12.9, Ackermann −88 %; shaft hits the upper-rear leg (−18 mm).
- run2: front lower-rear leg freed up the hoop leg → caster 3.1, anti-dive 20 %, KPI 8.0, scrub 20, trail 20, bump steer 0.008, Ackermann −41 %; rear post legs at Z 304 / 194 → shaft 16 / 25 mm to the rear legs.
- **run3 (current)**: rear re-solved with ±60 mm straddle → shaft clearance 28 / 25 mm to the upper / lower rear legs; rear
  bump steer 0.000, KPI 4.6, scrub 30, anti-squat 15, RC 42 mm (front 47 — ranked band 0..75 / 10..100; MR001 was 2 / 8);
  events (run-4 setup) skidpad 4.653 / autocross 66.49 / endurance 69.40 s vs MR001 4.659 / 66.57 / 69.48.
- Open (need team input): Ackermann −41 % (rack |Y| <= 135 with X <= −150 puts the tie-rod outer inboard of the kingpin);
  tie rod sweeps 1 mm into the assumed pedal box [−150..250, ±130, 70..330] at full lock (rack at X −162); half-shaft plan
  sweep 22.4° vs 22 with the diff output at X 1712 (20.4° at X 1697); joint angles 22.7° in / out.
