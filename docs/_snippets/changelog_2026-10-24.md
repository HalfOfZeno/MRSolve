## 2026-10-24 — Designing around the missing data: tyre prior + robustness, solver-driven aero targets, mass-layout optimizer, steering decision, fresh geometry

The team has no TTC data, no CFD and no chassis CAD yet. This session turns each of those gaps from a "placeholder number" into a **design-under-uncertainty workflow**, so decisions can be made now and shown to survive the uncertainty.

### Tyres — `tires/tire_params_prior.m`, `tires/tireEnsemble.m`, `sweep/tyreRobustness.m`
- `carDefault` now uses `tire_params_prior()`: the same MF 5.2 parameter set, re-anchored on what a Hoosier-class 18×7.5-10 slick delivers **on asphalt** (μy 1.50 / μx 1.62 at Fz0, load sensitivity −0.35 / −0.30; the old 1.75 was belt-level and gave a 4.35 s skidpad). Every uncertain coefficient carries an explicit **box** (`tp.unc`): grip level λμ 0.85–1.08 (scales the whole μ(Fz) curve, Pacejka's λμ), load sensitivity as the ratio pDy2/pDy1 ∈ [−0.24, −0.15] (bounded so μ·Fz keeps rising to 2500 N — a box that is inconsistent with the model's own physics checks is worthless), cornering/slip stiffness ±25 %, camber sensitivity, relaxation length.
- `tireEnsemble` builds nominal + one-at-a-time lo/hi + Latin-hypercube joint scenarios across the box; `tyreRobustness(car | {name, car; …})` runs every design through them and reports nominal / mean / worst points, a tornado per tyre factor, and — the number that matters — the **win rate**: how often the same design wins across scenarios. A decision is tyre-robust when its ranking does not flip anywhere in the box.
- First result (default car, 23 scenarios): nominal 519 pts, worst 396 (λμ-lo), sd 46; grip level swings ±120 pts and dominates every other tyre unknown by ~15×. Stiffness and relaxation show zero QSS sensitivity (they act on the transient model only), as expected.
- `scoring/benchFromCar(car, 0.97)`: a relative benchmark ("a rival 3 % quicker") so points-based studies work before real event results exist.

### Aero — `aero/designAero.m`
- Lets the lap-time solver set the aero **design targets** before CFD: ClA sweep per assumed L/D (2.5 / 3.5 / 4.5 — poor / typical / good FSAE wing+undertray packages, Katz ch. 6–7), CoP sweep (points-best share, speed-neutral share from the GGV balance drift 10→25 m/s, and the static mass-balance share — the textbook neutral point), grip-robustness of the ClA choice across the tyre box, and **wing sizing inside the FSAE 2027 T.7 envelope** (T.7.5 length, T.7.6 width = outer front tyre faces / inner rear tyre faces in the Rear Aero Zone, T.7.7 heights 250/500/1200 mm) from CL3D values a multi-element endplated wing reaches (front 2.8 in ground effect, rear 2.4, floor 0.8/m²). The target ClA is min(points knee, what the box can physically deliver).
- Result: points rise ~+11/m² of ClA at nominal grip, still rising at 4 m² for every L/D; at high grip the optimum drops to ~2 m² (drag starts to cost) — downforce is worth more the less grip the tyre has. Points-best CoP = 0.35 front, speed-neutral 0.40, mass balance 0.45: the aero balance should sit **rearward of the mass balance** on this car (the default is slightly oversteer-balanced at speed).

### Mass layout — `mass/layoutEnvelope.m`, `mass/optimizeMassLayout.m`
- Component **masses are inputs** (CBR600RR, Ohlins TTX25s, radiator, battery…), **positions are design variables** boxed by `layoutEnvelope` (chassis envelope + rules: engine aft of the firewall T.1.8, fuel outside the cockpit, pedal box 25 mm from the AIP F.8.6.3, wings in the T.7 zones). The driver and wheels are never moved.
- Method: the QSS lap sim sees mass only through (m, frontFraction, cgHeight), so points are swept once on that 2-D grid (`R.map`, ~40 runs) and the layout is then fast algebra — patternsearch over positions maximising interp2(points) − wIzz·Izz (yaw inertia priced because the QSS cannot see it).

### Steering — DECISION
- `car.steering.rackTravel_mm = 1.2 × 87.88 = 105.5 mm` (1.2 handwheel turns lock-to-lock; tag TARGET). Rationale: FSAE practice 0.9–1.5 turns; Smith (Tune to Win, ch. 3) gives ~2 turns / 16:1 as the slowest workable formula-car steering and says faster is better; the 9 m hairpin (D.11.1.1.d) needs ~22°, so 1.2 turns is an overall ratio ≈ 9.8:1. The ranked optimizer sizes the steering arm to reach the hairpin within this travel (hard constraint in `evaluateCornerR`).

### Ranked optimizer — the rear bump-steer fix
- `rankedTargets`: the `bumpSteer` stage's variable hint is now `[tie, lower-arm mounts]` — bump steer is set by the tie rod **and** the lower-arm instant centre, so the subspace-SQP pre-step now moves the DOFs that physically set it (the 23 Oct diagnostic showed the tie rod alone bottoms out at ~6°).
- `tests/dev/dev_ranked_fresh.m`: both corners designed from the **generic seed** (no v6 coordinates), results in `reports/design_2026-10-24/` (hardpoint spreadsheet, drawings, `ranked_fresh.mat`).

### Setup on the fresh geometry — `tests/dev/dev_setup_fresh.m` / `dev_setup_apply.m`
- `optimizeSetup` with the trail-brake constraint (38 min, accepted): springs F 26.3→39.4, R 52.5→26.3 N/mm (2.85 / 2.61 Hz), front ARB to its 400 N·m/deg ceiling (LLTD 0.71), bias 0.65→0.59, camber F −3.2° / R −0.9°. `tyreRobustness` old-vs-new: the new setup wins **all 19 tyre scenarios** (+18 pts nominal, +18 worst-case) — a tyre-robust decision. K is ≈ −0.1 deg/g (target +0.5…+1.5) → next session.
- Results: `reports/design_2026-10-24/` — `ranked_fresh.mat` (geometry), `setup_fresh.mat` (geometry + setup), `Suspension_Hardpoints_2026-10-24.xlsx`, `setup_sheet_2026-10-24.xlsx`, `drawing_front/rear.png/pdf`, `aero_design.mat`, `mass_layout.mat`.

### Tests
- `tests/tires/test_tire_prior.m`, `tests/sweep/test_design_modules.m` (benchFromCar, robustness ranking, designAero smoke, mass layout boxes/map). Full suite 2026-10-24: **289 passed**, 1 fail (MEX blocked by Windows Application Control), 2 incomplete (desktop).
