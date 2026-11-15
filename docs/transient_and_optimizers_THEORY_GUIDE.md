# Transient model, stability suite and optimizers — theory and code guide

*MRSolve (then FSAE_SimSuite), Phase 2–3 (Sep–Oct 2026). Companion to `lapsim_THEORY_AND_DESIGN_GUIDE.md` (the quasi-steady-state solver) and `kinematics_THEORY_AND_CODE_GUIDE.md` (the corner solver). Read those first for the tyre model, load transfer and the corner kinematics; this guide starts where they stop.*

## Table of contents

1. Why a second solver (what the QSS cannot see)
2. The 7-DOF two-track model (`lapsim/transient/`)
   - 2.1 States, frames and sign conventions
   - 2.2 Suspension forces: wheel-rate integral, dampers, bars, bump stops
   - 2.3 Vertical loads: unsprung split, roll-centre transfer, anti-geometry
   - 2.4 Steer, camber, compliance and the tyre call
   - 2.5 Relaxation (why the tyre states exist) and low-speed damping
   - 2.6 Wheel spin, driveline and engine inertia
   - 2.7 Body equations
   - 2.8 Tyre thermal model (28-state build)
   - 2.9 The compiled step (MATLAB Coder) and the `hold` flag
3. The driver model
4. Constrained steady turns and the yaw-moment diagram (Milliken Moment Method)
5. The manoeuvres: step steer, slalom, trail-braking entry, `stabilitySuite`
6. Sensitivity: one-factor sweeps, 2-D maps, global (LHS / SRC / PRCC / Sobol)
7. The optimizers
   - 7.1 Corner geometry (`optimizeCorner`): bump steer and steer authority
   - 7.2 Setup on event points (`optimizeSetup`)
   - 7.3 Dampers on the transient manoeuvres (`tuneDampers`)
   - 7.4 Whole car with the robustness gate (`optimizeCar`)
   - 7.5 The ranked (lexicographic) corner optimizer (`optimizeCorner(..., 'method', 'ranked')`)
   - 7.6 The ranking study (`rankingStudy`): what each geometry quantity is worth in points
   - 7.7 Driveline: sprockets and chain on the event points (`optimizeDriveline`)
   - 7.8 Holding parameters: `opts.fixed` on every optimizer
8. CAD round trip (`cad/`)
9. What is PLACEHOLDER in all of this
10. Tests that lock the physics
11. The whole-car layers (14 Oct 2026): mass, structure, steering, aero, driveline, manufacturing outputs
12. Courses the team may meet: rule-feature generation and the Monte Carlo (16 Oct 2026)

---

## 1. Why a second solver

The QSS lap simulator answers "how fast can this car go around this track if the driver is perfect and the car is always in equilibrium". That is the right question for points, and it is why the setup optimizer runs on it. It cannot answer:

* **Is the car stable?** In a quasi-steady state the yaw moment is zero by construction. Whether a small disturbance grows (oversteer past the critical speed) or decays needs the yaw dynamics: inertia `Izz`, the yaw-rate dependence of the slip angles, and the time the tyres take to build force.
* **What do the dampers do?** Nothing, in a steady state. They only act on body *velocities*.
* **What happens on corner entry?** Trail braking is braking and cornering changing *together over time*: the rear load drops while the lateral demand rises. The QSS sees the envelope, not the path through it.
* **Does the driver have enough steering?** Slaloms at the D.11 cone spacing are a frequency-response question.

So Phase 2 added a 7-degree-of-freedom two-track model: the body in yaw, lateral, longitudinal, heave, roll and pitch (6 rigid-body DOF, with the longitudinal one shared with the driveline) plus four wheel spins, plus first-order "relaxation" states for each tyre's force. It uses the same `car` struct, the same tyre model, the same corner kinematics (as lookup tables) and the same load-transfer conventions as the QSS, so the two agree at 1 g within 0.3 % (test `testSteadyCornerLoadsMatchQss`).

## 2. The 7-DOF two-track model

Files: `transientBuildModel.m` (car → model struct `M`, everything pre-tabulated), `transientDerivs.m` (the right-hand side `xdot = f(x, ctrl, M)` plus a diagnostics struct), `transientStep.m` (one RK4 step, the function MATLAB Coder compiles), `transientStateNames.m`.

### 2.1 States, frames and sign conventions

| index | state | unit | note |
|---|---|---|---|
| 1–3 | X, Y, ψ | m, m, rad | position and heading in the ground frame |
| 4–6 | u, v, r | m/s, m/s, rad/s | body-frame velocities: x forward, y LEFT, yaw LEFT positive |
| 7–9 | z, φ, θ | m, rad, rad | heave (up +), roll (LEFT side DOWN +), pitch (nose DOWN +) |
| 10–12 | ż, φ̇, θ̇ | | |
| 13–16 | ω FL FR RL RR | rad/s | wheel spin |
| 17–20 | Fy,lag | N | relaxed lateral tyre force (section 2.5) |
| 21–24 | κ,lag | – | relaxed slip ratio |
| 25–28 | T FL FR RL RR | °C | bulk tyre temperature (section 2.8) |

Corner order is always FL FR RL RR. `M.sgn = [1 −1 1 −1]` converts between *per-wheel* quantities (SAE: toe-out positive, camber positive = top out) and *body-frame* quantities: a left wheel toed out steers left (+), a right wheel toed out steers right (−). The tyre model takes **ISO inclination**, so the per-wheel SAE camber `gam` becomes `gI = −sg .* gam` before the call — getting this sign wrong makes the car asymmetric left/right (test `testCamberEnvelopeIsSymmetric`).

The control vector `ctrl = [δ thr brk gear cut FxTotPrev hold]` is what the driver model (or a manoeuvre script) feeds in each step: road-wheel steer, throttle 0–1, brake 0–1, gear, a shift-cut flag, the previous step's total longitudinal force (for the anti-geometry term, section 2.3) and the `hold` flag (section 2.9).

### 2.2 Suspension forces

Each corner's wheel travel follows from the body pose: `w = z − x_s·θ − y_i·φ` (positive up on the body side), travel `trv = −w`. The corner sweeps from `carDerive` give the wheel rate `k_w(trv)` (spring through the motion ratio, including its change with travel) as a table; the spring force is then **the integral of the wheel rate**, `F_k = ∫ k_w d(trv)` (`M.FkTab`, built with `cumtrapz`), not `k_w(trv)·trv`. With a progressive motion ratio the two differ by several percent at full travel (test `testSpringForceIsIntegralOfWheelRate`). The static preload `M.Ws` is added and the total is clamped at zero: a coil spring cannot pull the wheel down.

Dampers come from the real Öhlins TTX25 curves at the adjuster positions in `car.setup.damper` (`computeDamperForce`, through the motion ratio, tabulated vs wheel velocity). Anti-roll bars add `±K_arb·φ_axle/t` where `φ_axle` is the axle's own roll from the two travels (not the body roll — they differ when the tyres deflect unequally). Bump stops are a stiff linear spring past the travel limits in `car.suspension`.

### 2.3 Vertical loads

The tyre load at each corner is

```
Fz = W_unsprung + F_susp + ΔFz_lat + ΔFz_direct
```

`F_susp` is what the suspension pushes on the wheel (section 2.2). `ΔFz_lat` is the *geometric* lateral transfer that bypasses the springs: the part of the axle's lateral force that goes through the roll centre, plus the unsprung mass's own inertia at its CG height `z_U`:

```
ΔFz_lat,axle = ∓ [ (Fy_axle − 2 m_u a_y) h_RC + 2 m_u a_y z_U ] / t
```

with `h_RC(φ)` from the roll-centre migration table and `a_y` estimated from the current tyre forces. This is the same three-term Milliken split as `vd/four_corner_loads.m` in the QSS, which is why the two agree (test `testSteadyCornerLoadsMatchQss`).

`ΔFz_direct` is the anti-geometry term: under braking (`FxTotPrev < 0`) a fraction `antiDive` of the sprung longitudinal transfer goes straight to the front tyres and `antiLift` to the rear; under drive `antiSquat` at the driven axle. The unsprung part of the longitudinal transfer (`m_u` at `z_U`) is always direct. What goes direct does **not** pitch the body — the `M_pitch` equation below uses the complement.

**Wheel lift.** If the sum comes out negative the tyre carries nothing (`Fz = 0`) and the deficit is pushed back into the body (`F_body = F_susp + lift`): the other three corners still carry exactly the weight (test `testLiftedWheelConservesVerticalForce`).

### 2.4 Steer, camber, compliance and the tyre call

Per wheel, toe and camber come from the kinematic tables at the current travel (`M.toeTab`, `M.camTab` from the corner sweeps) plus static toe, plus body roll for camber-to-ground, plus — Phase 3 — the **elastokinematic compliance**:

```
toe   += compToeFy · (sg·Fy,lag)
camber += compCamFy · (sg·Fy,lag)
```

`sg·Fy` is the lateral force *outboard* on that wheel. The outside wheel of a turn is pushed inboard by the road, so with `toePerFy > 0` the loaded wheel toes **in** under load. On the rear that steers the rear into the turn and adds understeer; on the front it steers the front further in and removes understeer (test `testRearComplianceShiftsUndersteer`). The values live in `hp.compliance` (registry rows `geometry.hpFront.compliance.*`, bounds ±3e-4 deg/N ≈ ±0.45° at 1.5 kN) and are PLACEHOLDER zero until the team measures them on a rig; a real upright gives the loaded wheel positive camber under an inboard force, i.e. a negative `camberPerFy` in this convention. `toePerMz` (aligning-moment compliance) is deliberately not used: the aligning moment is an algebraic output of the same tyre call, so it would need its own relaxed state.

The slip angle uses the steered wheel velocity (`α = atan2(−Vy_wheel, max(Vx_wheel, v_min))`), the slip ratio `κ_ss = (ωR − Vx)/Vx`. Both go through the MF 5.2 model `tireForces` with the load, the ISO inclination and the validity clamps; the forces are scaled by `sFz` when the load is outside the fitted envelope and by the thermal grip multiplier (section 2.8).

### 2.5 Relaxation and low-speed damping

A tyre does not produce its steady-state force the instant the slip angle changes: the carcass has to deflect over a *relaxation length* σ (≈ 0.3–0.6 m for an FSAE tyre). The model carries the lateral force as a state with

```
dFy,lag/dt = (Fy_ss − Fy,lag) · Vx / σ_y
```

and the slip ratio the same way with `σ_x` and the rate `max(|ωR|, Vx, 1)/σ_x` (so a spinning wheel at a standstill still relaxes). This is what gives the car its yaw phase lag, its step-steer overshoot and its slalom phase angle (section 5); it also makes the equations stiff at low speed, where `Vx/σ → 0`.

At standing starts the wheel-spin / force-relaxation pair oscillates (the force lags the slip, the slip overshoots). Pacejka's remedy is a **slip-velocity damping** term at low speed: an extra force `k_V · (ωR − Vx)` with `k_V = 1.4·sqrt(K_x I_w / σ_x)/R` (critical damping of the wheel–tyre oscillator), faded out between 3 and 6 m/s and clamped so the total never exceeds `μ_x Fz`. It took the Acceleration event from 3.99 s (oscillating launch) to 3.79 s.

### 2.6 Wheel spin, driveline and engine inertia

Each wheel obeys `I_w ω̇ = T_drive − T_brake − Fx R`. Drive torque comes from the same engine map, gear ratios and differential model as the QSS (`M.Te`, `M.gearLUT`, shift cut `shift_cut_s` = 80 ms during which torque is zero). The engine's own inertia referred to the driven axle couples the two driven wheels: solving the 2×2 system `[I_w + c, c; c, I_w + c]·[ω̇1; ω̇2] = [T1; T2]` with `c = ¼ I_e ratio²` (test `testEngineInertiaCouplesDrivenWheelsOnly`). Brake torque follows the bias and the pedal, with the ABS / TC logic in the driver acting on `κ_ss`.

### 2.7 Body equations

```
m (u̇ − v r) = ΣFx_body − F_drag ,   m (v̇ + u r) = ΣFy_body
I_zz ṙ   = Σ (x_i Fy_i − y_i Fx_i) + Σ Mz_i
m_s z̈   = Σ F_body − m_s g − F_down                      (F_down pushes the body DOWN onto the springs)
I_xx φ̈  = −Σ y_i F_body,i − m_s a_y h_P + m_s g h_P φ    (roll about the roll axis, h_P = CG height above it)
I_yy θ̈  = −Σ x_s F_body − Σ x_s ΔFz_direct − Fx_s h_s + F_down,F a_s − F_down,R b_s − F_drag h_s
```

`F_body` is the suspension force *including* any lifted-wheel deficit; the pitch equation subtracts the direct anti-geometry load because that part never went through the springs, and `Fx_s` is the sprung share of the longitudinal force. `a_y` is the lateral acceleration implied by the tyre forces, `F_down` the downforce at the centre of pressure, `h_P` the sprung CG height above the roll axis at the CG station.

### 2.8 Tyre thermal model (OFF by default)

Each tyre is one thermal mass:

```
C dT/dt = P_slip − (h0 + h1·V)(T − T_amb) ,   P_slip = |Fx Vsx| + |Fy Vsy| + C_rr Fz Vx
grip(T) = max( 1 − k_T ((T − T_opt)/T_w)² , 0.6 )
```

`grip` multiplies Fx, Fy, Mz and the friction cap. The grip bell is symmetric around `T_opt` and floored at 0.6 so a stone-cold or overheated tyre still has something; the heat capacity, cooling coefficients, optimum and width are all **PLACEHOLDER** (`car.tires.thermal.*`, registry rows) until tyre-temperature data exists. Laps start at `initial_C` (cold), manoeuvres and the yaw-moment diagram on warm tyres (`man.tyreT0_C`, default `T_opt`). With the model off (`enabled = false`) `grip ≡ 1`, `Ṫ ≡ 0` and every result is bit-identical to before (test `testDefaultsAreOffAndInert`). The lap-sim trace dashboard shows a tyre-temperature tile when it is on, and `res.transient.summary.tyreTmax_C` / `tyreTend_C` carry the numbers.

With the placeholder values a tyre sliding at the limit at 14 m/s generates ≈ 3 kW of slip power against ≈ 3 kW of cooling at `T_opt` — but a lap only slides part of the time, so the lap-average temperature with these numbers settles around 40–55 °C (grip 0.82–0.94): **"thermal on" is structurally slower than "off" until the parameters are measured**, and the thermal time constant C/h ≈ 40 s means a cold-start lap never reaches the optimum. The grip multiplier scales the whole force curve (cornering stiffness included), which is simpler than the MF λμ scaling and good enough until data exists; all the slip power goes into the tyre (no road share).

### 2.9 The compiled step and the `hold` flag

`transientStep(x, ctrl, M, dt)` does one RK4 step of 2 ms; `transientCompile` builds `transientStep_mex` with MATLAB Coder (≈ 25× faster). `transientMexOk` compares the MEX with the `.m` version at one straight-running state before every use — it catches a MEX built for a different state count or struct layout, not every possible divergence, so **rebuild after editing `transientDerivs.m`, `tireForces.m` or `lut1m.m`** (and `clear transientStep_mex`). Called with `dt = 0` the MEX returns the derivatives and the diagnostics without stepping — that is how the steady-turn solver evaluates the model.

`hold = 1` (the 7th control) removes the longitudinal load transfer from the force balance: it is what a **constrained** steady turn means (the speed is held by an unmodelled force, section 4), and is also useful for debugging.

## 3. The driver model

`transientLapSim` drives the model along the QSS speed profile of the same car and track (so the QSS is the *target* and the transient result shows what the driver could actually do): a curvature feed-forward steer `atan(L κ)` with the understeer correction, a heading error term, a Stanley cross-track term, an integral term, a sideslip counter-steer term (`+0.5·β`, steering toward the velocity vector — test `testCounterSteerFollowsVelocityVector`), a 40 ms arm lag and a rate limit. Two guards keep it physical:

* **Front-slip guard** (`driverSteerGuard`): the commanded steer is clamped so the filtered front slip angle stays inside the tyre's peak slip angle — a human does not keep winding on lock once the front is saturated. This is what cured the understeer spiral on the skidpad (ratio 1.124 → 1.07).
* **Run-wide speed feedback**: the target speed is scaled by the lateral error history, so a driver who keeps running wide slows down.

Throttle and brake follow the QSS longitudinal demand with TC / ABS on `κ_ss`, a 0.6 throttle cap at a standing start (D.9 launch) and rpm-hysteresis shifts with the shift cut. `maneuverSim` is the same loop with a prescribed path and speed function for the manoeuvres.

## 4. Constrained steady turns and the yaw-moment diagram

`steadyStateTurn(M, V, β, δ)` finds the body pose `[a_y z φ θ]` at which the model is in equilibrium with the yaw rate tied to the lateral acceleration (`r = a_y/u`, i.e. `v̇ = 0`), heave/roll/pitch accelerations zero, every wheel free-rolling at its own steered velocity and the relaxed tyre states at their steady values. The residual yaw moment `N` is what the diagram plots. It is a 4-variable Newton iteration with a chord Jacobian (refreshed every three steps), backtracking and a trust region; `converged = false` points are returned as NaN by the callers rather than plotted.

`yawMomentDiagram(car, V)` sweeps β and δ (δ range from the Ackermann angle at 2 g, so the grid fits the speed), warm-starting each column from its neighbour, and extracts:

* the **trim line** (`N = 0` for each δ, found by continuation from the origin so it never jumps to the drift branch),
* the **understeer gradient** `K` from `trimSteer` at 0.1–0.5 g (the slope of steer vs lateral g minus Ackermann),
* the **limit** (maximum trimmed a_y) and the **stability index at the limit** `∂N/∂β` there (**positive = stable** / front-limited push, negative = the rear lets go first),
* the **static margin** `∂N/∂β` at the origin (positive = statically stable; what `optimizeCar` gates on at 20 m/s). Both derivatives are NaN when either of their two steady-turn solves did not converge.

For the v6 car: K ≈ −2 deg/g (oversteer) from the toe curves, critical speed ≈ 20 m/s — that is the finding that drove the Phase 3 geometry optimizer.

## 5. The manoeuvres

* **Step steer** (`maneuverStepSteer`, ISO 7401 style): steer to the angle that gives a target lateral g, from the trimmed state. Reports rise time, overshoot, settling time, the equivalent damping ratio `ζ_eq` and the sideslip peak.
* **Slalom** (`maneuverSlalom`, cone spacing per D.11.1.1.e, 7.62–12.19 m): a sine-like path at a given speed; reports the path error, the steer and yaw-rate phase lag, the sideslip growth across the cones and — by bisection — the maximum speed at which the car still makes it, with the limiter (front saturation, rear saturation, steer rate) taken from the failing run.
* **Trail-braking entry** (`maneuverTrailBrake`): a straight into a corner of radius R, braking on the QSS friction-limited profile and then braking `lateBrake_m` metres later; reports the yaw-rate overshoot, the rear friction margin at the apex and `findLateLimit` — how much later the driver can brake before the car spins. For v6 at R = 12 m: 26 % overshoot, rear margin ≈ 1 %, spins 2.9 m later.
* `stabilitySuite` runs all of these plus the diagrams at 10 / 15 / 20 m/s and writes plain-language findings with verdicts (`S.findings`, the Stability page).

## 6. Sensitivity

`sweepMetric(car, metric, eventOpts)` is the one place a "number from a car" is defined: an event time, the points of all events, a stability metric (K, static margin, late-brake limit, slalom max speed…) or a function handle. Everything below calls it, and `carRederiveTotals` keeps the mass totals consistent whenever a mass component is swept.

* `carSensitivity` — one-factor-at-a-time tornado over any registry paths, hardpoints included (`geometry.hpFront.tie.inner0(3)` style indices; `hardpointRegistry` lists the 66 coordinates).
* `carSweep2D` — two-parameter maps with NaN on failed points.
* `carGlobalSensitivity` — Latin-hypercube sampling with standardized regression coefficients, partial rank correlations and Saltelli / Jansen Sobol indices (first-order and total), `parfor` when a pool exists. Use it when the OFAT tornado hides interactions (springs × bars, bias × anti-dive).

## 7. The optimizers

### 7.1 Corner geometry — `optimizeCorner`

Particle swarm (method `pso`, the default and the only one with every constraint below; `pso+patternsearch` is the older two-stage search without the steer constraint or the axis tilt) over every corner hardpoint except the wheel centre, with a ±30 mm box (±120 mm for the two tie-rod points — curing bump steer needs the inner point to move into the wishbone plane) and the wishbone axis tilt as a free variable. The cost is `computeCornerDesignTargets`: weighted squared distances to the bands in `kinematicTargets` (camber gain, roll-centre height and migration, motion ratio and its progressivity, scrub, caster, KPI, roll balance, anti-geometry, **bump steer** — the worst |toe slope| over ±25 mm, target < 0.02 deg/mm, weight 3 — and, front only, **steer authority**).

Steer authority is the **outer** wheel's road steer at full lock. The left wheel is solved at rack = [−full −half 0 +half +full]; toe-in relative to rack 0 is the left wheel being the outer wheel of the turn, toe-out the inner. (Until 2026-10-05 the suite reported max|toe|, i.e. the inner wheel, which pro-Ackermann inflates; the v6 numbers are inner 8.9°, outer 8.6°.) The target comes from the hairpin geometry (`rules/hairpinSteerNeed.m`): the outermost point of the car runs on the 4.5 m circle, so the outer front wheel's no-slip steer is asin(L/R_of) = 20.4° for the v6 dimensions, plus 1° for the slip angles at hairpin speed → **21.4°**; the inner wheel would need 27.9° at full Ackermann. `rackTravelForTarget_mm` is a secant estimate through the half- and full-lock outer angles.

Hard constraints (penalised at weight 200, the margins returned in `result.constraintMargins` / `constraintsOk`, and `optimizeCar` applies a geometry only when they all hold): V.3.1.1 usable travel, shock stroke, motion-ratio sign, chassis / side-impact packaging and link-to-tyre clearance on the steer × bump grid, the fraction of the sweep grid that converged, and the steer authority on the front, where a solve that fails at full lock counts as **zero** authority (the swarm had learnt to park on full-lock failures that the old two-point grid scored as "unknown"). The rules (`checkRules`) are evaluated on the result, not inside the swarm.

What it found on the v6 front (swarm 30 × 30, outer-wheel definition, 5 Oct 2026): see `tests/results/opt_front4.txt` and the CHANGELOG for the rack-travel table — the short version is that with the 80 mm placeholder rack travel, bump steer and steer authority **conflict**, and the rack's lock-to-lock travel is the team's decision that unlocks both. The rear went from +0.053 to +0.019 deg/mm. The remaining oversteer after the geometry is the roll-stiffness / tyre balance, which is the setup optimizer's job.

### 7.2 Setup on event points — `optimizeSetup`

Variables are any registry paths (default: both spring rates, both bars, brake bias, static camber) with their registry bounds. Objective: the FSAE points of the four dynamic events (D.9–D.13 formulas with the benchmark `T_min` values when given, otherwise a points-weighted relative time loss), from the QSS solver; the rules check is a hard constraint (a failing car gets a penalty, never the answer — test `testSetupOptimizerRejectsRuleBreakers`). `surrogateopt` (default) or `patternsearch`; spring rates are snapped to the Öhlins catalog at the end, and the snapped point is re-run — if it fails the rules or is no better than the start, the start is kept (`result.note`). Then the transient model re-checks the answer: `'check'` (default) runs the yaw-moment diagrams at 15 / 20 m/s and the trail-braking entry before and after and rejects a less stable car (returns the original, `result.accepted = false`, reasons in `result.stabilityReasons`); `'constrain'` puts the same metrics inside the loop as a penalty on the points scale (K outside −0.5 … 3 deg/g: 20 per deg²/g²; negative static margin at 20 m/s: 0.5 per N m/deg; trail-braking overshoot past 30 %: 0.5 per point, +10 for a spin, +5 per metre run wide; +50 when any metric is NaN). `optimizeCar` uses `'constrain'` for its setup stage (the first whole-car run with `'off'` doubled the trail-braking overshoot) and `'off'` in quick mode.

The "worse" test is one function, `opt/private/stabilityWorse.m` (test `test_stability_gate`): a metric counts as worse when it dropped by more than the tolerance **and** ended in the bad zone (K by 0.5 deg/g and below −0.5; static margin by 50 N m/deg and below 0), the late-brake limit may shrink to 70 % but not vanish, the trail-braking overshoot may not grow by more than 10 points once past 30 %, and a NaN after is always worse.

### 7.3 Dampers — `tuneDampers`

A grid over the real adjuster detents (`LSClickOptions`, `HSTurnOptions`), each point scored on the transient manoeuvres: slalom path error (/0.3 m), step-steer settling time (/0.5 s), trail-brake yaw overshoot (/30 %) and peak roll / pitch rates (weight 0.3), +10 if anything spun. It is the only optimizer that lives entirely on the 7-DOF model, because the QSS cannot see a damper.

### 7.4 Whole car — `optimizeCar`

Geometry (front, rear) → setup → dampers, each stage its own optimizer with its own constraints (a corner result is applied only when its rules pass **and** its hard-constraint margins hold; a setup result only when its own re-check accepted it), then a before / after **robustness gate**: the result is rejected (the original car returned, with the reason in `result.report`) if any gated rule fails, `stabilityWorse` says so (section 7.2), or the points-weighted event time got worse by more than half a point. `designReport` writes the whole story (parameters with source tags, kinematics vs targets, events, rules, stability findings, tornado, optimizer summary) as Markdown + PNG.

### 7.5 The ranked (lexicographic) corner optimizer — `optimizeCorner(..., 'method', 'ranked')`

Added 8 Oct 2026 from the rebuilt FSAE_Suspension_Sim. The PSO optimizer of 7.1 improves the car's own corner inside a ±30 mm box against one weighted cost; the ranked optimizer answers a different question — *what corner would you draw from scratch* — and refuses to trade targets against each other. It starts from a generic seed built only from the car's dimensions (`opt/ranked/seedCornerR.m`: wheel centre from wheelbase and track, ball joints 95 mm above and below it, mounts on the frame side at the chassis half-width plus the pickup standoff, a mid-range apex angle), then takes the targets of `opt/ranked/rankedTargets.m` **one at a time**: stage *k* minimises its own error while every earlier stage is held within the error it achieved plus its tolerance (`opt/ranked/lexOptimize.m`: up to six particle swarms seeded around the current design, the last three twice as wide, each polished by SQP, stopping as soon as the target is met; the later stages' errors enter at 1e-4 weight only to break ties). A stage can therefore never undo an earlier, more valuable one, which is why the order matters.

The order is the ranking study's (`opt/rankingStudy.m`, section 7.6): the two quantities the lap sim can value — the roll-camber coefficient (lower is better everywhere, floored at 0; the `maxHeaveCamber_deg` hard limit caps what that costs in heave, braking and aero, which the QSS now also sees through `tires/camber_to_ground.m`) and the roll-centre height (the band the lap sim values within 0.25 points of its best) — first, by their points at stake, then the quantities the lap sim cannot see in the order of their effect on the tyres and the driver: bump steer (rms toe over ±25 mm, target 0 ± 0.02°), RC migration (rms over ±25 mm, 0 ± 2 mm), anti-dive / anti-squat (the team bands), then KPI, scrub, caster, trail and Ackermann at full lock, with the bands of `opt/kinematicTargets.m` so the dashboards and the optimizer agree. The actuation stages follow on the finished wishbones: pushrod, rocker and damper points for the motion ratio at which the **lightest** catalogue spring gives `car.design.rideFreqTarget_Hz` (`opt/ranked/springSetupR.m`), then a 5 % rising rate; `opt/ranked/rollSetupR.m` then sizes the bars for the target front roll share and `car.design.rollGradientTarget_degPerG`, and `optimizeCar` writes springs and bars to `car.setup` as the setup optimizer's starting point.

Hard constraints are feasibility, not penalties (`evaluateCornerR` / `evaluateActuationR`, every g ≤ 0 or the design is not a candidate): all poses solvable over the design travel; apex angles in `car.design.apexAngleRange_deg` and mounts ≥ 50 mm apart in X (a wishbone that can be built); pivot inclination ≤ `maxPivotInclination_deg`; the three upright points inside the rim (radius ≤ rim radius − 20 mm, 20 … width/2 + 40 mm inboard of the wheel plane) and the kingpin ≥ `kingpinLengthMin_mm`; caster, KPI, scrub, trail and anti inside broad plausibility envelopes at every stage so the early stages cannot wander into unbuildable geometry; heave camber ≤ `maxHeaveCamber_deg`; the link segments ≥ `tyreClearance_mm` from the tyre / rim annulus at every pose (heave and the nine rack positions at three travels); linkage ≥ `minGroundClearance_mm` above the moving ground; no pickup inside the cockpit side-structure zone between the hoops (F.6.4.4 / F.7.5.1); front only, the outer wheel at full lock ≥ the hairpin need (`rules/hairpinSteerNeed.m`, D.11.1.1.d) and trail > 0 for self-centring. Actuation: the damper at its ride length (±0.5 mm), ≥ 50 mm of V.3.1.1 travel inside the stroke with ≥ 20 mm droop / 25 mm bump, progression 1.0 … 1.15, rocker arms ≥ 30 mm on a 30 … 60 mm pivot axis, ≤ 70° of rocker sweep, pushrod ≥ 25° from horizontal, ≥ 10 mm from the upper arm, its outer end within 30 mm of the lower-arm plane, nothing in the cockpit zone.

The solver behind it (`opt/ranked/solveCornerR.m`) is the same closed-form mathematics as `solveCornerPose` (every loop closure a circle–sphere intersection, `circleAngle` on the branch fixed at the reference pose), vectorised over all poses on a lighter corner struct (ball joint + two mounts per arm); `tests/opt/test_ranked.m` holds it to the suite's solver within 1e-6 mm on both v6 corners, damper length included. Its contact patch is the suite's (directly below the wheel centre on the ground plane that moves with the travel), so RC height, scrub and trail are the dashboard numbers. `hpToCorner` / `cornerToHp` convert losslessly (the mounts are placed on the kinematic axis — the v6 rear lower `legPoints` are a drawing placeholder 50 mm off it; `axisPoint` becomes the mounts' midpoint so `hardpointsToXlsx` reproduces them exactly). The result comes back through `optimizeCorner` with the suite's own `computeCornerDesignTargets` diagnostics, the rules check, `result.ranked` (metrics, stage reports, the metric history after every stage for `viz/app/vizStages.m`) and `constraintsOk = feasible`.

What the v6 corners look like through its eyes (8 Oct 2026, `tests/dev/out/dev_ranked_quick.txt`): front — kingpin 93 mm (< 150), heave camber 1.81° (> 1.0), tie-rod outer 195 mm inboard of the wheel plane (> 135), outer lock 8.6° (< 21.4), apex angles the 70 mm placeholder; rear — heave camber 1.85°, apex placeholder. The generic seed violates only tyre clearance and (front) the tie-rod inner inside the cockpit zone; the first stage must clear both before it may improve anything.

### 7.6 The ranking study — `rankingStudy`

What is a roll centre worth? The study (`opt/rankingStudy.m`, the port of the rebuilt sim's `runRanking.m` onto the suite's lap sim) answers it in event points on *this* car: the roll-stiffness split, roll gradient, both roll-camber coefficients and both roll-centre heights are overridden as scalars (which switches the kinematic roll curves off, exactly as `build_vehicle` does for a hand override), coordinate descent takes each to its points-optimal value, then each is swept across its realistic FSAE range from that optimum. Because the front / rear split is set by springs and bars *after* the geometry is fixed, every other sweep re-optimises LLTD at each point (`fminbnd` 0.35 … 0.75): the points that remain at stake are what the geometry itself is worth (`PointsAtStake`), while `PointsAtStakeFixedLLTD` is the naive swing. Points are skidpad + autocross + endurance TIME points (D.10.4 / D.11.4 / D.12.13, endurance on the total time) against a winner 5 % faster than the baseline; acceleration is unaffected by these quantities and static camber is held (the lap sim has no longitudinal or temperature cost for camber, so optimising it only runs to an edge). The table is saved to `reports/ranking/ranking.mat`, `rankedTargets` reads it (and falls back to roll camber first, then the `kinematicTargets` RC band, when it is absent), `viz/app/vizRanking.m` draws it stacked by event with the fixed-LLTD swing as an outline, and the design report prints it as section 8. The full run is 30–60 minutes of lap simulations: launch it with `tests/runInBackground.m`; `opts.quick` is the few-minute first look.


### 7.7 Driveline — `optimizeDriveline`

Added 14 Oct 2026. The chain final drive is the one powertrain number the team actually chooses, and it is bought as two sprockets, not as a ratio. `powertrain/optimizeDriveline.m` runs two passes on the event times: first the final-drive ratio as a continuous variable over its registry range (nine points, parabolic refinement of the minimum), scored as Σ (max event points) × (time / reference time) over the chosen events — Acceleration 100, Skidpad 75, Autocross 125, Endurance 275 — or as minus the real D.9–D.12 points when a bench with `Tmin` values is given; then every integer sprocket pair (front 12–15, rear 32–56 teeth by default) whose ratio lies within ±8 % of that optimum, each re-run through the lap sim and each given a feasible chain by `powertrain/driveline/chainDrive.m` (an even link count from the standard chain-length formula, then the exact centre distance that count gives, and the wrap angle on the small sprocket). The best pair is written to the car as `final_drive`, `frontSprocketTeeth`, `rearSprocketTeeth`, `chainLinks` and `chainCentre_mm` — and only if it is not worse than the starting car. The gearbox ratios are REAL (stock CBR600RR) and are not variables; the gear used at every speed is the lap sim's own best-gear choice, so a shorter final drive is automatically weighed against the extra shift. `powertrain/drivelineSpec.m` is the spec sheet that goes with it: overall ratio and speed at redline in every gear, the gear and rpm at each event's average speed, the differential and its torque bias ratio (a setup variable with no model consumer yet beyond the transient model's open / locked / LSD switch), the half-shaft angles against the CV rating.

### 7.8 Holding parameters — `opts.fixed`

Added 16 Oct 2026. The question the optimizers are asked in practice is rarely "what is the best car" but "we have already bought these springs, the rack is where the chassis puts it, the engine sprocket is 13 teeth — what is the best of the rest". Every optimizer therefore takes the same `opts.fixed` list (`opt/fixedSpec.m` parses it): registry paths such as `setup.springRateFront_Npmm` or `powertrain.driveline.frontSprocketTeeth`, hardpoint names such as `tie.inner0` or `upper.axisPoint` (a whole point, or one coordinate as `tie.inner0(3)`, limited to one corner with `front:` / `rear:`), the anti-geometry tilt angles `upper.axisTilt` / `lower.axisTilt`, the ranked optimizer's own names, and `'FIXED'` for everything the registry tags FIXED. A held entry is removed from the search vector rather than pinned by equal bounds (`opt/reduceFixed.m`: the solver sees only the free variables and an `expand` puts the held ones back on every evaluation), so particleswarm, patternsearch, fmincon and the lexicographic stages all behave the same; it keeps the car's value — in the ranked optimizer the generic seed's point is replaced by the car's own, even when that lies outside the seed's box, and the hard constraints then say whether that choice is buildable. `optimizeSetup` drops the held variables from its set, `tuneDampers` collapses a held adjuster's grid axis, `optimizeDriveline` holds a sprocket or the whole final drive, and `optimizeCar` hands one list to every stage and reports in `result.fixed` which stage used what and what nothing consumed. Wheelbase, tracks and the wheel centres were never variables; the list makes the rest of the car's givens explicit.

## 8. CAD round trip (`cad/`)

`hardpointsToXlsx(car, file)` writes the team's `Suspension Hardpoints.xlsx` layout: a `Coordinates` sheet (Hardpoint Description, X, Y, Z in mm, the suite field path, kind and a note), a `Team Variables` sheet with the team's own SolidWorks global variables (`FLBJO_X`, `FUCAI_Y`, `TR_X`, … — the names that drive their `@SuspensionPoints` sketch, mapped in `cad/teamVariableMap.m`) and the value each needs, with a **CHECK** wherever the sketch shares one dimension between points that this geometry puts at different values (tilted wishbone axes, legs at different Z, tie-rod ends at different X — the sketch cannot express an optimized corner without new dimensions), a `Global Variables` sheet with one signed variable per coordinate in the suite's naming, and a `Vehicle` sheet (wheelbase, tracks, static camber, rack travel, frame convention). The wishbone pivot axes go out as the two inboard leg points on the kinematic axis (`axisPoint ∓ legSpread/2·axisDir`, ordered so the Front leg has the smaller X), with a note when `legSpread` is the solver's 70 mm placeholder or when the drawing `legPoints` sit off the axis. `hardpointsFromXlsx(file, car)` reads it — or the team's hand-made sheet (descriptions only) — back, rebuilding the axes from the leg points (swapping mislabelled legs with a warning), keeping anything the sheet does not have (and warning when a wishbone moved but its pushrod / bellcrank / damper points were kept), listing what it ignored, and **checking the team's SolidWorks variable block against their coordinate block** — when this was written the two disagreed on the front tie-rod height by 110–133 mm, which is exactly the bump-steer variable. Round trip is exact to 1e-9 and the imported car solves identically (`tests/cad/test_cad_roundtrip.m`). Frame: whole-car mm, X rearward +, Y to the left +, Z up from the ground at static ride; the LEFT corners are exported, mirror Y for the right.

## 9. What is PLACEHOLDER

Everything tagged PLACEHOLDER in `carRegistry` — in this part of the suite specifically: the MF 5.2 tyre parameter set (fit real data with `fitTireModel`), the relaxation lengths, the thermal model parameters, the compliance coefficients (zero), the rack travel (80 mm — the single most important unknown after the tyres, see 7.1), the damper curves' adjuster mapping beyond the measured detents, the tyre rolling-resistance coefficient, and the yaw / roll / pitch inertias. The physics is locked by tests; the numbers are the team's to replace.

## 10. Tests that lock the physics

`tests/lapsim/test_transient.m` (model build, MEX agreement, straight-line and cornering sanity, the manoeuvres), `test_transient_review.m` (the nine debug-review findings: QSS load agreement, wheel-lift conservation, spring integral, hold flag, engine-inertia coupling, slip-ratio relaxation, camber symmetry, counter-steer sign, sweep totals), `test_transient_thermal.m` (thermal off ≡ before, warm ≡ off, cold grip and heating incl. the lateral slip-power term, cold-start lap, compliance signs), `tests/sweep/test_sweeps.m`, `tests/opt/test_optimizers.m`, `tests/opt/test_stability_gate.m`, `tests/cad/test_cad_roundtrip.m`. `runTestsInBackground` runs everything in a second MATLAB so the session never blocks.

## 11. The whole-car layers (14 Oct 2026): mass, structure, steering, aero, driveline, manufacturing outputs

Until October the suite optimized a corner and a setup on a car described by five PLACEHOLDER mass scalars, a constant aero coefficient set and nothing at all about what the geometry weighs, what loads it carries or what it costs the driver to steer. These layers close the gap between "an optimized corner" and "a corner someone can draw, size and build". They are all computed from the one `car` struct and they all run inside `designReport`.

### 11.1 Mass and inertia — `mass/`

`car.mass.components` is a table of every lump of mass with its position in the car frame, its own inertia about its own CG, whether it is sprung, and (for the unsprung items) its corner. `mass/massProperties.m` turns it into the totals the models consume: total and car-only mass, the CG and the front weight fraction, the sprung mass and its CG, the yaw inertia of everything about the vertical through the CG (parallel-axis sum), the roll and pitch inertia of the sprung mass about the sprung CG (the transient model's body), the unsprung mass per corner from the four wheel-assembly rows, and the wheel assemblies' own spin inertia. `carRederiveTotals` writes them into the `car.mass.*` scalars while `car.mass.useComponents` is true; an explicit edit of one of those scalars switches the table off for that car ("an explicit scalar edit wins"), so a quick what-if still works. The driver row follows `car.mass.driver_kg`. The default rows are PLACEHOLDER estimates tuned to reproduce the team's reconciled 225 + 75 kg, 45 % front, 260 mm CG — replace them row by row with the CAD mass properties and tag them REAL; the Mass page of the app edits, adds and exports the table and `vizMassLayout` draws it in plan and side view.

### 11.2 Suspension structure — `structure/`

The classical suspension-loads calculation on the suite's own hardpoints and its own physics, in three steps.

**Load cases** (`loadCases.m`): the lap sim's peak lateral, braking and traction accelerations over `car.structure.speeds_mps` (from `build_ggv`, so with the aero and the tyre model the car actually has), a combined braking-and-turning case on the friction ellipse, and the classical design cases — a vertical bump at `loadFactors.bumpG` on one wheel and a curb strike (`curbVerticalG` vertical plus `curbLateralG` inboard). Each case gives the contact-patch force on every tyre with the load transfer the car has (`four_corner_loads`), the downforce at that speed, and the longitudinal split by the brake bias or the driven axle; the traction case puts Fx at the wheel centre (the drive torque comes through the half shaft) exactly as `computeAntiGeometry` does.

**Member forces** (`cornerMemberForces.m`): at the pose the corner actually takes under that load (the travel from the corner load and the wheel rate, the steer from the case), the upright is solved in static equilibrium — the two upper-wishbone legs and the tie rod are two-force members, the lower ball joint carries a full 3-D force because the pushrod on the lower arm reacts the out-of-plane part: six equations, six unknowns. Each wishbone is then a rigid body: the pushrod force from the moment about the pivot axis, the two pivot reactions with the along-axis component shared equally (the one static indeterminacy of two spherical pivots on a line); each leg's axial force is the pivot reaction's component along the leg, the rest is pivot shear. The rocker gives the damper force from the moment about its axis and the loads into the chassis at the rocker pivot and the damper mount. Every case is evaluated with the corner as both the inner and the outer wheel (the lateral cases are a left turn, mirrored), and the chassis pickups collect the worst force at each point.

**Tube sizing** (`sizeTubes.m`): for every two-force member, the lightest catalogue tube (4130, OD 1/2–1 in, wall 0.035–0.065 in by default) that holds its worst tension at yield / SF and its worst compression at Euler buckling / SF with the effective-length factor `bucklingK` (1 = pinned-pinned rod ends), reporting the actual factors of safety and the governing case; a member no catalogue tube can carry is flagged. `suspensionStructure.m` ties the three together (`S.front` / `S.rear` with the per-case member table, the tube schedule, the pickup loads, the ball-joint loads); the app's Suspension › Loads tab shows the tables, the report prints them, and the drawings carry the tube sizes. What this is not: a finite-element model of the upright, the rocker plate or the chassis node — those still need their own analysis, with these numbers as the loads.

### 11.3 Steering system — `steering/steeringSystem.m`

The steering as the numbers CAD and the driver need: the rack from the tie-rod inner points (length between the inner pivots, its centre, `rackMmPerTurn`, the lock-to-lock travel and turns), the road-wheel-per-mm and overall ratios from the solved steer sweep, the hairpin of D.11.1.1.d as a rack travel and a handwheel angle (or "not reachable within the lock"), the effort at the cornering limit — the tyre's aligning torque from the MF model plus mechanical trail × lateral force plus scrub × longitudinal force, through the steering arm to the tie-rod load, the rack force, the handwheel torque and the rim force at the handwheel radius with the rack efficiency — the column from the handwheel to the pinion (length, angle, lateral offset, the number of U-joints that implies), and the rule checks: V.3.2.5 free play (declared), V.3.2.6 rack on the chassis (declared, with where it sits), F.5.7.5 front hoop within 250 mm ahead of the handwheel, D.11.1.1.d hairpin within the lock. The Steering tab of the app shows the sweep chart with the summary and the rules table; the ranked optimizer's front stages already keep the rack ahead of the front hoop.

### 11.4 Aero: ride-height map and balance — `aero/aeroMap.m`, `aero_converged.m`

The lift-area, drag-area and centre of pressure are now functions of the front and rear ride heights: `car.aero.map` holds grids `hF_mm` / `hR_mm` and matrices `ClA` / `CdA` / `CoP`, interpolated bilinearly and clamped at the edges, plus the rear-wing angle deltas (`car.aero.rearWing`: dClA, dCdA, dCoP per degree from the reference angle — the wing angle is a setup variable and a sweep pick). `aero_converged` closes the loop the QSS used to ignore: the downforce compresses the suspension (`heave_travel`, the same travel the camber model uses), the lower ride heights change the coefficients, and the two are iterated to a fixed point (four passes; the contraction is small because the wheel rate is high). The converged per-speed centre of pressure flows through `build_ggv` into `four_corner_loads` and `camber_to_ground`, so the aero balance at speed moves the lateral limit and the camber, not just the total downforce. The default map is FLAT — the constants at every ride height — because ground-effect sensitivity is car-specific in sign and size, so every result is unchanged until the team supplies CFD or wind-tunnel data (`aeroMapExample` builds a typical undertray shape to see what the machinery does). `vizAeroBalance` shows the forces and the CoP against speed and ClA against front ride height.

### 11.5 Driveline — `powertrain/drivelineSpec.m`, `optimizeDriveline.m`

Section 7.7: the chain final drive as sprocket teeth with a feasible chain, optimized on the event points; the spec sheet with the speed at redline in every gear and the gear and rpm at each event's average speed.

### 11.6 Manufacturing outputs — `cad/cornerDrawing.m`, `cad/exportDrawings.m`, `report/setupSheet.m`

Two things a corner needs before anyone cuts metal. The **dimensioned corner drawing** is a three-view sheet (front Y–Z, side X–Z, top X–Y) of every member at static ride with its length written on it (and its tube OD × wall when a structure result is given), the hardpoints labelled, caster, KPI, scrub, trail, kingpin length, the apex angles and the pivot inclinations dimensioned in the view where they are seen, the wheel, the ground and the frame side, and a coordinate table — left corner, mirror Y for the right. `exportDrawings` writes both corners as PNG and vector PDF. The **setup sheet** is what the mechanic sets and the supplier is asked for: the spring rate and the nearest catalogue step, the spring force and compression at ride (sprung corner load through the motion ratio) so the preload collar can be set to hold the ride height, the motion and wheel rates and the ride frequencies; the anti-roll bar's roll stiffness and the solid steel bar diameter that gives it (body roll φ twists the bar by (track × MR / arm) φ, so K_roll = G J / L (track × MR / arm)², with the arm, bar length and drop-link motion ratio as `car.setup.arb*` PLACEHOLDERS — a hollow bar needs its own J); the damper model, clicks, lengths at ride and usable stroke; static camber and toe, caster and KPI at ride, ride heights and roll-centre heights; the brake bias and the balance bar; the sprockets, chain and differential; the wing angle and the coefficients at static ride; the tyre pressures (declared). Written as an .xlsx with one sheet per group and a Markdown copy; both are in every design report.

## 12. Courses the team may meet: rule-feature generation and the Monte Carlo (16 Oct 2026)

The Acceleration and Skidpad layouts are fixed by the rules (D.9.1.1: 75 m; D.10.1.1: two pairs of concentric circles, 15.25 / 21.25 m diameters, 3 m lane). The Autocross and Endurance layouts are not published: the rules give the FEATURES and their bands, and the average speed the designers aim at. For Autocross (D.11.1.1): straights no longer than 60 m with hairpins at both ends or 45 m with wide turns on the ends; constant turns of 23–45 m diameter; hairpins of at least 9 m outside diameter; slaloms of cones in a straight line at 7.62–12.19 m; chicanes, multiple turns, decreasing-radius turns; lane at least 3.5 m; about 0.80 km per run; 40–48 km/h average. For Endurance (D.12.2.2): 77 / 61 m straights, 30–54 m turns, 9 m hairpins, 9–15 m slaloms, 4.5 m lane, 48–57 km/h average with a top speed of about 105 km/h, over about 22 km in total (D.12.2.1).

`track/generateRuleTrack.m` draws a course the way a course designer does, feature by feature inside those bands, from a seed. The skeleton is a random star-shaped polygon of 9–15 vertices; every vertex becomes a hairpin (sharp vertices), a constant-radius turn or a decreasing-radius turn, with the arc chain's tangent lengths solved so that the arcs join the polygon's edges exactly; every edge becomes a straight, and a straight longer than the rule allows — or, with higher severity, longer than a fraction of that — carries a slalom or a double chicane. Those inserted features are zero-net by construction: the slalom path y = A(cos(πs/p) − 1) over an even number of half-waves (the cones sit on a line offset A = 1.2 m from the straight, at the rule spacing p) returns to the straight's line and heading exactly, so the loop still closes to machine precision; a star-shaped polygon cannot cross itself, and a clearance check (no two parts of the course more than 30 m apart along it closer than the lane width + 1 m) rejects the rare seed whose rounded corners meet. Autocross is an open course run once from a standing start (D.11.2.3; the staging line is where timing starts), Endurance a closed loop of flying laps. Every feature goes into `track.features` with its rule reference, value, limit and pass flag, and `track.rules.allPass` is the course's own compliance check. `track/dubinsCSC.m` (the arc–straight–arc closure used while this generator was being developed) remains as a verified utility.

A course's difficulty is a knob, `severity` (0–1): the hairpin share, how short a straight has to be before it gets a slalom, how far the turn diameters sit towards the small end of their band. The rule's average-speed band is what the designers aim at for a typical car, so when a car is given (`opts.veh`), the severity of each seed is bisected until that car's average speed sits in the band — this suite's default car needs severity 0.6–1.0 to reach 42–48 km/h on Autocross and 52–57 km/h on Endurance, and its top speeds come out at 86–103 km/h, which matches the rule's "approximately 105". `track/trackEnsemble.m` makes n such courses from consecutive seeds with a summary table (length, speeds, severity, feature counts).

`sweep/monteCarloTracks.m` is the question the ensemble answers: how does the car — and a change to it — perform across the courses it may meet, rather than on the one example layout. Every car is run on every course; the result is the distribution of times, where the time goes by feature type (the share of the lap in hairpins, slaloms, constant turns, decreasing-radius turns, chicanes and straights, from the lap sim's own per-node times), and for each compared car the per-course time delta and the points it is worth under D.11.4 / D.12.13 with the best car on that course setting Tmin. A change that is faster on 20 of 20 courses is a design decision; one that wins on 11 of 20 is a setup call that depends on the layout. `viz/app/vizMonteCarlo.m` draws it (times per course, feature shares, deltas with their mean, points), the app's Track › Monte Carlo tab runs it against the last optimizer result, and `optimizeSetup` / `optimizeDriveline` / `optimizeCar` take `opts.tracks` (the app's "robust" box) to score Autocross and Endurance as the mean over such an ensemble — the robust optimum instead of the one tuned to a single layout. The earlier spline generator (`generate_procedural_track`, a jittered circle smoothed through a Catmull-Rom spline inside the envelope) is retired to `archive/`: it had no straights, hairpins or slaloms as such, and the default car averaged 54 and 65 km/h on it, above both bands.
