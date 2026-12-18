# MRSolve theory primer

This primer explains every model in MRSolve at the level a new team member needs to use it, question it and extend it. Each section gives the idea in plain words (usually with an analogy), the governing equations, what MR003 got from it, and where it lives in the code. The full derivations, assumptions and validation records are in:

- [`design_record/MR003/13_theory/MR003_CAD/MR003_THEORY_AND_METHODS.md`](../design_record/MR003/13_theory/MR003_CAD/MR003_THEORY_AND_METHODS.md): the complete theory and methods document for MR003 (17 sections, with a validation register and a reference list);
- [`kinematics_THEORY_AND_CODE_GUIDE.md`](kinematics_THEORY_AND_CODE_GUIDE.md), [`lapsim_THEORY_AND_DESIGN_GUIDE.md`](lapsim_THEORY_AND_DESIGN_GUIDE.md) and [`transient_and_optimizers_THEORY_GUIDE.md`](transient_and_optimizers_THEORY_GUIDE.md): the code-level guides.

Textbook abbreviations: **RCVD** = Milliken & Milliken, *Race Car Vehicle Dynamics*; **Guiggiani** = *The Science of Vehicle Dynamics*; **Smith** = Carroll Smith, *Tune to Win* / *Engineer to Win*; **Heywood** = *Internal Combustion Engine Fundamentals*; **Shigley** = *Mechanical Engineering Design*.

Source tags: **[S]** sourced, **[C]** computed by MRSolve, **[A]** assumed.

---

## Contents

1. [The one-car principle](#1-the-one-car-principle)
2. [Tyres](#2-tyres)
3. [Load transfer and balance](#3-load-transfer-and-balance)
4. [Suspension kinematics](#4-suspension-kinematics)
5. [Springs, dampers and ride](#5-springs-dampers-and-ride)
6. [The quasi-steady-state lap simulator](#6-the-quasi-steady-state-lap-simulator)
7. [The 7-DOF transient model and the Milliken Moment Method](#7-the-7-dof-transient-model-and-the-milliken-moment-method)
8. [FS 2027 scoring](#8-fs-2027-scoring)
9. [Uncertainty: Monte Carlo, surrogates and sensitivity](#9-uncertainty-monte-carlo-surrogates-and-sensitivity)
10. [Optimisation: ranked solves, Gaussian processes and Bayesian optimisation](#10-optimisation-ranked-solves-gaussian-processes-and-bayesian-optimisation)
11. [Aerodynamics](#11-aerodynamics)
12. [Powertrain: the restrictor, intake and exhaust](#12-powertrain-the-restrictor-intake-and-exhaust)
13. [Structures: the frame as a beam model](#13-structures-the-frame-as-a-beam-model)
14. [Topology optimisation and sandwich structures](#14-topology-optimisation-and-sandwich-structures)
15. [From solve to CAD](#15-from-solve-to-cad)
16. [What to distrust first](#16-what-to-distrust-first)

---

## 1. The one-car principle

**Idea.** MRSolve keeps exactly one copy of every number about the car: the `car` struct (`car/carDefault.m`, or `buildCar(spec)` for a named spec). There is one load-transfer function (`vd/four_corner_loads.m`), one kinematics solve (`car/carDerive.m`, cached by a content hash) and one scorer (`scoring/fsScoreCar.m`). The solvers read the car through adapters that hold no numbers. Think of a single ledger with many accountants: anyone may read it, but there is only one book, so two departments can never disagree about the wheelbase.

Every parameter is registered in `car/carRegistry.m` with units, bounds and a tag: **REAL** (measured, vendor or CAD), **DERIVED** (computed, never hand-edited), **TARGET**, **PLACEHOLDER** (must be replaced before it drives a decision) or **FIXED** (team-set, never optimised).

**Coordinates.** Car frame origin at the front-axle centre on the ground; **X rearward, Y left, Z up**, in mm. That makes every frame station a positive number, at the cost of a sign flip against textbook (ISO 8855, X forward) figures. Because the frame is left-handed, the SolidWorks copies mirror Y (`_rh` files). SAE camber: negative means the top of the tyre leans inboard.

---

## 2. Tyres

**Idea.** The tyre is the only part of the car that touches the road; every grip number flows from it. The team has no Tire Test Consortium data, so MRSolve does not pretend to know the Hoosier R35B curve. It builds a physically anchored prior with a stated uncertainty box and checks that each design decision holds across the box. You don't know tomorrow's weather, so you pack for the forecast and check the trip still works if it rains.

**Pacejka Magic Formula (MF 5.2)** (`tires/tireForces.m`):

```
F = D · sin( C · arctan( B·x − E·(B·x − arctan(B·x)) ) )
```

`x` is the slip angle α (lateral) or slip ratio κ (longitudinal). D is the peak force, B the stiffness, C the shape and E the curvature factor; B·C·D is the cornering stiffness at zero slip.

**Load sensitivity** is why load transfer costs grip:

```
μ(Fz) = μ0 · [ 1 − s · (Fz/Fz0 − 1) ]
```

Friction falls as load rises, so when load moves from the inner to the outer tyre the pair makes less total force than before. Two people sharing a load: the stronger one tires faster as you pile more on him.

**Combined slip.** The QSS solver uses a friction ellipse at axle level, `ax,avail = ax,max · √(1 − (ay/ay,max)²)`; the transient model uses the full MF combined-slip weighting.

**MR003.** The robustness study found that grip level moves the score by about ±120 points and nothing else in the tyre box by more than 8 [C]. Designs are therefore compared by their *ranking* across the box (`tyreRobustness`), never by absolute points. The Monte Carlo holds grip at nominal, so its spread reads "given the tyre".

---

## 3. Load transfer and balance

**Idea.** Mass at the centre of gravity accelerating sideways is like a heavy backpack on a cyclist leaning into a turn: the higher the backpack, the harder it pushes down on the outside. Mass, CG height, acceleration and track width set the *total* load transfer. Springs and anti-roll bars only choose *which axle* carries it.

**Three-term load transfer** (Milliken form, `vd/four_corner_loads.m`):

```
Longitudinal:   ΔFz,x = m · ax · h / L
Geometric:      ΔFz,geo,f = Fz,f · (ay/g) · h_RCf / t_f            (through the links, instant)
Elastic:        ΔFz,el,f  = LLTD_f · m · ay · (h − h_ra) / t_f      (through roll, reacted by springs and bars)
```

`h_ra` is the roll-axis height under the CG, `t` the track, `L` the wheelbase. Downforce is added by axle with **CoP = front-axle share of downforce** (an MRSolve convention, not a distance).

**LLTD is the balance knob.** Because μ falls with load, the axle that carries more than its share of the load transfer saturates first. If the front lateral load transfer distribution is above the front weight fraction, the car understeers; below it, it oversteers.

**Roll stiffness** from springs is `Kφ = ½ · k_w · t²` per axle (wheel rate times track squared); a bar adds roll stiffness without adding heave stiffness, so balance and ride can be set separately.

**Chassis compliance.** The frame is a torsion spring between the axles. If it is soft, the front can't hand load to the rear through the chassis, and the LLTD drifts from the spring split toward the mass split, like steering a boat with a rubber tiller. MRSolve solves the three-spring model:

```
(K_f + K_c)·φ_f − K_c·φ_r = a·M
−K_c·φ_f + (K_r + K_c)·φ_r = (1 − a)·M          LLTD_f = K_f·φ_f / M
```

For MR003 the rigid-chassis LLTD_f of 0.473 drops only to 0.454 at the frame's 925 N·m/deg [C]. That is why `marginalReturns` set the frame target near 800 N·m/deg rather than chasing stiffness with mass.

Deep reading: theory doc §3; RCVD ch. 16, 18; Guiggiani ch. 3.

---

## 4. Suspension kinematics

**Idea.** A double-wishbone corner is a spatial four-bar linkage. As the wheel moves, the upright pivots about the two ball joints and the tie rod turns it about its kingpin axis. Camber, toe and roll centre are all consequences of where the hardpoints sit. MRSolve solves the closed loop in 3-D rather than using 2-D swing-arm approximations, because the 3-D effects (toe change, steer-bump coupling) are the ones that bite.

**The solve** (`kinematics/core/`): each wishbone rotates about its inboard axis by Rodrigues' formula,

```
R(θ) = I + sinθ·[k]ₓ + (1 − cosθ)·[k]ₓ²
```

Given the lower-arm angle, the upper-arm angle is the root that keeps the ball-joint distance, and the upright's spin is the root that keeps the tie-rod length. These are 1-D root finds with bracket scanning (`robustFzero.m`) that return an explicit "no solution" instead of a silently wrong pose, and continuation along a sweep to stay on the right branch.

**What it computes** (MR003 values at ride [C]):

| Quantity | Meaning | MR003 F / R |
|---|---|---|
| Static camber | tyre lean at ride | −3.03° / −1.58° |
| Roll centre | the point the body rolls about; higher = more instant (geometric) transfer and more jacking | 52.1 / 48.0 mm |
| Motion ratio | damper travel per wheel travel; wheel rate = spring rate × MR² | 0.888 / 1.016 |
| Bump steer | toe change with travel; zero only if the tie rod's instant centre matches the wishbones' | 0.321° / 0.031° RMS over ±30 mm |
| Ackermann | inner-wheel steer above parallel, as % of geometric ideal (cot δo − cot δi = t/L) | 9.11 % |
| Turning circle | smallest circle the whole car fits in (D 1.1.10) | 8.94 m (limit 9 m) |

**The ranked (lexicographic) optimiser** (`opt/ranked/`) satisfies targets in order of the points each is worth, like a tiered exam: pass the steering-authority paper first, then improve bump steer without failing it, then camber gain, and so on. `rankingStudy` measures what each geometry quantity is worth in event points on the actual car and sets that order.

Deep reading: `kinematics_THEORY_AND_CODE_GUIDE.md`; theory doc §4; RCVD ch. 17, 19.

---

## 5. Springs, dampers and ride

**Idea.** Springs hold the car's attitude (and so its aero platform) and set the ride frequency; dampers decide how fast it gets there. Ride frequency is the car's heartbeat: too slow and the aero platform wanders, too fast and the tyre skips over bumps.

```
k_w = k_s · MR²                 k_ride = k_w·k_t / (k_w + k_t)
f = (1/2π) · √(k_ride / m_corner)          ζ = c / (2√(k·m))
```

**MR003** [C]: springs 65.7 / 43.8 N/mm give wheel rates 51.8 / 45.2 N/mm and, in series with the 135 N/mm tyre, ride frequencies of **4.25 / 3.34 Hz**. Damping targets are ζ ≈ 0.675 at low shaft speed (platform control) and 0.35 at high speed (bump compliance). The Öhlins TTX25 MkII force model is built from the supplier's dyno curves (`computeDamperForce.m`), and `tuneDampers` picks clicks on the transient manoeuvres.

---

## 6. The quasi-steady-state lap simulator

**Idea.** At every metre of track the QSS asks an algebraic question: how fast could the car be going here, given that it must also have been able to accelerate out of the corner behind and must be able to brake for the corner ahead? Plan a road trip with speed limits: mark the limit at each bend, work backwards from each bend to find where braking starts and forwards to see how fast you can accelerate after it. The real speed is the lowest of the three.

**Algorithm** (`lapsim/lap_sim.m`):

```
1. Apex speeds:     v_apex = √( a_y,max(v) / κ )      (fixed-point: downforce raises a_y,max with v)
2. Backward pass:   v_{i−1}² = v_i² + 2·|a_x,brake(v, a_y)|·Δs
3. Forward pass:    v_{i+1}² = v_i² + 2·a_x,drive(v, a_y)·Δs     (engine thrust, traction, friction ellipse)
4. v(s) = min(v_apex, v_backward, v_forward);   t = ∫ ds / v(s)
```

**The g-g-V envelope** (`build_ggv.m`) is the car's menu at each speed: how much lateral, accelerating and braking g are available together. It is built by iterating to a fixed point, because the loads depend on ay and ay depends on the loads. Downforce grows with v², so the menu gets bigger as the car goes faster.

**Driver.** `car.driver.skill` scales the envelope the driver uses (0.95 nominal [A]). That is how a human driver enters the score.

**Launch floor.** Model B (the MR003 default) keeps the clutch-slip launch only for the Acceleration event; in rolling events the clutch is engaged, so slow corners are not driven at peak torque. The older model A inflated the score and made short gearing look better. Under model B 13/52 is best and the uncapped score is flat out to 13/56 [C].

**22 courses.** Acceleration, skidpad, three real autocross and five real endurance layouts, and six generated courses for each of autocross and endurance (`generateRuleTrack`, drawn from the D 11 / D 12 feature bands). Scoring on many courses stops the car being tuned to one layout.

**Reading the outputs** (`design_record/MR003/12_figures`):
- *Speed and gear trace*: peaks are where braking starts; troughs are apex speeds set by the lateral limit. MR003 spends most of an autocross lap at 30–80 km/h in first and second gear.
- *g-g diagram*: about ±1.6 g cornering, towards 1.8 g at speed, about 2.4 g braking and 1.2 g traction. It is not a circle because braking uses four tyres and traction only the two driven ones and a restricted engine.

Deep reading: `lapsim_THEORY_AND_DESIGN_GUIDE.md`; theory doc §6; RCVD ch. 1.

---

## 7. The 7-DOF transient model and the Milliken Moment Method

**Why a second solver.** A point mass can't tell you whether the car can *rotate* at its limit. The QSS is a sprinter's top speed; the moment method checks the sprinter can also turn the corner without falling over.

**7-DOF two-track model** (`lapsim/transient/`): body yaw, roll, pitch and heave, four wheel spins, MF combined slip with relaxation length, driveline and engine inertia, and a preview driver. Used for step steer, slalom, trail-braking entry, damper tuning and stability, not for scoring.

**Milliken Moment Method / yaw-moment diagram** (`yawMomentDiagram.m`): sweep body slip β and steer δ, plot lateral force against yaw moment, and find the largest lateral acceleration at which the yaw moment can still be trimmed to zero. `bestArbMMM` picks the anti-roll bar pair that maximises that trimmed limit, and `ayCalibration` scales the QSS lateral limit to match. So a car with poor balance is penalised even in the point-mass lap.

Deep reading: `transient_and_optimizers_THEORY_GUIDE.md`; RCVD ch. 8; Guiggiani ch. 7.

---

## 8. FS 2027 scoring

**Dynamic events** [S FS 2027 D 9.1.1]:

```
P = P_min + (P_max − P_min) · ( (T_max − T) / (T_max − T_min) )²       0 ≤ P ≤ P_max
```

| Event | T_max | P_min | P_max |
|---|---|---|---|
| Acceleration | 1.7 T_min | 0.05 P_max | 50 (75 at FSAA) |
| Skidpad | 1.35 T_min | 0.05 P_max | 50 (75) |
| Autocross | 1.4 T_min | 0.1 P_max | 100 |
| Endurance | 1.5 T_min | 0.1 P_max | 250 (325) |

**The shape matters.** dP/dT = −2(P_max − P_min)(T_max − T)/(T_max − T_min)². Points per second are highest near T_min and halve halfway to T_max, like a hill that is steepest near the summit: fast teams gain the most from each tenth.

**Three scores, always quoted together.** *Uncapped* evaluates the formula without the cap below T_min, so an optimiser still sees gains beyond the benchmark. *Capped* applies A 1.2.8 and is the competition prediction. *FSG* re-scores against the FSG 2026 winners as a stretch benchmark. MR003 sits near the capped ceiling (P50 per event 72.5 / 75 / 100 / 325), so engine and aero gains show mainly on the uncapped and FSG scales.

Reference times come from the FS Alpe Adria 2026 combustion winners (`data/scoring/`); each course is scored against its own T_min and weighted (`fsScoreTimes`). Efficiency (D 9.4, EF = T²·E) is implemented in `fsEfficiency2027` but not in the MR003 totals; static events are not scored.

---

## 9. Uncertainty: Monte Carlo, surrogates and sensitivity

**Why a surrogate.** One `fsScoreCar` call takes about two minutes; a direct 20,000-sample Monte Carlo would take a month. So MRSolve fits the **event times** (smooth in the inputs) and applies the scoring rules exactly afterwards (the caps are where the non-smoothness lives). You don't crash-test every car off the line; you crash a planned few, fit how deformation scales, and check the fit against a test you left out.

**Method** (`solveline/stages/stageMonteCarlo.m`):

1. **Design:** a face-centred central composite design over coded factors z ∈ [−1, 1]: 2ᵏ corners + 2k face centres + 1 centre = 15 full scoring runs for k = 3.
2. **Surrogate:** a full quadratic per event time, `y = b0 + Σ bi·zi + Σ bij·zi·zj + Σ bii·zi²`.
3. **Gate:** leave-one-out prediction errors, pushed through the points formula, must stay under 3 points (MR003: 0.38 points [C]).
4. **Sampling:** 20,000 seeded truncated-normal samples of downforce factor 0.80 ± 0.10, drag factor 1 ± 0.075 and driver skill 0.95 ± 0.025 [A].
5. **Variance share:** main-effect ranking of what drives the spread.

**MR003 result** [C]: capped mean 566.85 (P10 552.17, P90 573.14); uncapped mean 603.72, sd 27.0. Driver skill carries 83 % of the capped variance, downforce 17 %. The capped distribution piles up against the ceiling with a long tail on the bad side.

**Tornado (one at a time)**, uncapped, around the model's base of 604.49: driver skill ±27 points, ClA ±10 % about ±11, mass ±5 kg about −7 / +8, every other input under 5. After the build, the long levers are driver training, then aero correlation, then mass.

**Other tools.** Central differences dP/dx ≈ (P(x+h) − P(x−h))/2h (`stageSensitivities`); Latin hypercube and Sobol indices (`carGlobalSensitivity`); `marginalReturns`, which finds the knee where spending more (kg, money) on a lever stops paying. A lever with a big tornado bar but a flat marginal curve beyond its current value is already "bought".

**Lesson learned:** test that every factor actually moves the answer before trusting a Monte Carlo. A bug once let the drag factor bypass the map-based aero, so two designs that differed only in drag scored the same.

---

## 10. Optimisation: ranked solves, Gaussian processes and Bayesian optimisation

**Gaussian-process surrogate** (`util/stats/gpSurrogate.m`, `sweep/gpSurface.m`). A quadratic decides the shape of the answer before it sees the data. A GP only assumes smoothness, on a length scale it learns for each input, so a sharp change in one corner of the design box (a grip cliff, the balance non-linearity in front weight fraction) does not bend the fit everywhere else.

```
y(z) = h(z)ᵀβ + f(z) + ε,       f ~ GP(0, k),   ε ~ N(0, σ²)
k(r) = σf² · (1 + √5·r + 5r²/3) · exp(−√5·r),      r² = Σ (zi − zi')² / ℓi²     (ARD Matérn 5/2)
mean(z*) = k*ᵀ (K + σ²I)⁻¹ (y − Hβ) + h*ᵀβ
```

The fitted noise σ absorbs the small jumps that a re-optimised setup produces (the bar search hopping between near-equal optima). The GP must beat the quadratic on held-out data before it is used.

**Bayesian optimisation by expected improvement** (`adaptiveSurface.m`, used by the layout-and-mass stage). It starts from a maximin Latin hypercube, then each new batch of expensive scoring runs goes where the GP thinks the payoff is best, balancing *exploitation* (high predicted score) against *exploration* (high uncertainty):

```
EI(z) = (μ(z) − y*)·Φ(u) + σ(z)·φ(u),       u = (μ(z) − y*) / σ(z)       (y* = best score so far)
```

Think of drilling for oil: you drill where the geology looks best, but sometimes where you know least, because that is where a big surprise can hide.

**Other optimisers:** particle swarm and pattern search for hardpoints (`optimizeCorner`), setup on event points with the rules as constraints (`optimizeSetup`), damper clicks on the transient manoeuvres (`tuneDampers`), sprockets and chain (`optimizeDriveline`), and `optimizeCar` / `optimizeEverything`, which chain them with a robustness gate. Every optimiser takes `opts.fixed`, a list of parameters to hold while the rest are searched.

Deep reading: theory doc §8.3; Rasmussen & Williams, *Gaussian Processes for Machine Learning* (2006); Jones et al., *Efficient Global Optimization* (1998).

---

## 11. Aerodynamics

**Idea.** A racing wing is an upside-down aircraft wing that trades a little drag for a lot of grip. At FS speeds every newton of downforce is worth roughly μ newtons of extra tyre force, without adding mass. The design problem is to get the most downforce for the drag, put its centre where the balance wants it (CoP), and keep it steady as the car pitches, rolls and yaws.

MR003 was designed **low-order first**: aerofoil data at the correct (low) Reynolds number, vortex-lattice wings with viscous corrections and ground effect (`aeroVlmGround.m`), a floor model, and a map of ClA, CdA and CoP against front and rear ride height (`aeroMapFamily`), cross-checked against AVL 3.52. The lap simulator converges the aero with the ride heights at every speed.

```
F_down = ½ ρ v² · ClA          F_drag = ½ ρ v² · CdA          CoP = front-axle share of downforce
```

**MR003** [C]: ClA 7.89 m², CdA 2.13 m², CoP 0.44. A 0.80 correction factor is applied in the lap simulation because low-order methods over-predict; the CFD correlation is the largest open aero item. Analogy: a tailor working from measurements. The cut is right in proportion, but the fit is only confirmed when the customer (CFD, then the track) tries it on.

Exchange rates [C]: about +0.87 points per +1 % ClA, −0.18 per +1 % CdA, −1.09 per +0.02 CoP shift.

Deep reading: theory doc §9; Katz, *Race Car Aerodynamics*.

---

## 12. Powertrain: the restrictor, intake and exhaust

**The restrictor.** All intake air passes a 20 mm throat [S CV 1.7.2]. Once the air there reaches the speed of sound the throat is *choked*: no amount of engine suction pulls more through, like a turnstile at a stadium exit.

```
ṁ* = Cd · A · p0 · √(γ / (R·T0)) · (2/(γ+1))^((γ+1)/(2(γ−1)))        p*/p0 = 0.528
```

That is about 74.5 g/s at 25 °C and 72.7 g/s at 40 °C (Cd = 1) [C]. Hot air costs flow as 1/√T0, so the filter is fed cold air away from the radiator exit (25 → 40 °C costs about 2 uncapped points [C]).

**Engine model** (`powertrain/engine/`): indicated torque from the stock CBR600RR dyno, air demand against restricted supply with diffuser recovery and a pulse factor, solved for manifold pressure; torque from the delivered air minus friction and pumping work.

**Plenum.** A lung between a narrow windpipe and four hungry cylinders: big enough that one cylinder's gulp doesn't starve the others, small enough for throttle response. MR003's plenum r2b holds 4.84 L net [C].

**Runner and exhaust tuning.** When a valve closes, a pressure wave runs up the pipe, reflects at the open end and comes back; if it arrives at the right moment it rams in extra charge, like pushing a swing at the right moment each cycle. MR003's 200 mm runners tune 10,550–11,600 rpm, where the lap simulation actually spends full throttle [C]; Bell's formula sets the 345 mm exhaust primaries for about 11,300 rpm.

Deep reading: theory doc §10; Heywood ch. 6–7 and App. C; Blair, *Design and Simulation of Four-Stroke Engines*.

---

## 13. Structures: the frame as a beam model

**Idea.** A tube frame is a welded 3-D truss, so its joints also carry bending. Triangulated bays carry load mostly as axial force (stiff and light); an untriangulated bay must bend its tubes (soft and heavy). "Pickups on nodes, bays triangulated" is the structural version of "carry the shopping in a backpack, not at arm's length".

**Beam finite elements** (`structure/bfe/`): 12-DOF 3-D Euler–Bernoulli elements (axial EA/L, torsion GJ/L, two bending planes 12EI/L³ …), assembled into K·u = F. For a round tube A = π/4(D² − d²), I = π/64(D⁴ − d⁴), J = 2I. A cubic Hermite beam is exact for end-loaded members, so a node-loaded frame needs no mesh refinement.

**Torsional stiffness:** a 1000 N·m couple on the suspension host nodes, free-free with a 3-2-1 restraint, `K = T / Δθ`. MR003 r6.3g8: **925.0 / 837.4 N·m/deg** with / without the engine [C]. Clamping the rear pickups instead over-reads K by 27–37 %.

**Inertia relief.** A car in a corner isn't bolted to anything: the pickup loads are balanced by the car's own inertia. MRSolve solves the rigid-body accelerations and applies −mᵢ(a + α × rᵢ) at every node, so the supports carry essentially nothing.

**Utilisation and buckling** over 14 load cases (lap-simulation g-g peaks as inner and outer wheel, 3 g bump, 3 g + 2 g kerb):

```
σ_VM = √( (|N|/A + M·c/I)² + 3τ² ),     U = σ_VM / (Sy / γ)          P_cr = π²EI / (K·L)²
```

MR003: worst utilisation **0.941**, worst buckling ratio **0.238** [C], on the 305 MPa continuous-material basis. Gussets move the peak moment off the node, like a splint on a finger joint. The welded-material basis of T 3.2.4 (180 MPa) at the joints is the main open structural question; it is recorded in the design record and the frame is not yet released for manufacture.

Deep reading: theory doc §11; Shigley ch. 3–5, 9; EN 1993-1-8 / 1-9.

---

## 14. Topology optimisation and sandwich structures

**Idea (SIMP).** Start with a block of material and let the optimiser remove what isn't working, like water carving a river bed: where the load wants to flow, material stays.

```
E_e = E_min + ρ_e^p · (E_0 − E_min),   p = 3
minimise  c = Uᵀ K(ρ) U    subject to  K U = F,   Σ ρ_e·v_e ≤ V*
∂c/∂ρ_e = −p·ρ_e^(p−1)·(E_0 − E_min)·u_eᵀ k_0 u_e
```

A density filter stops checkerboarding, a Heaviside projection sharpens the edges and an optimality-criteria update moves the densities (Bendsøe & Sigmund 2003; Andreassen et al. 2011).

**Topology is not design.** The density field is a map; it knows nothing about buckling, minimum machinable widths or how a sandwich fails. Each MR003 result was redrawn as straight members, arcs and fillets, re-analysed on the exact geometry, and accepted only at FoS ≥ 1.5, buckling SF ≥ 2 and member width ≥ 12 mm.

- **Differential carrier plates** (8 mm 7075-T651, 30 load cases): 0.427 kg per plate against 0.636 kg (−33 %), min FoS 1.52, buckling SF 5.21 [C].
- **Rear-wing swan necks** (CFRP faces on a Rohacell core): the first design failed by **face wrinkling**, the compressed skin rippling into the soft core,

  ```
  σ_wr ≈ 0.5 · (E_f · E_c · G_c)^(1/3)
  ```

  A sandwich is an I-beam whose web is foam: squeeze the top flange hard enough and it ripples into the web. The optimiser suggested pockets, but they cut fore-aft stiffness from 197 to 25 N/mm, so they were rejected. Issued r2k: 0.650 kg per neck, wrinkling FoS 1.89, compression 1.86, buckling 1.53, first mode 39 Hz [C].

---

## 15. From solve to CAD

The frame CAD is **generated, not drawn**. MRSolve exports one skeleton CSV (`cad/bfeExportSkeleton.m`) with every node, member (with tube size and FE utilisation), bent hoop, suspension link and tab. Three SolidWorks macros turn it into a 3-D sketch, a weldment and trimmed tube ends. Change the skeleton, re-run, and the CAD follows, like a recipe card rather than a hand-made cake. The release skeleton for MR003 is r6.3g8: 162 points, 82 members, 2 bent hoops.

Packaging uses the simplest conservative shapes: capsules (a radius around a segment, cheap and exact for tubes), convex hulls for the engine, and swept volumes for moving parts, checked against the FS 2027 clearances with ISO 13920 build tolerance added.

---

## 16. What to distrust first

Ranked by how much each could move a decision (theory doc §15–16):

1. **Tyre grip.** No R35B data; the prior is physics-anchored. Grip level alone swings the score by about ±120 points.
2. **Aero correlation.** Low-order ClA with a 0.80 factor; no solved CFD yet.
3. **Restrictor coefficients.** Diffuser recovery, pulse factor and breathing β are placeholders that outweigh any runner-length change.
4. **The weld basis** for the frame joints (T 3.2.4) and the over-assumed load cases.
5. **Fuel BSFC** (uncalibrated until the MaxxECU logs exist).

Every one of these is a measurement or a CFD run away from being closed. The code is built so the new number goes into `car` once and every result updates.
