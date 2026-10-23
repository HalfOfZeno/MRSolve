# FSAE Suspension Kinematics Simulator — Theory and Code Guide

*Written for a first-year FSAE vehicle-dynamics engineer with no prior exposure to this codebase. Read it top to bottom once, then keep it as a reference. Every formula used in the code is derived here; every file is explained in terms of the physics it implements, not just what its inputs/outputs are.*

---

> **Retired code (16 Oct 2026).** The standalone report scripts and explorer apps
> from the original FSAE_Suspension_Sim (`runSuspensionSweep`, `runDesignAnalysis`,
> `runCarDynamicsAnalysis`, `SuspensionExplorerApp`, `CarDynamicsExplorerApp`,
> `plotSweepMetrics`, `computeHardpointSensitivity` + `perturbHardpointField`,
> `writeHpConfig`) are no longer called by anything in FSAE_SimSuite and were moved
> to `archive/superseded_2026-10-16/` (off the path, restorable). Their jobs are
> done by `examples/run_kinematics_report.m`, `report/designReport.m` and the
> app's Suspension page (`app/FSAE_SimSuite.m`, built on the same `core/` and
> `metrics/` functions this guide derives). `compareChassisCandidates` and
> `runLateralGSweep` stay (tests and the app use them).

## 0. How this project is organized, and how to use this document

The codebase lives at `FSAE_Suspension_Sim/` and is split into five folders:

- `config/` — hardpoint coordinates and vehicle parameters. This is the *only* place you should need to edit numbers as your car's design changes.
- `core/` — the actual kinematics solver: rotation math, root-finding, the corner solver, the sweep drivers. You will rarely need to touch this.
- `metrics/` — one function per output number (camber, toe, roll-centre height, roll stiffness, load transfer, ...). Each one is short, and each one's header comment explains *why* that number matters, not just how it's computed.
- `viz/` — plots (palette-driven, `vizPalette.m`), the animated GIF generators, and the two interactive apps: `SuspensionExplorerApp` (one corner) and `CarDynamicsExplorerApp` (whole car, §7.3).
- `main/` — the "entry point" scripts you actually run: `runSuspensionSweep.m` (corner kinematics report), `runDesignAnalysis.m` (vehicle-level design-impact report), and `runCarDynamicsAnalysis.m` (whole-car lateral-g report, §7.3).
- `tests/` — automated correctness checks, run with MATLAB's `runtests`.

This document walks through the theory in the order you'd need it to understand the code, not the order the files happen to sit in a folder listing: rigid-body rotation first, then how one corner is solved, then what each output number means physically, then the vehicle-level layer (roll balance, packaging, sensitivity) added in this latest round.

---

## 1. The physical problem and why it needs vector kinematics

A double-wishbone corner is two rigid triangular links (the upper and lower wishbones), each hinged to the chassis along a fixed axis, both also pinned to a third rigid body — the **upright** (which carries the wheel) — through ball joints. A **tie-rod** (front) or **toe-link** (rear) is a fourth rigid link, pinned to the upright and to a point that's either fixed to the chassis or moved by the steering rack.

If you only cared about the upright's *vertical* motion in the front-view plane, you could get away with 2-D graphical constructions (this is what "front-view swing arm" and "side-view swing arm" methods do, and this project still uses them for a few side-computations — see §5). But the upright doesn't just translate vertically: as the wishbones rotate, the upright's orientation changes too (camber changes, caster changes, the kingpin axis tilts), and figuring out that combined position-*and*-orientation change from first principles is what this whole solver exists to do. That's a genuine 3-D rigid-body problem, not a 2-D one, and the right tool for "rotate a rigid body about an arbitrary fixed 3-D axis" is **Rodrigues' rotation formula**.

### 1.1 Rodrigues' rotation formula (`core/rodriguesMatrix.m`, `core/rotatePointAboutAxis.m`)

Given a unit axis direction **û** and an angle θ, any vector **v** rotated by θ about an axis through the origin parallel to **û** becomes:

```
v' = v·cos(θ) + (û × v)·sin(θ) + û·(û·v)·(1 − cos(θ))
```

Intuitively: decompose **v** into a component *along* the axis (which doesn't move) and a component *perpendicular* to the axis (which rotates in the plane perpendicular to **û**, exactly like ordinary 2-D rotation, using **û × v** as the "other" in-plane basis direction). The three terms above are, respectively: the original vector's projection along the rotation (before removing the unwanted parallel-scaling), the perpendicular-plane sine term, and a correction that isolates the axial component so it doesn't get shrunk by the cosine term. Multiplying this out and collecting terms gives the equivalent **rotation matrix** `R(û, θ)`, which is what `core/rodriguesMatrix.m` actually returns (so repeated rotations can be composed as matrix multiplies rather than re-deriving cross products every time).

To rotate a point about an axis that does *not* pass through the origin (every wishbone axis in this project — `hp.upper.axisPoint`, `hp.lower.axisPoint`), `core/rotatePointAboutAxis.m` does the standard trick: translate so the axis passes through the origin, apply the Rodrigues rotation, translate back:

```
p' = axisPoint + R(axisDir, θ) · (p − axisPoint)
```

This one function is the computational core of the *entire* project — every wishbone-leg rotation, every bellcrank-arm rotation, every mirrored-hardpoint check ultimately calls it.

### 1.2 Why not just use a fixed 2-D swing-arm picture everywhere?

The classical front-view-swing-arm construction (draw a line from the ball joint through the wishbone's inboard pivot, in the Y-Z plane) is only exactly correct when the wishbone's rotation axis is *parallel to vehicle-X* — which happens to be true for every wishbone axis in this car's supplied hardpoints (see `ASSUMPTIONS.md`), but is not true in general (a wishbone with an inclined axis, common on cars using the axis tilt to generate anti-dive/anti-squat, breaks the simple graphical method). `core/swingArmLine2D.m` reproduces the classical construction *as a special case* of a fully general method: it computes the ball joint's instantaneous **velocity** direction (`v = axisDir × (ballJoint − axisPoint)`, i.e. the cross product that gives the tangential velocity of a point rotating about a 3-D axis) and projects that velocity into whichever 2-D view you ask for (front view = Y,Z; side view = X,Z). The "swing arm line" is just the line through the ball joint *perpendicular* to that projected velocity — for an X-parallel axis this collapses to exactly the textbook line-through-the-pivot construction, but it stays correct even when the axis is inclined. This is why the docstring in that file says it "generalises correctly to inclined axes" — it's solving the real 3-D problem and only *looking like* the 2-D textbook method in this car's particular geometry.

---

## 2. Solving one corner's pose: the "2-point-pin-plus-spin" method

### 2.1 Counting degrees of freedom

The upright is a single rigid body in 3-D space: 6 degrees of freedom (3 translation, 3 rotation). Two ball joints (upper — `UBJ` — and lower — `LBJ`) each constrain the upright to lie a *fixed distance* from a *known, already-computed* point (because each ball joint's *wishbone-side* position is fully determined the instant you pick a wishbone rotation angle — the wishbone is a rigid body rotating about a known fixed axis, so `UBJ = rotatePointAboutAxis(hp.upper.ballJoint0, axisPoint, axisDir, thetaU)` for whatever `thetaU` that wishbone has rotated to).

A ball joint removes 3 DOF (it fixes a point on the upright to a specific location in space) *per joint*, but the upright only has 6 DOF total, and two ball joints would naively remove 6 — except the two constraints aren't independent: the distance between `UBJ` and `LBJ` is fixed (they're both on the same rigid upright), so once you satisfy the *lower* ball joint constraint, the *upper* one only has 2 more independent constraints left to give (a point at a fixed distance from an already-fixed point lies on a sphere — 2 DOF of freedom on that sphere, not 3). So: 6 − 3 (lower BJ) − 2 (upper BJ, given the first) = **1 remaining degree of freedom** — a pure *spin* about the line connecting the two ball joints, i.e. about the **kingpin axis**. That's the "2-point-pin-plus-spin" name: two points pin down 5 of 6 DOF, and what's left is one spin angle, `thetaSpin`.

### 2.2 Closing the loop: the tie-rod constraint

`thetaSpin` isn't free in practice — it's set by the tie-rod (or toe-link), a rigid link of *fixed length* between a point on the upright (`TRO`, the tie-rod outboard ball joint, which spins around the kingpin axis exactly like any other upright-fixed point) and a point that's fixed to the chassis or moved by the steering rack (`hp.tie.inner0 + rackDisp · hp.tie.rackAxisDir`). The **loop-closure equation** is:

```
f(thetaSpin) = ‖ TRO(thetaSpin) − tieInner ‖ − tieRodLength0 = 0
```

This is one nonlinear scalar equation in one scalar unknown (`thetaSpin`), given `thetaU` and `thetaL` (the two wishbone angles, which are themselves linked to each other by the *kingpin length* constraint — the distance between `UBJ(thetaU)` and `LBJ(thetaL)` must also equal the physical kingpin length, a second, outer loop-closure equation solved for `thetaU` given `thetaL`). `core/solveCornerPose.m` therefore actually solves **two nested 1-D root-finding problems**: an outer one for `thetaU` (kingpin length constraint) wrapping an inner one for `thetaSpin` (tie-rod length constraint) — for every candidate `thetaU` the outer search tries, the inner search re-solves `thetaSpin` from scratch. `thetaL` (the lower wishbone angle) is the sweep's independent input, not solved for — it's literally what you're sweeping across to simulate bump/droop travel.

### 2.3 Why 1-D root-finding instead of a general nonlinear solver

Both loop-closure equations reduce to a **single scalar unknown** each — this is a direct consequence of the 2-point-pin-plus-spin insight in §2.1 (two of the upright's three rotational unknowns are pinned by geometry the instant you know the two wishbone angles; only the spin is free). That means you never need `fsolve` or any multivariate Newton method here — a 1-D bracket-and-bisect/secant method (MATLAB's `fzero`) is enough, and 1-D root-finding is both faster and, critically, *much easier to make robust* than multivariate solving. That robustness is the whole point of the next section.

---

## 3. The solver's defining design choice: never silently return a wrong answer

### 3.1 The problem with plain `fzero`

`fzero(f, x0)` needs a starting guess and will happily converge to *whatever* root is nearest that guess — including a root that doesn't correspond to the physically-reachable configuration, or it can simply fail to bracket a sign change and error out unhelpfully, or (worse) converge to a numerically-plausible-looking value that is actually outside the linkage's real range of motion (an **over-articulated** state — the geometry has been asked to do something physically impossible, like a tie-rod being asked to reach a point farther away than its own length). A suspension solver that's used for a *sweep* (hundreds of steps) needs to be able to say, cleanly, "this step has no physical solution" — silently returning a bogus number here is far worse than crashing, because bogus numbers quietly contaminate every downstream plot and metric.

### 3.2 `core/robustFzero.m` — bracket-scanning with an explicit "no solution" result

Instead of trusting one starting guess, `robustFzero` **scans a grid** of candidate values across the whole physically-plausible range, evaluates the loop-closure residual at every grid point, and looks for a **sign change** between adjacent grid points (the standard signal that a root lies between them, from the Intermediate Value Theorem). If it finds one, it calls `fzero` with that bracket (which is guaranteed to converge, because `fzero` bracketing is provably robust — unlike a single-guess Newton-style search). If it finds *no* sign change anywhere on the grid, it does **not** guess — it reports `converged = false` and returns the grid point with the smallest residual magnitude *only* as a diagnostic fallback (explicitly documented as not a real solution), together with a human-readable warning string explaining what physically failed (e.g. "kingpin length not reachable"). Every caller of this function is required to check the `converged` flag before trusting the returned pose — this discipline is what makes "over-articulation" a first-class, correctly-reported condition throughout the rest of the codebase, rather than a silent source of garbage data.

### 3.3 Continuation: staying on the right branch across a sweep

A loop-closure equation can have **multiple valid roots** (the tie-rod length constraint, for instance, is quadratic-like in structure and can be satisfied by two different `thetaSpin` values — physically, the upright "flipped" configuration versus the real one). If you re-solved from a *fixed* starting guess at every sweep step independently, nothing would stop the solver from jumping to a different, unphysical branch partway through a sweep, producing a visible discontinuity in the output. The fix used throughout this project — `core/runCornerSweep.m`, `core/runRollSweep.m`, and `core/runSteerBumpGrid.m` all do this — is **continuation**: seed each step's root search with the *previous step's converged solution* (`guess = struct('thetaU', pose.thetaU, 'thetaSpin', pose.thetaSpin)`), so the search always starts close to where the physical linkage actually was a moment ago, and naturally tracks the same branch as the sweep angle changes smoothly. `core/runSteerBumpGrid.m` extends this to two dimensions (steer AND bump swept together) with a two-source seeding rule: seed from the cell to the left (same bump, previous steer step) when one exists, else from the cell above (same steer, previous bump step) — this keeps every grid cell's search anchored to an already-converged neighbour in *either* direction.

---

## 4. Every output metric: the math, and why an FSAE engineer cares

All of the following are computed from a solved `pose` (which carries `UBJ`, `LBJ`, `TRO`, `wheelCenter`, `spinAxis`, `kingpinDir`, and the two solved angles).

**Camber and toe** (`metrics/computeCamberToe.m`) come directly from the direction of `pose.spinAxis` (the wheel's actual rotation axis, which tilts as the upright reorients): camber is the spin axis's tilt in the front (Y-Z) view from pure-lateral, toe is its tilt in the top (X-Y) view. *Bump steer* is just the toe-vs-wheel-travel curve at zero rack input — an unwanted toe change purely from suspension travel, with no steering input, is a defect because it steers the car every time a bump is hit.

**Caster and KPI** (`metrics/computeCasterKPI.m`) come from `pose.kingpinDir` (the UBJ→LBJ line): caster is the kingpin axis's tilt in the side (X-Z) view, KPI its tilt in the front (Y-Z) view. Caster adds self-centering feel and camber gain under steer; KPI (combined with caster) sets scrub radius.

**Roll-centre height, single-side** (`metrics/computeRollCenterFV.m`) uses the front-view swing-arm construction from §1.2: intersect the upper and lower wishbones' swing-arm lines to get the corner's **instant centre**, then draw a line from the (ground-projected) contact patch through that instant centre and find where it crosses the vehicle centreline (Y=0). This is the number computed everywhere *except* the new roll-under-roll analysis (§6.1), and it is only exactly correct when the car is symmetric *and* both wheels are at the same travel — i.e. at ride height, or during pure heave.

**Scrub radius and mechanical trail** (`metrics/computeScrubCasterTrail.m`) are the front-view and side-view offsets, respectively, between where the kingpin axis meets the ground and where the tyre's contact patch actually is. Scrub radius affects steering effort under braking/traction and kerb-kick; mechanical trail is a major source of the steering wheel's self-centering torque.

**Damper motion ratio** (`metrics/computeMotionRatios.m`) is `d(damperLength)/d(wheelTravel)`, computed by a central-difference gradient across the sweep; its *square* (the "installation ratio") is the multiplier that turns a spring rate into a wheel rate (derived properly in §6.2).

**Anti-dive/anti-squat/anti-lift** (`metrics/computeAntiGeometry.m`) use the *side-view* version of the same swing-arm/instant-centre method, compared against the geometric angle a fully-anti-'d suspension would need given the car's wheelbase, CG height, and brake/drive bias. Because every wishbone axis in this car's hardpoints is exactly parallel to vehicle-X, the side-view instant centre construction is degenerate (the ball joint's velocity has no side-view component) and this correctly returns 0% — a real property of *this* geometry, not a solver bug (see `ASSUMPTIONS.md`).

**Ackermann** (`metrics/computeAckermannSweep.m`) sweeps rack displacement (mirrored — negated — on the right side, since a physical rack shares one translation across both tie-rods) and compares the actual achieved inner/outer steer angle relationship, from the full 3-D solve, against the ideal Ackermann geometry for the car's wheelbase and front track.

---

## 5. This round's new features, in full

### 5.1 Roll centre *under actual roll*, and the mirroring sign-convention derivation

**The gap this closes.** Every metric above the corner solve implicitly treats a single wheel's travel sweep as "the" bump/droop condition — correct for pure heave (both wheels moving the same way), but during actual cornering the two wheels of an axle are in *different* states (one bump, one droop) at the same instant, and their instant centres are generally *not* mirror images of each other. The textbook-correct roll-centre construction during roll is: draw a line from **each** wheel's own contact patch through **its own** instant centre, and intersect the two lines — not the single-side shortcut in §4. `metrics/computeRollCenterPaired.m` implements exactly this.

**The sign-convention question, resolved.** To drive both wheels of an axle from one set of hardpoints, `config/mirrorHardpoints.m` negates every point's Y-coordinate (reflecting left to right) but leaves each wishbone's `axisDir = [1,0,0]` *unchanged*, because that vector's Y-component was already zero. This raises a real question that was previously an open item in `ASSUMPTIONS.md`: if you apply the *same* `thetaL` to both the left corner and its mirrored right counterpart, do both wheels move the *same* way (heave) or *opposite* ways (roll)?

Work it out with Rodrigues' formula. For a rotation about axis **û** = (1,0,0) through axis point *a*, a point at position *p* with in-plane offset (Δy, Δz) = (p−a) restricted to the Y-Z plane moves to:

```
Δy' = Δy·cos(θ) − Δz·sin(θ)
Δz' = Δy·sin(θ) + Δz·cos(θ)
```

For the **left** corner's lower ball joint, `Δy = ballJoint0.Y − axisPoint.Y = 540 − 250 = +290` (positive — the ball joint sits outboard of the inboard pivot, in the direction this car's convention calls +Y). For small positive θ, `Δz' ≈ Δy·sin(θ) > 0` — the ball joint moves **up** (bump).

For the **mirrored right** corner, both the ball joint's and the axis point's Y-coordinates get negated (`−540` and `−250`), so their *difference* also flips sign: `Δy = −540 − (−250) = −290`. Applying the *same* signed θ to the *same*, unflipped, axis direction (1,0,0) gives `Δz' ≈ Δy·sin(θ) = −290·sin(θ) < 0` for the same small positive θ — the right ball joint moves **down** (droop).

**Conclusion, verified numerically in the live MATLAB session before any code was written** (`thetaL = +10°` applied identically to both sides gave left wheel travel `+52.9 mm` and right wheel travel `−52.4 mm`): applying the *same* signed `thetaL` to a corner and its mirrored counterpart produces **opposite-sign wheel travel — i.e. roll, not heave.** This is because the reflection that produces the mirrored geometry inverts handedness, but the rotation axis direction is *not* also flipped to compensate — two sign flips that would cancel for a naive "just negate everything" mirroring don't both happen here, and the net result is exactly the roll motion you want. `core/runRollSweep.m` is built on this: it drives both sides with one shared, unnegated `thetaL` value. (Rack displacement, by contrast, genuinely is mirrored/negated for the right side, matching `computeAckermannSweep.m` — a steering rack's translation is one shared physical motion, not a per-side rotation, so it does not go through this handedness argument at all.) `tests/test_designAnalysis.m`'s `testRollSweepSignConvention` and `testRollCenterPairedMatchesSingleSideAtRideHeight` lock both the sign convention and the paired-construction's agreement with the single-side method (at θ=0, where they are mathematically required to be identical) into the permanent test suite, so this can never silently regress.

### 5.2 Roll stiffness and lateral load transfer

**Roll stiffness** (`metrics/computeRollStiffness.m`). Model one axle as two independent wheel springs of rate `K_w` (N/mm — already accounting for the pushrod/bellcrank installation ratio; see §5.3) separated by track width `t`. A small chassis roll angle φ (radians) deflects each wheel vertically by `(t/2)·φ`; the force in each spring is `K_w·(t/2)·φ`, acting at moment arm `t/2`; the two wheels' moments add (one compresses, one extends, both resisting the same roll direction):

```
M = 2 · [K_w·(t/2)·φ] · (t/2) = K_w·t²·φ/2   →   K_φ,springs = K_w·t²/2   (per radian)
```

An anti-roll bar adds roll stiffness *directly* (its own torque-per-angle rate) **without adding any wheel rate in pure single-wheel bump** — this is exactly why an ARB is the standard tool for changing roll/handling balance without changing ride quality: `K_φ,total = K_φ,springs + K_φ,ARB`.

**Front roll-stiffness percentage** — `100 · K_φ,front / (K_φ,front + K_φ,rear)` — is the number every team tunes first with springs and bars. First-order rule of thumb (all else equal): front roll-stiffness % above the front static-weight % trends toward understeer (more roll-resisted load goes to the front outside tyre, which — due to tyre load sensitivity, a real tyre generates progressively *less* than proportionally more grip as load increases — costs the front axle more grip than it gains); below trends toward oversteer.

**Lateral load transfer** (`metrics/computeLoadTransfer.m`) uses the standard two-term decomposition (Milliken, *Race Car Vehicle Dynamics*):

- **Geometric term** — goes straight through the suspension linkage via the roll-centre height, independent of spring/ARB rate entirely: `ΔW_geo,axle = (a_y/g) · W_axle · (RCH_axle / track_axle)`.
- **Elastic term** — goes through the *sprung* mass rolling about the roll axis (the line connecting front and rear roll centres) and reacting through the springs/ARBs, split between axles in proportion to each axle's *share* of total roll stiffness: `ΔW_elastic,axle = (a_y/g) · W_sprung · (h' / track_axle) · (K_φ,axle / K_φ,total)`, where `h'` is the sprung-mass CG height *above* the roll axis (found here by linearly interpolating the front/rear roll-centre heights along the wheelbase at the CG's estimated longitudinal position, itself approximated from `frontWeightFraction` — a documented approximation, flagged in the code, since this tool doesn't track a separate CG-longitudinal measurement).

These two terms are genuinely **independent design levers**: you can change the geometric term by moving a hardpoint (changing roll-centre height) without touching a spring, or change the elastic term by changing a spring/ARB rate without touching any hardpoint. Every `a_y/g` in the formulas above is used as a bare dimensionless multiplier (lateral acceleration already expressed in g's), which is why `computeLoadTransfer.m` never needs to introduce `9.81` explicitly anywhere in its own math — every term is "g's times a weight times a dimensionless geometric ratio."

### 5.3 Wheel rate and ride frequency

Wheel rate is `K_w = K_spring · installRatio`, where `installRatio = motionRatio²` (already computed from the pushrod/bellcrank geometry — see `metrics/computeMotionRatios.m`, §4). This project computes it as a **curve across the whole travel sweep**, not a single number, because a non-linear pushrod/bellcrank installation ratio means wheel rate genuinely is *not* constant across travel, even with a perfectly linear coil spring — sometimes a deliberate design choice (a rising-rate installation adds roll/pitch resistance only late in travel without needing a stiffer spring).

Ride frequency treats one corner as a single-DOF spring-mass system: `f = (1/2π)·√(k/m)`, with `k` the wheel rate (converted N/mm → N/m) and `m` the **sprung** mass supported by that corner. This is the number teams actually target (not spring rate directly), because it's normalised by the car's own mass — a stiffer spring on a heavier car can have the *same* ride frequency, and therefore very similar bump response, as a softer spring on a lighter one. Typical FSAE front ride frequencies run roughly 2–3.5 Hz, usually rear somewhat higher than front to keep pitch response settling in the right phase relationship — a rule of thumb the code does not enforce, only reports against.

### 5.4 Combined steer × bump, and the wheel-envelope packaging check

A 1-D bump-only sweep can miss the geometry's actual worst case, because a wheel in a real corner is never *just* in bump — it's turned *and* compressed simultaneously. `core/runSteerBumpGrid.m` solves a full 2-D grid over `(thetaL, rackDisp)` with the two-directional continuation seeding described in §3.3, and `metrics/computePackagingClearance.m` screens **every converged cell** for the worst-case distance between the moving linkage (wishbone legs, tie-rod, pushrod) and the tyre's own swept volume.

The tyre's swept volume is approximated as an **annular cylinder** (a tube): axis = the wheel's spin axis, outer radius = `hp.wheel.staticRadius`, half-length = `hp.wheel.width/2`, and — this detail matters — an **inner exclusion radius** `hp.wheel.rimRadius`, because any point radially *inside* the rim is normal hub/upright/brake territory, not a real interference. (An earlier version of this check modelled the tyre as a *solid* cylinder and produced a false-positive −171 mm "clearance" for the tie-rod's inboard steering-arm connection — a point that legitimately sits well inside the wheel's outer radius, exactly where a steering arm is supposed to be. `core/pointToCylinderClearance.m` was corrected to treat that inner region as "not a concern" — `clearance = +Inf` there — rather than as automatic interference; `tests/test_designAnalysis.m`'s `testPointToCylinderClearanceAnnulus` locks this behaviour in.) A reported clearance is **centreline-to-tyre-surface**, since each link is modelled as a zero-thickness line — always subtract your actual rod/tube diameter, plus a safety margin, before trusting a small positive number as genuinely safe. The same screen also reports the lowest Z reached by any linkage point across the whole grid, as a ground-strike risk proxy for the suspension hardware itself (not a full underbody/floor clearance check — this tool doesn't model the floor at all).

`metrics/computeShockStrokeUsage.m` compares the damper-length *range* actually demanded by the sweep (`max − min` of `damperLength`, ignoring non-converged steps) against the physical shock's available stroke (`vp.shockStrokeMax`) — catching the common mistake of a bellcrank ratio that geometrically calls for more travel than the shock you actually bought can provide.

### 5.5 Hardpoint sensitivity

`metrics/computeHardpointSensitivity.m` answers "which hardpoint should I actually spend manufacturing precision on?" by **central finite difference**: for every X/Y/Z coordinate of the six real (CAD-sourced) hardpoints, nudge that one coordinate by `+δ` and `−δ` (`core/perturbHardpointField.m` returns a perturbed copy of the hardpoint struct without disturbing anything else), re-run a short sweep for each, and divide the change in a summary metric (bump-steer gain, camber gain, or ride-height roll-centre height) by `2δ`:

```
sensitivity ≈ [metric(hp + δ) − metric(hp − δ)] / (2δ)
```

This is the standard central-difference approximation to a partial derivative, accurate to second order in δ (error scales as δ², versus first order for a one-sided difference) — `δ = 1 mm` is small enough to stay in the locally-linear regime for this geometry while staying well above the solver's own convergence-tolerance noise floor. A hardpoint with large sensitivity means a small build/assembly error there noticeably changes the car's behaviour and deserves tight tolerance; a hardpoint with tiny sensitivity can be built more loosely without real consequence — exactly the kind of question a GD&T or tolerance-stack-up decision should be based on, and one that is otherwise very hard to build intuition for by hand.

### 5.6 Half-shaft articulation and the FSAE rules cross-check

`metrics/computeHalfShaftAngle.m` computes a rear (driven) half-shaft's working angle from pure-lateral, `angle = acos(|v̂ · ŷ|)` where `v̂` is the unit vector from the differential output (`hp.driveshaft.inboardPoint`, a new placeholder) to the wheel centre — every real CV joint has a maximum rated working angle beyond which torque capacity drops and the joint can bind or fail, so a geometry that looks perfectly fine kinematically can still be undriveable in practice.

`metrics/checkFSAERulesCompliance.m` cross-checks the small subset of the FSAE rulebook that follows directly from suspension geometry and travel — pulled directly from the project's own rules PDF, not guessed: wheelbase ≥ 1525 mm (V.1.2), the smaller track ≥ 75% of the larger (V.1.3.2), and usable wheel travel ≥ 50 mm front and rear (V.3.1.1). It also reports the packaging check's lowest-linkage-Z as a loose, explicitly-labelled *analog* of the Lower Side Impact Structure ground-clearance rule (V.1.4.2) — not the actual rule, since this tool has no chassis-structure model, only a suspension-linkage one.

---

## 6. How to actually use this, as a first-year VD engineer

1. **Start with `main/runSuspensionSweep.m`.** It gives you the corner-by-corner kinematics report: camber/toe/caster/KPI curves, roll-centre height (single-side), scrub/trail, motion ratio, anti-geometry, Ackermann, plus the singularity report telling you which sweep steps didn't converge.
2. **Then run `main/runDesignAnalysis.m`.** It layers every feature from §5 on top, with a plain-English explanation printed before each number — read its own source as a second pass through this document, condensed to what actually runs.
3. **Every `vp.*` value in `config/vehicleParams.m` is a placeholder** until you replace it with real numbers from your own car (mass rollup, spring/ARB rates you've actually bought, CV joint spec sheets). The *structure* of every analysis here is trustworthy; the *numbers* are only as good as those inputs — the code goes out of its way to comment every placeholder as exactly that.
4. **Use `viz/SuspensionExplorerApp.m` to build intuition.** Run it, drag the slider, switch metrics, switch corners — the help text under each metric's plot is a condensed version of §4 above, in the moment you need it.
5. **When a number surprises you, ask whether it's a real property of the geometry or a solver artifact.** This codebase's whole design philosophy (§3) is to make that distinction *visible* rather than hidden — a `converged = false` flag, a red over-articulation banner, or a `*** EXCEEDS ***` warning in `runDesignAnalysis.m`'s output means "the geometry actually does this," not "something crashed." Several such findings surfaced on this car's current *placeholder* pushrod/bellcrank/driveshaft geometry (damper stroke demand exceeding the placeholder shock's stroke, half-shaft angle exceeding the placeholder CV rating) — expected and appropriate given those values haven't been replaced with real parts yet, and exactly the kind of thing this layer of analysis exists to catch *before* the car is built.

---

## 7. Visual language, and the whole-car (4-wheel) lateral-g model

### 7.1 Why the 3-D view changed, and how it stays consistent everywhere

Every 3-D view in this project - the static assembly plot, both animated
GIFs, and both interactive apps - now shares one palette
(`viz/vizPalette.m`) and one drawing routine (`viz/drawCornerLinkage.m`):
ball joints are shaded spheres (they are physically spherical bearings),
the tyre is a shaded 3-D cylinder built from the SAME geometric model
(center/axis/radius/half-width) already used by the packaging-clearance
safety check (`metrics/computePackagingClearance.m`) - so the picture and
the numeric interference check are guaranteed to agree by construction,
not just by convention. A ground-plane grid gives a fixed visual reference
for ride height, and every link type keeps one fixed colour everywhere it
appears, the same idea commercial K&C tools (Lotus Shark,
OptimumKinematics) use: learn the palette once, read any view at a glance.

`viz/plotAssembly3D.m` (one corner) and `viz/plotCarAssembly3D.m` (any
subset of the four corners, §7.3) both call `drawCornerLinkage.m` for the
actual geometry, and share `viz/drawGroundPlane.m` /
`viz/drawComponentLegend.m` for the rest of the scene - a corner therefore
looks pixel-for-pixel identical whether it's drawn alone or as part of the
whole car. `viz/animateSweep.m` and `viz/animateCarSweep.m` pass
`showLegend=false` for every animation frame, since rebuilding an identical
legend 20-100+ times per GIF is pure overhead for information that never
changes frame to frame.

### 7.2 Coordinate system (confirmed, not assumed)

Every hardpoint and solved pose shares ONE frame: origin at the midpoint of
the front axle, at the ground plane (Z=0); X = rearward+, Y = outboard+
(per side, before mirroring), Z = up+. Front-corner geometry sits near X=0;
rear-corner geometry sits near X ≈ +wheelbase. Because
`config/mirrorHardpoints.m` only negates Y, front/rear and left/right
hardpoints can all be plotted together with no extra offset math - see
`viz/plotCarAssembly3D.m`, which does exactly that.

### 7.3 The whole-car (4-wheel) lateral-g model (`core/runLateralGSweep.m`)

**The question this answers:** "what does the whole car look like, all four
corners at once, at a given lateral acceleration" - not a new physics
model, but a new *composition* of physics this project already had and had
already verified:

1. **Lateral-g → chassis roll angle.** `metrics/computeLoadTransfer.m` now
   also returns `rollAngleDeg`, the standard single-DOF quasi-static roll
   gradient: the sprung mass's overturning moment about the roll axis
   (`Ws * ayG * hPrime`, converted mm→m) is reacted entirely by the
   combined spring+ARB roll stiffness (`KphiTotal`, §5.2):
   `rollAngleDeg = (Ws * ayG * hPrime / 1000) / KphiTotal`.
   This is a **single rigid chassis** assumption (no torsional flex
   splitting front and rear roll angles apart) - the same simplification
   already implicit in the elastic load-transfer term, just made explicit
   here since it now drives geometry, not just a force number.

2. **Chassis roll angle → each axle's thetaL.** `core/runRollSweep.m`
   already solves a paired left/right sweep for one axle at a shared,
   signed thetaL (§5.1's roll-under-roll construction, sign-verified both
   numerically and analytically). `runLateralGSweep.m` runs that sweep once
   per axle across a modest thetaL range (±20°, 41 points), builds a
   kinematic roll-angle lookup `phiKin(thetaL) = atan2d(travelL - travelR,
   track)`, and inverts it (linear interpolation) to find the thetaL that
   produces the TARGET rollAngleDeg from step 1 - the same shared roll
   angle is used for both axles, since a single rigid chassis has exactly
   one roll angle.

3. **thetaL → four solved corner poses.** With `thetaFront`/`thetaRear`
   known, `core/solveCornerPose.m` is called directly for FL, FR (mirrored),
   RL, RR (mirrored) - the exact same corner-pose solver as everywhere else
   in this project, with continuation seeding across the ayG sweep.

**What this deliberately does NOT model, and why:** this solver has no
steering-rack degree of freedom anywhere in the codebase - the tie-rod's
inboard point (`hp.tie.inner0`) is fixed in every sweep this project has
ever run, including this one. So `runLateralGSweep.m` reproduces body ROLL
response to lateral acceleration correctly (every corner genuinely solved
through the real linkage), but the front wheels do not turn for cornering.
Rather than fake a steering DOF that isn't actually solved, the Ackermann
angle is reported numerically (`csweep.steerDeg`, an illustrative reference
scaled to the sweep's own max |ayG|) and both `CarDynamicsExplorerApp.m`
and `main/runCarDynamicsAnalysis.m` say so explicitly. Adding a real rack
DOF would mean re-deriving the tie-rod loop closure with a moving inner
point - a solver-level change, future work, not a visualisation change.

**Where to see it:** `CarDynamicsExplorerApp.m` (interactive: a lateral-g
slider, a 4-wheel/front-2/rear-2 view toggle, and a live readout of roll
angle and per-wheel load), `main/runCarDynamicsAnalysis.m` (scripted
report + a static 4-wheel figure at max lateral-g), and
`viz/animateCarSweep.m` (the ping-pong GIF analogue of
`viz/animateSweep.m`, `figures/CarAssembly_4Wheel_Cornering.gif`).

---

## 8. The 2026-09-21 three-pass code review: findings, fixes, and scores

Per an explicit request ("review the code as a high-level engineer ... check
it for bugs or edge cases or functions that stray away from their
mathematical basis ... repeat this 3 times, giving a score"), the whole
codebase was reviewed three times, each pass fixing what it found before the
next pass began. This section is the record of that review - what was
checked, what was found, how it was fixed, and how it was verified.

### Pass 1 - core/, metrics/, config/, main/ read and reasoned through line by line

Every file in `core/` and `metrics/` was read in full and checked against its
own stated mathematical basis (not just "does it run"). Five real issues
were found and fixed:

1. **`metrics/computeAckermannSweep.m`** hardcoded the right wheel as
   "outer" and the left as "inner" when computing %Ackermann - only
   correct for one rack-sweep direction, and dormant because the sole
   caller (`main/runSuspensionSweep.m`) only ever swept `rackDisp >= 0`.
   Zero test coverage existed for Ackermann anywhere in the project. Fixed
   to determine outer/inner PER POINT by comparing `abs(steerLeft)` vs.
   `abs(steerRight)`, so it is correct for a sweep in either direction;
   added `tests/test_ackermann.m` (2 tests: mirrored-sweep symmetry, and
   the ideal-Ackermann formula checked independently against a plain
   evaluation of the same geometric relation).
2. **`metrics/computeLoadTransfer.m`**'s `pctLLTFront` was a raw `0/0`
   division at `ayG=0` (NaN) - surfaced as "N/A" in the car-dynamics app's
   readout at ride height. Every term feeding it is proportional to `ayG`,
   so the ratio actually has a well-defined LIMIT as `ayG->0` (the `ayG`
   factor cancels algebraically). Fixed by computing the ratio from the
   underlying per-g coefficients directly, which gives the IDENTICAL value
   for every `ayG ~= 0` and is also defined at `ayG=0` - a genuine
   mathematical fix (removing a removable singularity via its true limit),
   not a fallback/hack. Regression test added to
   `tests/test_designAnalysis.m`.
3. **`metrics/checkFSAERulesCompliance.m`**'s `V.1.4.2` row had the
   inequality backwards relative to the actual rule: V.1.4.2 requires the
   Lower Side Impact Structure to be LOW to the ground (a MAXIMUM distance,
   <=90mm / <=75mm target), but the check tested the suspension linkage's
   lowest point against a MINIMUM (`pkgF.lowestZ >= 75`) - the opposite
   physical concern (ground-strike/packaging risk for the suspension
   hardware, not chassis side-impact compliance). Fixed by relabeling the
   row as informational-only (no longer citing V.1.4.2's number as if it
   were being checked), and by verifying every OTHER rule citation and
   threshold in this file word-for-word against the actual **Formula SAE
   Rules 2027 V1.0** (1 Sept 2026, the project's Google Drive, FSAE > 01
   Rules & Compliance - superseding the earlier V0 public-comment draft):
   V.1.2 wheelbase >=1525mm, V.1.3.2 track ratio >=75%, and V.3.1.1 minimum
   usable wheel travel 50mm are all unchanged between the draft and V1.0
   and still correctly cited.
4. **`config/vehicleParams.m`**: `vp.wheelbase` is a placeholder (1535mm),
   comfortably above the V.1.2 minimum - but its own comment notes the
   REAL measured front-rear ball-joint X spacing from the CAD hardpoints is
   ~1520mm, which is BELOW the 1525mm minimum. This is a real compliance
   risk hidden behind a rounder placeholder number, not a code bug -
   strengthened the comment into an explicit caution so a PASS from
   `checkFSAERulesCompliance.m` isn't trusted on this rule until the real
   wheelbase is measured and entered.
5. **`main/runDesignAnalysis.m`** located its ride-height / zero-roll sweep
   index with exact floating-point equality (`find(vec == 0, 1)`) in four
   places, unlike the more robust `findClosest` pattern already used for
   the same purpose in `main/runSuspensionSweep.m`. It worked today only
   because the specific sweep ranges/point-counts happen to land exactly on
   0; a different point count (e.g. an even one) would silently return an
   empty index. Fixed with a local `findClosest` helper (matching the
   existing project convention).

**Pass 1 score: quality 7/10, completeness 8/10, robustness 7/10 (~7.3/10
overall).** The architecture and documentation were already strong and the
vast majority of `core/`/`metrics/` had no issues at all, but this pass
surfaced one real dormant bug, one genuine mathematical edge case, one
rules-compliance mislabeling, and a data/robustness risk worth fixing before
calling it done.

### Pass 2 - the sweep/roll/motion-ratio numerical machinery

A second, independent pass focused specifically on the files that hadn't
yet been read with review-level scrutiny in Pass 1: `core/runCornerSweep.m`,
`core/runRollSweep.m`, `core/runSteerBumpGrid.m`, `core/solveBellcrank.m`,
`metrics/computeMotionRatios.m`, `metrics/computeWheelRate.m`,
`metrics/computeRollStiffness.m`, `metrics/computeRollCenterPaired.m` - the
functions underpinning the roll/whole-car model added this project round,
and therefore the least battle-tested by time.

6. **`metrics/computeMotionRatios.m`** called MATLAB's `gradient()`
   directly on `damperLength`/`wheelTravel` data that legitimately contains
   NaNs (from non-converged sweep steps - see `core/runCornerSweep.m`'s own
   documented NaN-propagation design). `gradient()`'s central difference
   uses BOTH neighbours at every interior point, so one non-converged
   neighbour silently poisons the motion ratio at the ADJACENT, otherwise
   perfectly valid, step too - one extra valid data point lost at every
   boundary of a non-converged region. **This was confirmed LIVE, not just
   theoretical**: re-running `main/runSuspensionSweep.m` on the shipped
   hardpoints showed 12/101 front and 11/101 rear steps failing to converge
   at the droop end of the demo sweep (bellcrank/pushrod lock-out), which
   means the old code was silently discarding one additional valid
   motion-ratio point at the edge of that region on both corners. Fixed
   with a NaN-aware finite-difference implementation that only differences
   against neighbours that are actually valid (falling back to a one-sided
   difference at a boundary, and to NaN only when no valid neighbour exists
   at all) - proven, and unit-tested, to be numerically IDENTICAL to
   `gradient()` everywhere the data is fully converged, so this is a pure
   robustness fix with zero behaviour change in the common case. Two
   regression tests added to `tests/test_designAnalysis.m`: an equivalence
   check against `gradient()` on clean data, and a poisoning check that
   plants a single NaN mid-sweep and verifies its immediate neighbours stay
   finite and match the expected one-sided difference.

The rest of this group (`runCornerSweep.m`, `runRollSweep.m`,
`runSteerBumpGrid.m`, `solveBellcrank.m`, `computeWheelRate.m`,
`computeRollStiffness.m`, `computeRollCenterPaired.m`) were read in full and
checked against their documented derivations - no further issues found; the
continuation-seeding pattern, the roll sign convention, and the
paired-roll-centre construction are all self-consistent and match their
docstrings.

**Pass 2 score: quality 8/10, completeness 8.5/10, robustness 8.5/10
(~8.3/10 overall).** The one issue found was a real, live numerical
robustness gap in newly-added core machinery; fixing it (and confirming the
fix is provably a no-op on already-converged data) closes a meaningful gap
without touching any already-correct behaviour.

### Pass 3 - hunting the same bug class project-wide, plus app-level re-verification

Having found the `==0` fragility once (Pass 1, item 5) and the NaN-poisoning
pattern once (Pass 2, item 6), Pass 3 specifically grepped the whole project
for the SAME bug classes recurring elsewhere, rather than assuming they were
isolated.

7. Three more `find(vec == 0, 1, 'first')` instances turned up:
   `core/runLateralGSweep.m` (`idx0F`/`idx0R`, looking up ride height in its
   internal `thetaLookup` grid - this one had **no fallback guard at all**,
   so an empty index would have silently propagated an empty roll-centre
   height into `computeLoadTransfer.m` with no clear failure point - the
   most severe of the four instances found across the project), and
   `viz/CarDynamicsExplorerApp.m` / `viz/SuspensionExplorerApp.m` (×2),
   which did have a softer `if isempty(...), ... = round(n/2); end`
   fallback (so these wouldn't crash, just silently pick a
   nearest-by-POSITION index rather than nearest-by-VALUE under unusual
   sweep parameters). Rather than patching each site with its own local
   copy, all four were consolidated onto one new shared utility,
   **`core/findClosestIndex.m`**, and every call site (including revisiting
   the Pass-1 fix's intent, though that one's local helper was left as-is
   since it was already correct and tested) now uses the same robust,
   never-empty lookup. Verified via: full test suite re-run (35/35 still
   passing), both `SuspensionExplorerApp.m` and `CarDynamicsExplorerApp.m`
   smoke-tested open-and-close cleanly post-fix, and
   `main/runCarDynamicsAnalysis.m` re-run end-to-end producing byte-for-byte
   identical output to before the refactor (proving it is a pure robustness
   fix, same as Pass 2's).

No further issues were found on this pass. One pre-existing item was
reconfirmed as correctly OUT of scope rather than fixed:
`main/Project_1_OrbitalCalculator_ORBMECHYDM.m` is an unrelated orbital-
mechanics coursework file that appears to have been saved into this
project's `main/` folder by mistake - it is untouched, since it isn't this
project's code to manage, but it's flagged here for whoever owns that file.

**Pass 3 score: quality 8.5/10, completeness 9/10, robustness 8.5/10
(~8.7/10 overall).** Generalizing the fix into a shared, tested utility
rather than four one-off patches, and proving byte-for-byte output
equivalence on the full whole-car analysis script, is what pushes this past
the 8.5/10 target the review was run to reach.

### Overall verification

- Full suite: **35/35 tests passing** (31 pre-review + 4 new: 2 Ackermann,
  2 motion-ratio; 1 existing load-transfer test extended in place) via
  `runtests('tests', 'IncludeSubfolders', true)`.
- `main/runSuspensionSweep.m`, `main/runDesignAnalysis.m`, and
  `main/runCarDynamicsAnalysis.m` all re-run end-to-end post-fix with no
  errors and sane output (including a live demonstration of the
  `pctLLTFront` fix: the whole-car sweep table now shows a real 45.3% at
  `ayG=0.00`, matching every other row, instead of the old NaN/"N/A").
- `SuspensionExplorerApp.m` and `CarDynamicsExplorerApp.m` both smoke-tested
  open/close cleanly after all fixes.
- Every rule citation in `metrics/checkFSAERulesCompliance.m` was checked
  word-for-word against the actual **Formula SAE Rules 2027 V1.0** PDF (not
  just trusted from the code's own comments).

---

## 9. The Ohlins TTX25 MkII damper: real spec data and the force model

Confirmed 2026-09-22: the team's actual damper is an **Ohlins TTX25 MkII
(2015)**, and three source datasheets were supplied
(`FSAE_Schematic_2014.pdf`, `_TTX25_MkII_Dyno_N_vs_mmps.pdf`,
`db_springs.pdf`). This section records what each one says and how it was
turned into code.

### 9.1 The damper's architecture (`FSAE_Schematic_2014.pdf`)

The schematic (a Cane Creek TTX-25 cutaway - Ohlins' TTX line shares this
architecture) shows a **twin-tube** damper with a **remote gas reservoir**:
nitrogen gas is isolated from the working oil by a dividing piston, so gas
pressure doesn't act directly on the main piston rod the way it does in a
monotube/piggyback design. More importantly for modelling purposes, it
shows **four completely separate adjusters** - Low Speed Compression (LSC),
High Speed Compression (HSC), Low Speed Rebound (LSR), High Speed Rebound
(HSR) - each its own poppet/needle valve with its own check valve, so
compression and rebound genuinely do not share a circuit, and neither do
low-speed and high-speed flow. This is why the dyno sheet below can sweep
all four independently, and why the force model in §9.3 keeps compression
and rebound as two separate curves rather than one symmetric one.

### 9.2 The real dyno data (`_TTX25_MkII_Dyno_N_vs_mmps.pdf`)

The sheet is Öhlins' own dynamometer output: Force (N) vs. absolute
velocity (mm/s), swept 0-255mm/s, for six internal valve (shim-stack)
specs (C11/R11, C12/R12, C13/R13, C21/R21, C22/R22, C23/R23), each with
its own low-speed adjuster sweep (0, 2, 4, 6, 10, 15, 25 clicks from fully
closed, at a fixed high-speed setting) and high-speed adjuster sweep (0,
1, 2, 3, 4.3 turns from fully open, at a fixed low-speed setting). The
sheet states explicitly: **TTX25 MkII units delivered to FSAE and QM
customers carry the C12/R12 valve spec** - that is the page this project
uses.

The chart is a printed plot, not a digitized data table, so only ONE point
on it is precisely quantifiable without re-digitizing pixels: each
sub-chart's auto-scaled axis extreme, which corresponds to the stiffest
curve actually traced (LS = 0 clicks from closed, HS = 4.3 turns from
open - both circuits toward their stiffest end) at the sweep's top speed.
For the C12/R12 sheet that is **~780N in compression and ~684N in
rebound at ~255mm/s**. That single, real, chart-read number is the entire
calibration anchor for §9.3's model.

### 9.3 The force model (`metrics/computeDamperForce.m`)

A genuine 4-way-adjustable nonlinear valve is not reproducible from one
data point, so `computeDamperForce.m` uses the textbook first-pass
idealisation instead: a **bilinear** curve (a steeper low-speed slope up
to a knee velocity, then a shallower high-speed slope beyond it),
separately for compression and rebound. Given the anchor
`F(255mm/s) = 780N` (compression) `/ -684N` (rebound):

```
F(v) = k_low * v                          for |v| <= v_knee
F(v) = k_low*v_knee + k_high*(|v|-v_knee) for |v| >  v_knee     (sign of v)
```

with `v_knee + lowHighRatio*(v_max - v_knee)` as the denominator solved
against the anchor force to get `k_low`, and `k_high = lowHighRatio *
k_low`. Every number beyond the one real anchor point is an explicitly
tagged assumption (`ASSUMED-DAMPER-1` through `-4`, matching this
project's existing `ASSUMED-#` convention from `ASSUMPTIONS.md`):

- **`v_knee = 25mm/s`** (`ASSUMED-DAMPER-1`) - the low-speed sweep's own
  tested click range (0-25 clicks) sits entirely in this low-velocity
  region, and the chart visibly rises far more steeply near the origin
  than beyond it.
- **`lowHighRatio = 0.25`** (`ASSUMED-DAMPER-2`) - one equation cannot
  solve for two independent slopes; 4:1 is a commonly-cited approximate
  ratio for this class of racing twin-tube damper.
- **Softening for the configured adjuster setting**
  (`ASSUMED-DAMPER-3`/`-4`) - `vp.damperLSClicksFromClosed` (0-25) and
  `vp.damperHSTurnsFromOpen` (0-4.3) each contribute a linear fraction of
  "how close to fully open" they are, averaged 50/50 (nothing in the
  datasheet quantifies their relative contribution to total force), and
  floored at 35% of the stiffest-setting force even fully soft (a damper
  is never truly "off").

The result should be trusted to roughly **±30%**, not as a precise
digitization - it is meant for first-pass checks (does a pushrod/
bellcrank/mount need to survive roughly this much force?), reported in
Section 2b of `main/runDesignAnalysis.m`, not for actually tuning the
damper. `tests/test_damperForce.m` locks in: zero-velocity is zero-force,
sign correctness, monotonicity in velocity, the exact anchor-point
reproduction at the stiffest setting (this is what confirms the
calibration algebra is right), the compression-vs-rebound asymmetry, and
that softening the adjusters reduces (but never zeroes) the force.

### 9.4 The real spring data and the two 2026-09-27 corrections (stroke, then spring family)

Round 6 (2026-09-22) originally sourced `vp.springRateFront`/
`vp.springRateRear` AND `vp.shockStrokeMax` from the same document,
`db_springs.pdf` - Cane Creek's DBB2.25 coil-spring catalog, 2.25in
(57.15mm) travel, available in 50 lb/in steps from 250 to 750 lb/in (43.8
to 131.3 N/mm). Two corrections followed on 2026-09-27:

1. **The stroke was the wrong part entirely.** `vp.shockStrokeMax` had
   been set to 57.15mm - the Cane Creek SPRING's travel, not the Ohlins
   TTX25 MkII damper's own stroke (close only by coincidence). The real
   figure, from Ohlins' own TTX25 MkII FSAE "200/57" part number
   (P/N GTTX25, ohlins.eu/en/products/automotive/ttx-25-mkii-fsae-200--6682):
   200mm extended eye-to-eye, **57mm stroke**, ~143mm compressed.
   Corrected `57.15` → `57`.
2. **The spring family itself was unconfirmed, then confirmed as Ohlins.**
   The user confirmed the fitted springs are Ohlins-family, not Cane
   Creek DBB2.25. Verified via Ohlins' own product page (13-step range,
   150-650 lb/in / 26.3-113.8 N/mm) and a reseller's spring listing
   specifically for this damper (3dmmotorsport.com, Hyperco-brand springs
   cataloged for the Ohlins TTX25 FSAE). `vp.springRateFront = 43.8` N/mm
   (250 lb/in) and `vp.springRateRear = 52.5` N/mm (300 lb/in) are both
   real steps in the Ohlins catalog too, so **no numeric change was
   needed** - only the source citation in `config/vehicleParams.m`'s
   comment, which now cites Ohlins as primary and keeps the superseded
   Cane Creek catalog listed for history only.

Neither correction is a ride-frequency-target-driven spring selection
(see `vehicleParams.m`'s comment for the full catalog when that exercise
happens). See `ASSUMPTIONS.md`'s two "Correction 2026-09-27" entries for
the full writeup and sources.

### 9.5 The rest of the real Ohlins TTX25 MkII FSAE spec (2026-09-27)

Besides the stroke and spring-family corrections above, Ohlins' own
product page and the dyno sheet (`_TTX25_MkII_Dyno_N_vs_mmps.pdf`,
`kaztechnologies.com`) give several more real numbers that weren't yet in
`config/vehicleParams.m`:

- **Physical size/mass**: 200mm eye-to-eye fully extended, ~143mm fully
  compressed (both already used for the stroke correction above), and
  **394g** for the damper body alone, without a spring - now
  `vp.damperLengthExtendedMm`, `vp.damperLengthCompressedMm`,
  `vp.damperWeightG`.
- **Spherical bearings** (rod-end joints at both eyes): 8mm bore, 8mm ball
  width, 15mm outer diameter - now `vp.damperBearingIdMm`,
  `vp.damperBearingWidthMm`, `vp.damperBearingOdMm`. Useful for mount/
  bracket-clearance and rod-end selection, which nothing in this project
  modelled before.
- **The full valve-spec list** the dyno sheet documents (six shim-stacks:
  C11/R11, C12/R12, C13/R13, C21/R21, C22/R22, C23/R23) - now
  `vp.damperValveSpecOptions`, for reference; `vp.damperValveSpec` (the one
  actually fitted, C12/R12) is unchanged.
- **Real adjuster detent positions** - not just the 0/max softening
  endpoints `metrics/computeDamperForce.m` already used, but the actual
  physical clicks/turns the dyno sheet was swept at: LS = 0, 2, 4, 6, 10,
  15, 25 clicks from fully closed (3mm hex); HS = 0, 1, 2, 3, 4.3 turns
  from fully open (12mm hex). Now `vp.damperLSClickOptions` /
  `vp.damperHSTurnOptions`. `computeDamperForce.m` now checks
  `vp.damperLSClicksFromClosed`/`vp.damperHSTurnsFromOpen` against these
  lists and raises a non-fatal `computeDamperForce:notARealLSDetent` /
  `...:notARealHSDetent` warning if the configured setting isn't a real
  physical detent (e.g. 12 clicks, or 2.5 turns) - catches a config typo
  without changing any force number when the setting IS valid (the shipped
  default, 10 clicks / 2 turns, is a real detent and stays silent). Two new
  tests in `tests/test_damperForce.m` cover both the warning-free and
  warning-raised paths.

None of this changes any existing damper-force, stroke-usage, or roll-
balance number - it is purely additive real data (dimensions/mass/
bearing spec/valve options/detent lists) plus one new, non-fatal input
check. The full test suite and `main/runDesignAnalysis.m`'s Section 2b
were both re-verified after this addition, producing the same force
numbers as before at the default setting.

---

## 10. Round 7 (2026-09-22): steering-rack DOF, the FSAE_LTS connector, and two data-ready scaffolds

User asked, after a ranking exercise, to build the highest-relevance
additions - checking first that none of them duplicated the separate
`FSAE_LTS` lap-time project (confirmed by reading its own status doc: LTS
already owns the tire model, GGV envelope, differential model, racing-line
optimizer, and full lap-time solver, so nothing here reimplements any of
that) - and, for anything blocked on data the team doesn't have yet (real
digitized damper dyno data; real bushing-compliance rig/FEA data), to build
the LOGIC and FUNCTIONS ready to receive it rather than skip it.

### 10.1 A real steering-rack degree of freedom, at the whole-car level

`core/solveCornerPose.m` has always accepted a `rackDisp` argument, used at
the single-corner level by `metrics/computeAckermannSweep.m` and
`core/runSteerBumpGrid.m` - but `core/runLateralGSweep.m` (the whole-car
lateral-g sweep) always called it with `rackDisp=0` for both front corners,
so the "Ackermann steer angle" it reported was pure illustrative text, never
actually applied to the geometry (the front wheels never visually turned).

The fix reuses exactly the same closed-loop machinery, now applied at the
whole-car level:

1. **Precompute a rack -> steer-angle lookup** once per sweep call, by
   solving both front corners (`hpFrontL` with `+rackLookup(k)`, `hpFrontR`
   with `-rackLookup(k)`, mirroring `computeAckermannSweep.m`'s own
   convention) at ride height (`thetaL=0`) across `rackLookup =
   linspace(-40, 40, 81)` mm (**ASSUMED-STEER-2**: no real rack-travel limit
   is known for this car, so this range is chosen wide enough to bracket the
   illustrative target angle below, with `interp1(...,'extrap')` covering
   anything outside it). For each rack value, `isRightOuterLookup(k) =
   abs(steerR(k)) >= abs(steerL(k))` determines, EMPIRICALLY from the real
   solve (never hard-coded), which side is the outer wheel at that rack
   sign - this project's Ackermann sense is a consequence of its hardpoints,
   not an assumption.
2. **At each `ayG` step**, an illustrative target outer-wheel steer angle is
   set (**ASSUMED-STEER-1**: `25 * |ayG| / max(|ayG|)` degrees - the SAME
   proportional placeholder law the pre-2026-09-22 version of this function
   already used, just now actually achieved instead of only reported; no
   real steering-ratio/rack-and-pinion spec exists for this car). Which side
   is desired-outer reuses this project's already-established
   `runRollSweep.m` sign convention (`ayG>0` => right side outer) - not a
   new assumption.
3. **Invert the lookup**: restrict it to whichever rack-sign half currently
   makes the desired side the outer one, sort by achieved outer angle, and
   `interp1` for the rack displacement that would achieve the target.
4. **Two-stage solve at the actual `(thetaFront, rackDispFront)`
   condition.** A first attempt seeded the front-corner solve straight from
   the PREVIOUS `ayG` step's converged angles (this project's usual
   continuation pattern) - and broke, caught by
   `tests/test_carDynamics.m`'s existing `ayG=0` ride-height regression
   test: consecutive steps now change BOTH `thetaFront` (bump) AND
   `rackDispFront` (steer) at once, and the two together can carry a
   continuation guess outside `solveCornerPose`'s tighter (+-20 deg)
   continuation scan window, missing the root. Fixed by decoupling the two
   effects into two solves: **Stage A** finds a good steer-ONLY seed at
   `thetaL=0` for the exact target `rackDispFront`, itself seeded from the
   CLOSEST point already solved in the rack lookup (grid spacing ~1mm, well
   inside the tight-scan window); **Stage B** then adds `thetaFront` via the
   ordinary bump-only continuation this project already relies on
   everywhere else. The rear axle is untouched (its toe link is
   fixed-length, not rack-actuated - `config/rearHardpoints.m`) and keeps
   the original single-stage continuation, which was never the problem.

`csweep.steerDeg`/`steerOuterDeg`/`steerInnerDeg` are now genuinely SOLVED
quantities (the actual achieved toe angle from the real pose), not
reference-only numbers, and `csweep.rackFrontMm` reports the rack
displacement used. `main/runCarDynamicsAnalysis.m` and
`viz/CarDynamicsExplorerApp.m` were updated to say so, and the 3-D
assembly figure now genuinely shows the front wheels turned as well as
rolled (verified visually and numerically: at the sweep's `a_y=+-1.5g`
ends, rack = ∓27.3mm, outer wheel steer = 32.65 deg, symmetric; at
`a_y=0`, both are exactly 0). `tests/test_steeringDOF.m` (6 tests) checks
the zero-input case, the Ackermann outer->=inner invariant, monotonicity
with `|ayG|`, and that all pre-existing output fields are unchanged in
shape (a backward-compatibility regression check, since neither calling
script's function signature changed).

### 10.2 Connector to the separate FSAE_LTS lap-time simulator (not a duplicate)

Before building anything, `claude/FSAE_LTS_status.md` (the separate
project's own status doc) was read in full to check for overlap. Finding:
LTS already has its own tire model, GGV envelope, differential model,
racing-line optimizer, and full quasi-steady-state lap-time solver - none
of that is rebuilt here. What LTS's own roadmap explicitly names as
not-yet-started, and explicitly names THIS project as the source for, is a
real front/rear roll-stiffness split (`LLTD_front`) - LTS ships a helper
(`sim/roll_stiffness_from_springs.m`) that computes it from real motion
ratio + spring data, but has been sitting unused because "the actual
per-corner spring selection and motion ratio aren't known yet" (LTS's own
words, from its 2026-09-22 session notes).

`metrics/exportVehicleDynamicsForLTS.m` is the connector: at ride height,
it computes motion ratio, wheel rate, and roll stiffness front/rear via
this project's own already-validated pipeline (`computeMotionRatios.m` ->
`computeWheelRate.m` -> `computeRollStiffness.m` - the exact same call
sequence `main/runDesignAnalysis.m` Section 1 already uses, cross-checked
byte-for-byte equal in `tests/test_ltsExport.m`), and packages the result
as `pkg.LLTD_front` (a 0-1 fraction, matching LTS's own field name/units)
plus the full camber-vs-travel and toe-vs-travel curves for both axles
(for LTS's own not-yet-built "camber-loss coupling" roadmap item, so real
data is ready the day that gets built there, instead of starting from
nothing). An optional `outCsvPath` argument writes two CSV files ready to
hand off directly. On the shipped (partly-placeholder) hardpoints this
currently computes `LLTD_front = 0.4713`, close to but not equal to the
static front weight fraction (0.46) - expected, since roll stiffness also
depends on motion ratio and track width, not weight distribution alone.
`main/runDesignAnalysis.m`'s new Section 7 calls this and prints the
comparison against LTS's current 0.50 placeholder.

### 10.3 Real damper dyno data: a ready-to-receive loader (no real data exists yet)

`metrics/computeDamperForce.m`'s bilinear model (§9.3) exists only because
no digitized real dyno data exists - a printed PDF chart, not a data file.
The team does not currently know how to obtain Ohlins' own raw dyno
export, so `metrics/loadDamperDynoCurve.m` was built as a ready-to-receive
scaffold rather than left unbuilt: given a CSV path with columns
`velocity_mmps` (>=0), `force_compression_N`, `force_rebound_N` (one row
per tested speed, however many the real sweep has - no assumed knee
velocity or fixed point count, unlike the bilinear approximation it would
replace), it builds a linear-interpolation force function and returns it,
or a clear failure reason if the file is missing, malformed, or has a
negative/duplicate velocity. `config/vehicleParams.m` gained
`vp.damperDynoDataPath` (empty by default - mirrors the exact same
`ep.dyno_restricted_csv_path` pattern the separate FSAE_LTS project already
uses for the identical "real data doesn't exist yet" problem, for a real
AS-RESTRICTED engine dyno curve). `computeDamperForce.m` checks this path
first and, if it loads successfully, uses the real interpolated curve
directly instead of the bilinear approximation - falling back to the
bilinear model (with a warning, never a hard error) if the path is set but
unusable, and behaving byte-identically to before when the path is empty
(verified: `tests/test_loadDamperDynoCurve.m`'s 8 tests include an explicit
regression check reproducing the exact §9.3 calibration-anchor value with
the path unset, plus a synthetic-CSV check proving the override path is
live and numerically correct when a file IS supplied).

### 10.4 Wiring the compliance stub: an assumed-tire-force scaffold (no real tire/bushing data exists yet)

`core/complianceStub.m` has always had real linear compliance math
(`toeDeg = toePerFy*Fy + toePerMz*Mz`, `camberDeg = camberPerFy*Fy`) but was
never fed a force number, because nothing in this project computes a
lateral tyre force at all (every existing metric is pure geometry or
vertical load - §4). Two things were needed to close that gap, and neither
has real data behind it yet, so both are built as explicitly-tagged
assumptions rather than left unbuilt:

- `metrics/estimateCornerLateralForce.m` (**ASSUMED-TIRE-1**): `Fy =
  vp.tireMuyAssumed * wheelLoadN`, a single assumed peak lateral friction
  coefficient (1.4, a representative order-of-magnitude value for an FSAE
  slick) applied directly to vertical load - NOT a real load-sensitive
  Pacejka curve (real tyre mu drops as load increases; this ignores that,
  so it systematically overestimates the heavily-loaded outer wheel's Fy).
  This is exactly the same class of placeholder the separate FSAE_LTS
  project already documents for its own tire model (real FSAE TTC data is
  NDA'd/de-identified) - not a gap unique to this project.
- `main/runDesignAnalysis.m`'s new **Section 1b** feeds Section 1's
  already-computed outer-wheel loads through
  `estimateCornerLateralForce.m` and then `complianceStub.m`, using
  `hp.compliance.*` from `config/frontHardpoints.m`/`rearHardpoints.m` (all
  zero PLACEHOLDER, unchanged this round - no bushing rig-test/FEA data
  exists). Because the coefficients are exactly zero, the printed
  correction reads exactly 0.0000 deg - a true no-op verified by
  `tests/test_complianceWiring.m` (4 tests: the estimate scales correctly
  with the assumed mu, the shipped zero coefficients produce an EXACT
  zero delta, and synthetic nonzero test-only coefficients produce a
  correctly-signed nonzero delta, proving the wiring itself works and
  isn't just coincidentally quiet). This is deliberately visible rather
  than hidden behind an off-by-default flag, specifically so the machinery
  is exercised and tested now - fill in `hp.compliance.*` from real rig or
  FEA data whenever it exists, and this section starts reporting live
  numbers with no other code change required.

All four additions: 64/64 tests passing (was 42/42; +6 steering, +4 LTS
export, +8 damper dyno loader, +4 compliance wiring), both main scripts
(`runDesignAnalysis.m`, `runCarDynamicsAnalysis.m`) re-verified end-to-end,
and the 4-wheel assembly figure re-generated showing the front wheels
genuinely turned under lateral-g, not just rolled.

---

## 11. Round 8 (2026-09-23): chassis-design tooling - rules gate, candidate comparison, SIS keep-out screen, and the envelope visualizer

The user's stated goal shifted this round: use this project as a tool for
designing the NEW chassis, not just analysing an existing one. That
reframing changes what matters most - comparing candidate wheelbase/
track/CG layouts against hard constraints matters more than any single
number, and a suspension/chassis layout collision needs to be caught
before the two sub-teams lock their designs independently. Four pieces
were built, in order of relevance/ease, plus a mid-round addition
(the Narrco steering rack).

### 11.1 The rules gate: `metrics/checkRulesGate.m`

`metrics/checkFSAERulesCompliance.m` (Round 5) already reports an
itemized PASS/FAIL per rule, but nothing turned that into a single hard
gate a candidate could be screened against. `checkRulesGate.m` wraps it:
excludes the one informational-only row (the linkage ground-strike check,
which has no rule to gate on), and returns `allPass` plus a list of
human-readable `failReasons` for anything that failed. Pure wrapping, no
new physics - verified (`tests/test_rulesGate.m`, 3 tests) to agree
exactly with the underlying report, including a synthetic case where an
artificially-shortened wheelbase correctly fails V.1.2.

### 11.2 Chassis candidate comparison: `core/translateHardpointsRigid.m`, `config/makeChassisCandidate.m`, `main/compareChassisCandidates.m`

The key insight that makes this tractable: every metric this project
computes (camber gain, bump steer, roll-centre height, motion ratio, ...)
depends only on a corner's hardpoints RELATIVE to each other, never on
their absolute position in the vehicle frame. So rigidly translating an
entire corner (`core/translateHardpointsRigid.m` - shifts every POINT
field by a fixed offset, leaves direction/scalar fields untouched) changes
WHERE it sits (its X position -> wheelbase, its Y position -> track)
without changing anything about how it behaves kinematically. This is
EXACT, not an approximation - verified
(`tests/test_chassisCandidate.m::testTranslationIsKinematicallyInvisible`)
by solving the same corner pose before and after an arbitrary (37,-12,5)mm
translation and confirming camber/toe/travel come out numerically
identical (`AbsTol 1e-8`).

`config/makeChassisCandidate.m` uses this to build one candidate from a
baseline plus deltas (`wheelbaseDeltaMm`, `trackFrontDeltaMm`,
`trackRearDeltaMm`, `cgHeightDeltaMm`, `totalMassDeltaKg`, `label`) - the
rear corner shifts in X for a wheelbase change, front/rear corners shift
by HALF the stated delta in Y for a track change (mirrored automatically
to the full stated change), and `vp.wheelbase`/`trackFront`/`trackRear`/
`cgHeight`/`totalMass` are updated to match, so the hardpoints and the
vehicle-level parameters never drift out of sync (**ASSUMED-CHASSIS-4**:
the MODELLING assumption here, not a numerical one, is "same suspension
hardware, relocated with the chassis, not redesigned for the new
position" - a reasonable first-order way to compare trade-offs early, not
a substitute for re-deriving pickup points once a real chassis rail
position is chosen).

`main/compareChassisCandidates.m` runs the SAME pipeline
`main/runDesignAnalysis.m` already uses (corner sweeps, paired roll
sweep, roll stiffness, steer×bump grid, packaging, shock stroke, the new
rules gate and SIS keep-out screen below) once per candidate and prints a
side-by-side table. Nothing here is a new computation - it is the
existing pipeline, run N times, lined up for comparison. Verified
(`tests/test_compareChassisCandidates.m`, 2 tests) with a 2-candidate
comparison (confirms both rows populate correctly and the wheelbase
delta propagates) and a deliberately-illegal candidate (confirms it
fails the rules gate with the correct V.1.2 reason).

### 11.3 The Side Impact Structure keep-out screen: `metrics/computeChassisPackaging.m`

A genuinely NEW check, not a Round-5-style wrapper: does any FIXED
(chassis-side) suspension hardpoint - upper/lower wishbone inboard pivot,
tie-rod inner, bellcrank pivot, damper chassis mount - sit inside the
zone FSAE Rules 2027 V1.0 reserves for the Side Impact Structure? Read
directly from the rulebook (Google Drive, FSAE_Rules_2027_V1.pdf):

> **F.6.4.4** The Upper Side Impact Member must: (a) Connect the Main
> Hoop and the Front Hoop. (b) Have its top edge entirely in a zone that
> is parallel to the ground between 290 mm and 345 mm above the lowest
> point of the bottom of the Lower Side Impact Member.
>
> **F.7.5.1-3** (monocoque equivalent) uses the same 290-345mm band for
> the Side Impact Zone.

That HEIGHT band (290-345mm) is therefore a REAL rule number, used
as-is. The zone's LONGITUDINAL extent (`vp.chassisFrontHoopX` to
`vp.chassisMainHoopX`) and LATERAL half-width (`vp.chassisSideHalfWidth`)
are PLACEHOLDER (**ASSUMED-CHASSIS-1/2/3**) because no chassis CAD exists
yet for this new chassis - exactly what this tool is being used to help
design. This is explicitly NOT a rules-compliance check (it can't be,
without knowing where the tubes actually go, unlike the V.1.2/V.1.3.2/
V.3.1.1 checks the rules gate covers) - it is an early-warning
collision screen. On the shipped placeholder hardpoints it finds a REAL
issue worth knowing about: the front tie-rod inner point sits **2.7mm
inside** the placeholder zone (worst case across all 10 checked points).
Verified (`tests/test_chassisPackaging.m`, 5 tests) including the sign
convention (negative clearance = inside) and that `worstClearanceMm`/
`anyInsideZone` correctly summarize the per-point results.

### 11.4 The envelope visualizer: `viz/drawChassisEnvelope.m`

A signed clearance number ("-2.7mm") is easy to misjudge at a glance -
is that a rounding-level nitpick or a real collision, and which direction
would fix it? `drawChassisEnvelope.m` draws the exact same zone
`computeChassisPackaging.m` tests against (same 290-345mm band, same
`vp.chassisFrontHoopX/MainHoopX/SideHalfWidth`) as a translucent box with
dashed wireframe edges, in the SAME 3-D scene as the suspension linkage -
so a viewer can see whether a point pokes through a wall, and which one,
which is far faster to reason about visually than from three signed
coordinates. Deliberately styled with `pal.warn` (never a real-component
colour) so it reads unmistakably as a placeholder ASSUMPTION overlaid on
real geometry, not measured chassis CAD.

Wired into `viz/plotAssembly3D.m` and `viz/plotCarAssembly3D.m` as a NEW
OPTIONAL trailing `vp` argument - every existing call site (both
interactive apps, both animation generators, `main/runSuspensionSweep.m`)
is completely unaffected by omitting it; only
`main/runCarDynamicsAnalysis.m` was updated to pass `vp` through, so its
delivered `figures/CarAssembly_4Wheel_MaxLatG.png` now shows the zone by
default. Re-rendering that figure this round visually confirms the
finding from §11.3: the front-left corner's tie-rod/bellcrank cluster
sits right at the box's inboard face. Verified
(`tests/test_drawChassisEnvelope.m`, 3 tests) that the geometry draws
without error and that both plotting functions still work with `vp`
omitted (backward compatibility) and with it supplied.

### 11.5 The Narrco 15T steering rack (mid-round addition)

The team identified the actual steering rack part - a Narrco 15T
(15-tooth pinion) - with its physical travel/length still unconfirmed.
Added `vp.steeringRackModel = 'Narrco 15T'` (documentation only, feeds no
calculation) and `vp.steeringRackTravelMm` (an actual input) to
`config/vehicleParams.m`, and changed `core/runLateralGSweep.m`'s
rack-displacement lookup (**ASSUMED-STEER-2**) to read
`±vp.steeringRackTravelMm/2` instead of a hardcoded `±40mm` literal.
Numerically nothing changes today (80mm total is exactly what the old
hardcoded value already was) - what changes is that there is now one
clearly-named, documented place to update the moment the real travel is
measured or specced, instead of a magic number inside a solver file. The
15-tooth pinion count itself bears on the steering RATIO
(**ASSUMED-STEER-1**'s still-illustrative target-angle-vs-`ayG` law),
which would need the pitch diameter/full rack spec to actually wire in -
not yet available. Verified (`tests/test_steeringRackConfig.m`, 2 tests)
that the field exists with the expected value, and that two very
different configured travel values produce non-identical (i.e. genuinely
wired-in, not hardcoded) results.

**84/84 tests passing** (was 64/64; +3 `tests/test_rulesGate.m`, +5
`tests/test_chassisCandidate.m`, +5 `tests/test_chassisPackaging.m`, +2
`tests/test_compareChassisCandidates.m`, +2
`tests/test_steeringRackConfig.m`, +3 `tests/test_drawChassisEnvelope.m`).
`main/runDesignAnalysis.m`'s new Section 8 and `main/runCarDynamicsAnalysis.m`
both re-verified end-to-end on the device.

---

## 12. Glossary

**Bump / droop** — wheel travel upward (compressing the suspension) / downward (extending it) relative to the chassis.
**Camber** — the wheel's lean angle from vertical, viewed from the front. Negative camber = top of the tyre leaned inward.
**Caster** — the kingpin axis's tilt in the side view.
**KPI (kingpin inclination)** — the kingpin axis's tilt in the front view.
**Kingpin axis** — the line an upright effectively steers about; here, the line from the lower to the upper ball joint.
**Scrub radius** — front-view horizontal distance, at the ground, between the kingpin axis and the tyre contact patch.
**Mechanical trail** — the side-view (caster-driven) equivalent of scrub radius.
**Roll centre** — the point, in the front-view plane, about which the sprung mass effectively rolls; also the point through which the "geometric" share of lateral load transfer passes directly, without going through the springs.
**Roll axis** — the line connecting the front and rear roll centres.
**Motion ratio** — d(damper length)/d(wheel travel); its square, the *installation ratio*, converts spring rate to wheel rate.
**Wheel rate** — the effective spring rate felt at the tyre contact patch (spring rate × installation ratio).
**Ride frequency** — the undamped natural frequency of one corner treated as a single-DOF spring-mass system.
**Roll stiffness** — resisting torque per degree of chassis roll, from springs (via wheel rate and track) plus any anti-roll bar.
**Lateral load transfer** — the amount of static wheel load shifted from the inside to the outside wheel of an axle under lateral acceleration, split into geometric (via roll centre) and elastic (via roll stiffness) components.
**Ackermann** — the ideal relationship between inner and outer steer angles such that all four tyres' velocity vectors point through a common turn centre, extended along the rear axle line.
**Chassis roll angle** — the sprung mass's rotation about the roll axis under lateral acceleration; in this project's quasi-static model, one shared value for the whole (rigid) chassis, derived from `Ws * ayG * hPrime / KphiTotal` (`metrics/computeLoadTransfer.m`) and used to drive both axles' wheel travel in `core/runLateralGSweep.m`.
**Over-articulation** — a sweep step whose loop-closure equation has no physically-reachable solution (e.g. a rigid link is being asked to span a distance longer than itself); flagged, never silently guessed at.
**Continuation** — seeding a root search from the previous (nearby, already-converged) solution, to stay on the same physical branch across a sweep instead of jumping to a spurious alternate root.

---

*This document and the code it describes were built and verified together in a live MATLAB session on the project's own hardpoint data - every formula above corresponds to a real function in the repository, and every numerical example (the roll sign-convention check, the annulus packaging-model bug fix, the whole-car lateral-g convergence check in §7.3, the three-pass code review in §8, the damper-force model's anchor-point reproduction in §9.3, the steering-rack DOF's symmetric ±27.3mm/32.65deg result at the sweep's ±1.5g ends in §10.1, and the SIS keep-out screen's real -2.7mm finding on the shipped placeholder hardpoints in §11.3, visually confirmed in the re-rendered `figures/CarAssembly_4Wheel_MaxLatG.png`) was actually run, not hypothetical.*
