# MRSolve vehicle-model features, 8 Nov 2026: design and theory

There are four features: a clutch-pack LSD, ignition-cut traction and launch control, tyre uncertainty expressed in physical terms (with tyre pressure as a setup variable), and a random road input. Each section covers the theory with citations, the model equations, where the code plugs in, the parameters and where every range comes from, and the approximations. Staging tree: `/home/claude/work/features/` mirrors the repo. Every changed repo file has a `.diff` next to it in `patches/`.

Sources: Guiggiani, *The Science of Vehicle Dynamics* (2014) [G]; Genta, *Motor Vehicle Dynamics* (1997) [Ge]; Heißing & Ersoy, *Chassis Handbook* (2011) [H]; Smith, *Tune to Win* [S]; FS Rules 2027 v1.0 [FS]; Gadola et al. 2021, *Engineering Letters* 29(3) [Ga] (read through `ref/research_aero_novel.md` and the PDF).

The maths was prototyped in Python (`proto/`). The MATLAB code was then run under GNU Octave 8.4 with compatibility shims (`table`, `round(x,n)`, `'omitnan'`, `coder.target` and similar). MATLAB, MATLAB Coder and the MEX build were not available. VERIFY.md lists what still has to run in MATLAB.

---

## 1. Clutch-pack (Salisbury / ramp) limited-slip differential

### 1.1 Theory
* **Every differential** follows the Willis equation, a torque balance and a power balance [G §3.11.4, eq 3.127–3.130]. Its internal efficiency is η_h, and TBR = 1/η_h [G eq 3.132–3.133]. On power the **slower** shaft receives the higher torque. Off power the faster shaft is braked harder [G eq 3.134–3.136]. A diff with clutches stays fully **locked** while |M_l − M_r| is below a threshold. While locked, the two longitudinal forces can even point in opposite directions [G §3.11.4, Fig 3.24]. An LSD therefore adds the yaw moment ΔX₂·t₂ [G §7.1 eq 7.1] and gives longitudinal slips at constant speed [G eq 7.2].
* **Yaw moment of a self-locking diff** [H §3.2.2.2]: in a turn it moves torque from the faster outside wheel to the inside wheel. That gives a yaw moment that opposes the turn, which is stabilising but costs agility. The locking value is the torque difference divided by the input torque.
* **Open versus locking** [Ge §4.2.3, eq 4.29–4.31]: with an open diff the axle can push at most twice what the lighter-loaded wheel can carry. A locking diff removes that limit.
* **Racing practice** [S ch 13 pp 149–151]: the ideal diff is open on a trailing throttle, so the rear wheels can differentiate at corner entry. It should lock progressively as power comes on. Clutch-pack lockers "lock very smoothly" and their percentage of lock "can be adjusted by shimming the clutch stack". A spool causes corner-entry understeer and drives the inside wheel. The rule "never apply power with understeer lock" holds for any strong locking.
* **Clutch-pack locking law** [Ga eq 26–28]. Four pins on ramps of angle σ give a tangential force N_T = C_m/(8 r_ramp) and an axial force N_A = N_T cot σ. Each pack therefore sees F_A = ½(C_m/r_ramp) cot σ, and the two packs give
  ΔC_max = C_m · n μ_C (r_eff/r_ramp) cot σ, where r_eff = ⅔(R_o³ − r_i³)/(R_o² − r_i²).
  The extended form [Ga eq 39] replaces cot σ with (cos σ − μ_R sin σ)/(sin σ + μ_R cos σ) and adds secondary locking k ≈ 0.08–0.22. The output torques are (C_m ± ΔC)/2, with the larger share to the slower shaft on power [Ga eq 29–32]. Then TB = (1+S)/(1−S) and TB% = S [Ga eq 33–36].
* **My cross-check of [Ga]**: their reported TB 2.45 on power at 45° and TB 6.34 off power at 30° are both reproduced by one lumped gain G = n μ_D r_eff/r_ramp = 0.42 (0.42 cot 30° = 0.727 gives TB 6.33). This fixes the default gain. The paper's text says "60° on power", but its Fig 12 caption and these numbers say 45°/30°.

### 1.2 Model (`powertrain/driveline/lsdParams.m`, `lsdLockingTorque.m`, `lsdFromDriveline.m`)
```
S(σ)    = G (cos σ − μ_R sin σ)/(sin σ + μ_R cos σ) + k_sec          (dynamic: G with μ_D)
S_s(σ)  = the same with G·μ_S/μ_D                                      (static, breakaway)
ΔT_max  = T_pre + S(σ_drive)·max(T_in,0) + S(σ_coast)·max(−T_in,0)    ('additive', the default)
          max(T_pre, S·|T_in|)                                         ('max', Gadola's description)
T_pre,static = preload_Nm (the MEASURED breakaway torque);  T_pre,dyn = preload·μ_D/μ_S
```
Every `diff_type` maps onto this one law. `open` gives S = 0. `locked` is a spool, a finite 1e7 N m cap so the MEX build never sees Inf. `lsd` (the legacy TBR) gives S = (TBR−1)/(TBR+1) in both directions, which is exactly the magnitude the old tanh law used (`lockFrac`). `clutchpack` uses the ramps, the preload and the friction.

### 1.3 7-DOF (`transientDerivs.m`, `transientBuildModel.m`)
The old law `Tlock = ½·lockFrac·|Tax|·tanh(dΩ/0.5)` was a stiff regularisation. Its slope makes the left/right difference mode λ ≈ 2·Tlock/(0.5·I_w) ≈ 5000 s⁻¹, so |λ·dt| ≈ 10 at dt = 2 ms, outside RK4's stability limit of 2.78. It was bounded only because tanh saturates, which means it chattered. The new law is a **stick/slip with an algebraic stick torque**:
```
T_c,stop = [ (T_ax/2 − Q₁)/I₁ − (T_ax/2 − Q₂)/I₂ + ΔΩ/h ] / (1/I₁ + 1/I₂),   Q_i = T_brake,i + F_x,i R
cap      = cap_dyn + (cap_static − cap_dyn)·max(0, 1 − |ΔΩ|/Ω_stick)
T_c      = clamp(T_c,stop, ±cap/2);   T_drive,1 = T_ax/2 − T_c,  T_drive,2 = T_ax/2 + T_c
```
When stuck, the residual speed difference decays as dΔΩ/dt = −ΔΩ/h, with h = 10 ms. That eigenvalue is −100 s⁻¹, so |λ·dt| = 0.2. When slipping, the torque is a constant Coulomb torque, which is not stiff. The engine-inertia coupling acts only on the common mode, so the difference mode is unchanged. Checked in Octave on the real model (`tests/powertrain/test_lsd.m`):
* open diff: equal shaft torques;
* spool: dΔΩ/dt = −ΔΩ/h exactly, and the lock holds through RK4 steps;
* slipping: |T₂ − T₁| equals the dynamic capacity, with the extra torque to the slower shaft.

The prototype `proto/lsd7dof.py` shows no chatter through stick-to-slip transitions with μ_S/μ_D = 1.5. A 10 m/s, 6° steer turn in the 7-DOF gave yaw rate 47.1 deg/s with the open diff, 45.2 with 35 N m preload, 41.9 with 150 N m and 34.7 with a spool. The inner-wheel force difference was 185 N, equal to the QSS formula F_pre + S·F_d = 102 + 83 N. The diff also outputs `out.TlsdTransfer`.

### 1.4 QSS / GGV (`lsdQssAxle.m`, `lsdSlipShape.m`, `solve_ax_limits.m`, `solve_ay_limit.m`)
A point-mass QSS has no wheel speeds, so the **diff state is solved at every (V, a_y, a_x)**:
* Each driven wheel sits on the tyre's own normalised slip curve g(κ/κ_peak), taken at F_z0 [G §2.10]. Each wheel's capacity x_i has already been reduced by the per-axle friction ellipse.
* Turn kinematics: at one wheel speed the inner wheel rolls t/R less, so κ_in = κ_out + t/R with R = V²/a_y.
* There are three admissible states:
  1. *Locked*: |F_in − F_out|·r ≤ ΔT_static.
  2. *Slipping to the inner wheel*: the inner wheel is slower, so κ_in < κ_out + t/R.
  3. *Slipping to the outer wheel*: the inner wheel spins up past that, and F_out − F_in = ΔT_dyn/r.
* F_cap is the best of the three states (a grid over the outer slip, plus bisection for state 3). The state at the demand F_d is the locked one if its lock torque fits, otherwise the slipping one in that direction.
* The diff yaw moment M_z = (F_out − F_in)·t/2 (positive into the turn) shifts the yaw-balanced lateral shares: F_yf = (m a_y b − M_z)/L and F_yr = (m a_y a + M_z)/L. In `solve_ay_limit`, each driven wheel's lateral capacity shrinks by its *own* longitudinal force.
* Exact limits: the open diff gives 2·min(x) [Ge eq 4.31] and equals the legacy QSS a_y. The TBR model gives min(lo+hi, lo(1+TBR)) as t/R → 0 (tested). The spool gives the locked state only, with the corner-radius penalty [S ch 13].
* Results, from Octave on carDefault:

| Diff | a_y at 8 m/s (g) | a_x at 12 m/s, 0.5 a_y (g) |
|---|---|---|
| open | 1.526 | 0.81 |
| clutch-pack, 35 N m | 1.497 | 0.98 |
| clutch-pack, 150 N m | 1.412 | 1.00 |
| spool | 1.073 | 1.05 |

  This is the mid-corner versus exit trade-off the optimiser must resolve. It matches [Ga]: "too much preload … turn-in and/or mid-corner understeer".
* `veh.driveline.qssDiffModel` = `'kinematic'` (the default for clutchpack) or `'capacity'` (legacy). Setting kinematic for open, locked or lsd puts them on the same footing. AWD with the kinematic model raises a loud error.

**Approximations:** one slip-curve shape at F_z0 for both wheels; no camber or combined slip inside the split (the ellipse already shrank x); quasi-steady (the 7-DOF has the inertia); no braking-phase coast locking, because the QSS braking model has the driver declutched.

### 1.5 Parameters and the search space (`lsdSearchSpace.m`)
| Parameter | Default | Range | Source |
|---|---|---|---|
| ramp, drive | 45° | 30–80° | [Ga]: 80° ≈ open, 30° heavy locking |
| ramp, coast | 60° | 30–80° | [Ga]; [S ch 13]: open on the overrun |
| preload (breakaway) | 35 N m | 0–170 N m | [Ga] GT3 range 80–400 N m at ~2800 N m diff input, scaled by MR001's ~935 N m (1st gear) = 27–135 N m; MEASURE it (designjudges §6.4) |
| μ_S / μ_D | 0.12 / 0.08 | – | [Ga], 6-face wet pack |
| G = nμ_D r_eff/r_ramp | 0.42 | – | calibrated to [Ga] TB 2.45 at 45°; replace with Drexler's plate stack and radii (geometry fields exist) |
| k_sec, μ_R | 0, 0 | 0.08–0.22 | [Ga eq 39] |
| TC slip target | 0.10 | 0.08–0.13 | see §2 |

Correction for the repo: `driveline_params_default.m` called the Drexler a "gear-type (cam/ramp)" diff. Drexler's LSD product page describes a plate diff with locking values set "separately for acceleration and deceleration" and an "adjustable spring preload". The Formula Student datasheet (DSD-100-100-00713, V3 adjustable) gives dimensions only, with no ramp set or preload. The ramp sets therefore have to be requested from Drexler.

---

## 2. Launch and traction control (ignition cut, MaxxECU-class)

### 2.1 Theory and rules
* μ(slip) rises to a peak and then falls. Beyond the peak, a wheel with too much torque (or too much brake) runs away, because less force means more spin [Ge §2.5, eq 2.13–2.14, Fig 2.16]. ABS cycles around the peak [Ge §4.7.2, Fig 4.33]. Traction control with *engine intervention* (MTCS) cuts engine torque so both wheels sit at their best traction. Brake-based TCS (BTCS) acts as an electronic LSD [H §3.3.7.3].
* Tyre force builds over a run-in length, which is first-order in distance [H eq 2.89–2.92; G eq 10.117–10.119]. At launch speed that lag (σ_x/V) is as long as the ECU latency.
* Launch clutch: the clutch slips until the engine and wheel speeds match, and its capacity is typically 10–20 % above the maximum engine torque [Ge §4.3]. The suite assumes the clutch transmits engine torque at the launch rpm.
* **FS 2027 rules check.** I searched the whole rulebook for traction, launch, slip, torque vectoring, ignition and ETC. **No rule restricts an engine-based traction or launch control on a CV.** The related rules are:
  * CV 1.6 (ETC, if used): TPS plausibility within 100 ms, two return springs, and a demonstration at inspection (CV 1.6.2);
  * T 11.8 (APPS, ETC only);
  * T 6.1.6: brake-by-wire is prohibited in manual mode, so brake-based TC is ruled out;
  * T 2.7.4: no traction agents;
  * CV 4: the shutdown circuit cuts ignition power, so TC must cut through the ECU and not the SDC;
  * D 5.2.3: the car is staged 0.30 m behind the start line, which `maneuverLaunch` models.

### 2.2 ECU model (`powertrain/control/ecuParams.m`, `ecuInit.m`, `ecuTractionControl.m`)
The ECU samples every T_s:
```
v_i filtered (τ_f);  slip = (max or mean of v_driven − v_ref)/max(v_ref, v_min)
f_TC = clamp(Kp·e + I, 0, f_max);  e = slip − κ*;  conditional-integration anti-windup
auto gains: ω_c = 0.5/τ_tot,  Kp = ω_c·I_eff·V'/(R·T_wheel),  Ki = Kp·ω_c/4
  τ_tot = T_s/2 + τ_ECU + 30/rpm + τ_f + n_lev·(30/rpm)/2
  (the plant is an integrator plus delay; phase margin ≈ 61°)
launch: f = max(f_TC, f_floor) while launching; f_floor 'auto' = 1 − F_traction·R/T_wheel,launch (the LC map)
quantise to 1/n_lev → FIFO delay (τ_ECU + one firing interval, 30/rpm for a 4-cylinder 4-stroke)
  → pattern average (first-order, τ = n_lev·30/rpm/2)
```
The engine takes ctrl(5) = max(shift cut, f). In `transientDerivs`, `Te·(1−cut)`, plus `cut·T_closed` when `cutKeepsFriction` is set (a cut cylinder still pumps and rubs). The default is off, the QSS convention.

Integration points are `maneuverSim`, `transientLapSim` and `maneuverLaunch.m` (the new 75 m D 5 event). With TC on, the driver's slip limiter is disabled (the driver trusts the ECU). The throttle feed-in ramp is kept. With LC on, a standing start is flat out.

### 2.3 Results (7-DOF, Octave, carDefault, 75 m)
| Case | 75 m time | Mean slip | Peak slip |
|---|---|---|---|
| existing driver limiter | 3.900 s | 0.058 | 0.15 |
| flat out, no TC | 3.912 s | 0.069 | 0.93 |
| TC + LC (auto floor) | 3.954 s | 0.059 | 0.42 |
| TC with an ideal ECU (no delay) | 3.907 s | 0.057 | 0.29 |
| TC + LC, κ* 0.13 | 3.940 s | – | – |
| TC + LC, slow ECU | 3.955 s | – | – |

TC halves the peak slip but does not beat the existing driver limiter. **Finding:** that limiter reads the model's true slip with zero delay, so it is effectively an ideal TC. It is optimistic for a human, and the TC-on versus TC-off comparison should be made against a delayed driver. Launch slip is set by the low-speed tyre lag (σ_x/V) plus the ECU latency. This is why the latency, filter and cut-level parameters exist, and why they must come from MaxxECU logs.

### 2.4 QSS hook (`tcQssUtil.m`, used by `tractionUtil.m`, model `'physics'`, the default with TC on)
```
Δκ_ex = ΔT_ex·(τ_tot + σ_x/V')·R/(I_eff·V'),   ΔT_ex = max(F_engine − F_traction, 0)·R   (overshoot before a cut lands)
Δκ_q  = ½·(T_w/n_lev)·τ_tot·R/(I_eff·V')   only while TC is cutting (ΔT_ex > 0)        (dither between cut levels)
u     = mean of g(κ/κ_peak) over [κ* − Δκ_q, κ* + Δκ_ex + Δκ_q]
```
* The ideal limit is u = g(κ*/κ_peak), which is 0.97 at κ* = 0.10 on the prior.
* carDefault gives u = 0.74–0.81 while the launch clutch slips (V < 12 m/s, first gear, small I_eff) and 0.97–0.98 above.
* A target below the tyre's peak can gain from overshoot; with the target at the peak, every delay costs force (tested).
* `model='constant'` keeps the old 0.97/0.85 constants.
* This is a first-order limit-cycle estimate. Calibrate it against `maneuverLaunch` (VERIFY B.6c).

### 2.5 Parameters
| Parameter | Default | Source |
|---|---|---|
| κ* | 0.10 | FS ~8 % reference (Biswas & Yadav 2021 via the research doc); the prior tyre peaks at 0.135; sweep 0.08–0.13 |
| cut levels | 8 | one pattern over 2 cycles × 4 firings (physics) |
| ECU period | 5 ms | PLACEHOLDER |
| ECU delay | 3 ms, plus one firing (30/rpm) | PLACEHOLDER, plus physics |
| wheel-speed filter | 10 ms | PLACEHOLDER (tooth count / averaging) |
| cutMax | 0.9 | PLACEHOLDER |
| slip signal | max | catches LSD inner-wheel spin |

The MaxxECU loop rate, latency and cut resolution are not public, so these must be read from the ECU configuration and logs.

---

## 3. Tyre uncertainty in physical terms (no TTC data for the Hoosier 20.0x7.5-13 R35B)

### 3.1 Why physical
MF coefficients "are not based on the actual physical properties of the tire, but are rather of an abstract nature" [H §2.2.2]. Sampling pKy1 or pEy1 directly mixes effects and produces implausible curves. So the box is sampled in physical quantities and the MF is **refitted per sample** in closed form, following the MF feature relations [G §2.10, eq 2.79–2.87]:
```
D = μ F_z0 (2.82, 2.86)
C = 2 − (2/π) asin(y_a/D) (2.83)
B = C_α/(C D) (2.84)
E = [tan(π/2C) − B x_m]/[atan(B x_m) − B x_m] (2.85)
K_yα(F_z) = pKy1 F_z0 sin(2 atan(F_z/(pKy2 F_z0))) (2.87)
```
**Admissibility** [G §2.10]: 1 < C < 2 and E < 1 (a true maximum), and E > −(1 + C²/2) (y″(0) < 0, so no convex start). Joint samples that fail are redrawn; a box edge that fails raises an error.

**Brush anchoring** [G §10.4–10.5, 10.8]: C_σ = C_α = C_κ (eq 10.68). Full sliding occurs at σ_s = 3μF_z/C_σ (eq 10.94), so the peak slips are sampled as ratios of that: α_pk = r_α·atan(3μF_z/C_α) and κ_pk = r_κ·3μ_xF_z/C_κ. The relaxation length is s_y = C_σ/w_y (eq 10.116; [H eq 2.91]). Camber is parameterised by stiffness and optimum lean. The vertical and horizontal camber shifts are scaled together so the sign of the QSS camber thrust is kept, and pDy3 = |pVy3|/(2μγ*).

### 3.2 Box (`tires/tirePhysicalBox.m`; every row carries its source)
| Quantity | Range | Where it comes from |
|---|---|---|
| μ_y(F_z0) | 1.275–1.62 | JUDGEMENT, team prior λ_μ [0.85 1.08] (asphalt vs belt, temperature, batch) |
| pDy2/pDy1 | −0.24 to −0.15 | prior; the bound keeps μF_z rising to 2500 N [G eq 2.86] |
| C_α(F_z0) | 18.6–31.1 kN/rad | JUDGEMENT ±25 % (slick ~0.43 N/N/deg; road radial 0.15/deg [Ge §2.6]) |
| C_α saturation load | ±30 % of 2200 N | JUDGEMENT [G eq 2.87 a₄; Ge Fig 2.32] |
| r_α = α_pk/α_slide | 0.62–1.0 | PHYSICS: ≤ 1 brush [G eq 10.94]; low end set by admissibility |
| sliding ratio y_a/D | 0.70–0.85 | JUDGEMENT (μ_k/μ_s, brush [G eq 10.85–10.87]); above 0.85 an early peak is inadmissible |
| C_γ/F_z | 1.2–4.6 /rad | low: Ge §2.6 bias-ply 0.021/deg (Hoosier FS slicks are bias-ply); high: team prior |
| optimum lean | 2.5–5° | JUDGEMENT (the prior pDy3 box) |
| σ_y | 0.13–0.42 m | PHYSICS: brush s_y = 4a [G eq 10.116, data 10.43], a from A = F_z/p at 12 psi; high: prior ×1.4; [H §3.9] passenger 0.2–0.7 m |
| C_κ/F_z | 18.8–31.3 | JUDGEMENT ±25 % |
| r_κ | 0.62–1.0 | PHYSICS (brush, as r_α); gives κ_pk ≈ 0.09–0.26 |
| ppy1 (C_α vs p) | −2 to +1 | PHYSICS BOUNDS: −2 tread-limited brush (C ∝ a²b [G eq 10.79], a ∝ 1/p); +1 carcass membrane; sign changes with load [H Fig 3-420] |
| ppy3 (μ vs p) | ±0.2 | PLACEHOLDER, no source; [S ch 2 p 20]: slicks need their design pressure. The first thing to test |
| pfz1 (k_t vs p) | 0–1 | PHYSICS BOUNDS: structural to pneumatic |
| pressure (setup, hot) | 69–97 kPa (10–14 psi), nominal 12 psi | prior basis; a PoliTo FS test at 0.7 bar; confirm Hoosier's R35B recommendation |

### 3.3 Pressure as a setup variable
The MF 6.1 pressure terms, with dpi = (p − p₀)/p₀ (Besselink, Schmeitz & Pacejka 2010; Pacejka 2012 §4.3.2), are added to `tireForces.m`:
* K_yα: pKy1(1 + ppy1·dpi) and pKy2(1 + ppy2·dpi);
* μ_y: ×(1 + ppy3·dpi + ppy4·dpi²);
* μ_x: ×(1 + ppx3·dpi + ppx4·dpi²);
* K_xκ: ×(1 + ppx1·dpi + ppx2·dpi²);
* k_t: ×(1 + pfz1·dpi) in `transientBuildModel`.

With ppy2 > 0 or ppy1 < 0 this reproduces [H Fig 3-420]: stiffer at low load at low pressure, and the reverse at high load. If the fields are absent, the model is MF 5.2 exactly (tested). Sweep `tyreRobustness(car, struct('mode','physical','pressure_kPa',p))` over p and pick the pressure with the best *worst case*.

### 3.4 Where it plugs in
`tireEnsemble(tp, struct('mode','physical','nLHS',n))` → `sweep/tyreRobustness` (opts.mode / box / factors / pressure_kPa) → the tornado and win-rate work unchanged. In Octave: 41 members (nominal, 2 × 14 one-at-a-time edges, 12 LHS samples); worst reproduction error of the sampled physical values 2.7e-6; all pass `tireModelChecks`. Note that the QSS sees μ, load sensitivity and camber only. C_α, α_pk and σ affect the 7-DOF and the stability gate.

---

## 4. Road input for the 7-DOF

### 4.1 PSD [H §2.4.3.3–2.4.3.5, eq 2.132–2.144; Ge §6.13.2, eq 6.140–6.141]
Φ_h(Ω) = Φ_h(Ω₀)(Ω/Ω₀)^−w with Ω₀ = 1 rad/m (L₀ = 6.28 m) and w = 2 (range 1.7–3.3 [H]; ISO n = 2 [Ge]). The variance is the band integral. Converting to time uses Φ(ω) = Φ(Ω)/V, ω = VΩ [H eq 2.143]. Band: n = 0.011–2.83 cycles/m (the ISO 8608 classification band; shorter waves are enveloped by the contact patch).

**Class choice (ASSUMPTION): Φ₀ = 1 cm³ = 1e-6 m³.** This equals:
* the German AUN target for *new* roads [H §2.4.3.5: target 1 cm³, warning 3, reconstruction 9]; and
* the ISO 8608 class A geometric mean: G_d(0.1 c/m) = 16e-6 m³, and Φ(1 rad/m) = G_d·2πn₀² = 1.0e-6.

FS courses run on race-circuit or airfield asphalt at least as smooth as a new road. The sweep range is 0.25–4 cm³. **Replace with logged data**: laser ride height, or damper pots plus wheel accelerometers, through an inverse quarter car.

### 4.2 Two tracks and wheelbase delay (`vd/road/roadProfilePSD.m`, `roadCoherence.m`)
Harmonic superposition through one FFT, periodic over 409.6 m (8192 × 0.05 m). The right track uses the same amplitudes with phase offset ±acos γ(Ω). Both tracks then carry the PSD **exactly**, and the co-spectrum ratio equals γ per frequency (tested). This replaces the correlated-plus-uncorrelated split used in the dual-track literature, which gave a +14 % right-track variance on one draw.

Coherence: the isotropic default (ISO 8608 assumption), derived from a 2-D spectrum ∝ k^−(w+1):
γ = 2^(1−ν)/Γ(ν)·z^ν·K_ν(z), with ν = w/2 and z = Ω·t (for w = 2, γ = z·K₁(z)).
Measured roads are often less coherent than this (VU 2021 dual-track paper), so `'exp'`, `'independent'` and `'identical'` are also available.

The wheelbase delay l/V [Ge §6.9] is automatic: the transient model looks the profile up at each wheel's ground position. Kerbs are cosine bumps on one or both tracks; the default is 25 mm × 1 m, the `kerbStrikeLoads.m` basis.

### 4.3 7-DOF hook (`transientDerivs.m`, 36-state only; a loud error otherwise)
The 7-DOF reads `car.transient.roadPSD`:
* ξ = along-road and η = lateral coordinate;
* z_r = w_l·z_L(ξ) + (1−w_l)·z_R(ξ), with w_l = clamp(½ + η/t);
* ż_r from the slope tables times the ground speed along the road.

These feed the existing tyre spring and damper. The tables are variable-length in the MEX (`transientCompile.m` declares them `[1 Inf]`). `out.zr` is logged.

### 4.4 Outputs
* `maneuverRoughRoad.m` → `roadHoldingMetrics.m`: RMS(F_z,dyn/F_z,stat) per corner [H §2.4.7.2, eq 2.202].
* `quarterCarRoadHolding.m`: analytic two-mass model [H §2.4.5.2; Ge §6.8.2], used as the cross-check and as a fast optimiser metric.
* `roadGripFactor.m`: E[F_peak(F_z′)]/F_peak(F̄_z) by Gauss–Hermite quadrature; the closed form for MF 5.2 is 1 + pDy2·σ²/(F_z0·F_peak). This is the degressive-tyre loss of [H §2.6.1]; the relaxation-lag part of that loss stays in the 7-DOF. It is a QSS/GGV hook as a per-axle grip multiplier.

### 4.5 Results (Octave, carDefault, 15 m/s, 150 m, class A)
| | FL | FR | RL | RR |
|---|---|---|---|---|
| RMS ratio, 36-state model | 0.176 | 0.167 | 0.110 | 0.106 |
| RMS ratio, analytic quarter car | 0.170 | 0.171 | 0.119 | 0.119 |
| grip factor | 0.995 | 0.996 | 0.997 | 0.998 |

The full model and the quarter cars agree within about 10 %. The quarter-car time-domain check (Python) agreed within 3 %. On smooth asphalt the load-sensitivity grip cost is small (≈ 0.3–0.5 %). Kerbs and wheel lift are where the road matters, and the 7-DOF carries those.

---

## 5. Integration patches outside the staged files (copy-paste)
* `tests/run_all_tests.m`: add `'powertrain', 'road'` to the default subset list.
* `car/carRegistry.m`, Powertrain group: add rows for `powertrain.driveline.lsd.rampDrive_deg` (30–80), `.rampCoast_deg` (30–80), `.preload_Nm` (0–170), `powertrain.control.slipTarget` (0.08–0.13) and `tires.pressure_kPa` (69–97), using lsdSearchSpace / tirePhysicalBox sources.
* `opt/designVariables.m`: `addReg('LSD drive ramp', 'setup', 'powertrain.driveline.lsd.rampDrive_deg', 'info', 'optimizeSetup', 'snap to Drexler ramp sets', 30, 80);` and the same for the coast ramp, preload and slip target.
* After VERIFY passes: set `dl.diff_type = 'clutchpack'` in `driveline_params_default.m`, run `transientCompile`, and rebuild the baseline (`tests/baseline/makeBaseline.m`).
