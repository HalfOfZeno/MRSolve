# FSAE Lap Time Simulation (LTS) — Theory, Math & Code Guide

**Audience:** any team member who wants to actually use this tool — from
"I just want a lap time" to "I want to change the tire model." No prior
lap-sim experience assumed. Every equation used in the code is derived
here, and every function is documented with what it does, why it exists,
and how it connects to the rest of the pipeline.

**Scope:** this document covers the MATLAB codebase at
`C:\Users\yoges\Documents\FSAE_LTS`. It does not repeat the FSAE Rules
2027 V1.0 in full — it cites the specific rule numbers that shaped a
design choice (course lengths, restrictor diameter, wheelbase minimums,
scoring formulas) so you can go read the actual rule text yourself when
it matters.

---

> **Retired code (16 Oct 2026).** The names below from the original FSAE_LTS tree
> that no part of FSAE_SimSuite calls any more were moved to
> `archive/superseded_2026-10-16/` (off the path, restorable): `main_FSAE_LTS` /
> `setup_paths` (now `examples/run_all_events.m` on `lapsim/runAllEvents.m`, and
> `setup.m`), `generate_procedural_track` + `track_gen_params_default` /
> `catmull_rom_closed` / `circular_movmean` (replaced by the rule-feature
> generator `track/generateRuleTrack.m`, §12), `plot_track` / `plot_telemetry` /
> `plot_gg_diagram` / `plot_balance` / `plot_ggv_surface` / `export_ggv_surface` /
> `plot_tornado` (replaced by the app tiles in `viz/app/`: `vizTrackMap`,
> `vizTelemetryStack`, `vizGGOnEnvelope`, `vizBalance`, `vizGGVSurface`,
> `vizTornado`), `speed_from_rpm` and `score_str` (unused). The text below keeps
> the old names where it describes the theory those functions implemented.

## Table of Contents

1. [What this tool is, in one page](#1-what-this-tool-is-in-one-page)
2. [Getting started](#2-getting-started)
3. [The five-step method, end to end](#3-the-five-step-method-end-to-end)
4. [Theory Part A — the vehicle model](#4-theory-part-a--the-vehicle-model)
5. [Theory Part B — the tire model](#5-theory-part-b--the-tire-model)
6. [Theory Part C — load transfer (why corners aren't symmetric)](#6-theory-part-c--load-transfer-why-corners-arent-symmetric)
7. [Theory Part D — the GGV envelope](#7-theory-part-d--the-ggv-envelope)
8. [Theory Part E — the powertrain](#8-theory-part-e--the-powertrain)
9. [Theory Part F — the differential](#9-theory-part-f--the-differential)
10. [Theory Part G — backward/forward integration](#10-theory-part-g--backwardforward-integration)
11. [Theory Part H — the racing-line optimizer](#11-theory-part-h--the-racing-line-optimizer)
12. [Theory Part I — track geometry (built, procedural, and real GPS)](#12-theory-part-i--track-geometry-built-procedural-and-real-gps)
13. [Theory Part J — sensitivity analysis](#13-theory-part-j--sensitivity-analysis)
14. [Theory Part K — Competition points scoring (D.9-D.13)](#14-theory-part-k--competition-points-scoring-d9-d13)
15. [Function-by-function reference](#15-function-by-function-reference)
16. [Common workflows / recipes](#16-common-workflows--recipes)
17. [FSAE rule citations used in this codebase](#17-fsae-rule-citations-used-in-this-codebase)
18. [Known simplifications and placeholders](#18-known-simplifications-and-placeholders)
19. [Troubleshooting](#19-troubleshooting)

---

## 1. What this tool is, in one page

This is a **quasi-steady-state (QSS) point-mass lap time simulator**,
built in the style of the widely-used open-source **OpenLAP/OpenTRACK**
tools, customized for an FSAE car powered by a Honda CBR600RR (2006)
engine.

"Point-mass" means the car is modeled as a single mass with no size —
all four tires' forces are summed into one net force and one net moment
balance at the car's center of gravity. There is no suspension travel,
no body roll angle, no yaw dynamics (the car doesn't have to physically
rotate to change direction — it's assumed to already be pointed the
right way). This sounds like a big simplification, and it is — but it
is *the* simplification that makes an entire lap survey computationally
cheap (a full lap in well under a second of MATLAB time) while still
capturing the thing that actually decides most of a lap time: how much
grip you have, and how you spend it.

"Quasi-steady-state" means the simulation never asks "what is the car
doing *right now*, given what it was doing a moment ago" (that's what a
transient/dynamic simulation does). Instead, at every point around the
track it asks a purely algebraic question: **"given the car's tires,
aero, and engine, what is the fastest speed physically possible at this
point, consistent with also being able to get up to speed from the
corner behind it and slow down in time for the corner ahead of it?"**
That question has a clean numerical answer via the *backward/forward
integration* algorithm in [Part G](#10-theory-part-g--backwardforward-integration),
and QSS is standard practice across essentially every lap-time tool used
in motorsport and FSAE specifically (this is exactly the method
OpenLAP/OpenTRACK use).

The tool answers, for a given vehicle setup and a given track: **how
fast can this car go around this track, and where exactly (which
corner, which straight) is the time actually being spent or lost?** It
does this for all five FSAE Dynamic Events (Acceleration D.9, Skidpad
D.10, Autocross D.11, Endurance D.12, Efficiency D.13), and it produces
not just a single lap-time number but full distance-based telemetry
(speed, gear, RPM, throttle/brake, individual tire loads, G-G diagram)
so you can see *why* the number is what it is.

On top of the core lap-time engine, five extra tools exist for actually
making engineering decisions with it:

- A **lateral load transfer / handling-balance model** — quantifies
  understeer/oversteer and lets you tune the front/rear roll-stiffness
  split (`LLTD_front`) against real lap time instead of guessing.
- A **minimum-curvature racing-line optimizer** — the gap between
  driving the geometric centerline and driving the ideal line is a
  genuinely useful "time left on the table from driving/line choice
  alone" number.
- A **differential model** (open / locked / limited-slip) — the diff
  only matters at corner exit (cornering *and* accelerating at once),
  and this quantifies exactly how much.
- A **sensitivity / tornado-chart tool** — reruns the whole simulation
  with each design parameter nudged up/down to rank which ones actually
  move lap time, so engineering time gets spent where it matters.
- A **real-GPS track importer** — turns an actual logged GPS trace (a
  team's own DAQ export, or a phone-logger track walk) into a
  simulate-able track, since no official archive of past FSAE course
  layouts exists (see [Part I](#12-theory-part-i--track-geometry-built-procedural-and-real-gps)
  for why).

None of this replaces on-track testing or a full multibody vehicle
model — it is a *fast, cheap, first-order* tool for exploring "what if"
questions about setup and track before committing shop time, tires, or
an actual test day to the answer.

---

## 2. Getting started

### 2.1 Folder layout

```
FSAE_LTS/
├── setup_paths.m              adds every subfolder below to the MATLAB path
├── main_FSAE_LTS.m            the numeric pipeline: build car, run all 5 events, save results
├── run_visualizer_demo.m      the visual pipeline: track maps + lap animations
├── demo_LLTD_sweep.m          how front/rear roll-stiffness split affects balance
├── demo_racing_line.m         centerline vs. optimized racing line
├── demo_differential.m        open vs. locked vs. LSD differential
├── demo_sensitivity.m         ranked tornado chart of 11 design parameters
├── demo_gps_import.m          import a real logged GPS trace as a track
├── vehicle/                   mass, geometry, brake bias -> build_vehicle()
├── tires/                     Pacejka tire model, 4-corner loads
├── aero/                      downforce & drag
├── engine/                    CBR600RR torque curve + restrictor model
├── driveline/                 gearbox, final drive, differential
├── track/                     track geometry: hand-built, procedural, GPS-imported, racing line
├── sim/                       the actual lap-time solver (GGV, backward/forward integration)
├── postprocess/                plotting and video animation
├── docs/                      this file
└── results/                   everything the demos/main script save (plots, videos, .mat files)
```

### 2.2 Running it

Every script assumes `setup_paths` has been run first (once per MATLAB
session — it just adds folders to the path so functions can find each
other):

```matlab
setup_paths
main_FSAE_LTS        % numeric results: lap times, telemetry plots, G-G diagram
```

or the visual pipeline:

```matlab
setup_paths
run_visualizer_demo  % track maps + lap animation videos, written to results/
```

or any of the feature demos (each is self-contained and calls
`setup_paths`-dependent functions, but does **not** call `setup_paths`
itself inside every demo file — run it once per session beforehand):

```matlab
setup_paths
demo_LLTD_sweep      % handling balance vs. front/rear roll stiffness
demo_racing_line     % centerline vs. optimized line
demo_differential    % open vs. locked vs. LSD
demo_sensitivity     % which design parameters actually matter
demo_gps_import      % simulate a lap on a real logged GPS trace
```

### 2.3 The mental model for changing anything

Every vehicle configuration is a **plain MATLAB struct**, assembled
fresh every time by `build_vehicle()`. There is no persistent "current
car" — you build one, simulate with it, and if you want a different
car you build another one. This is deliberate: it makes A/B comparisons
(this diff vs. that diff, this mass vs. that mass) trivially safe,
because there is no way for one run's changes to silently leak into the
next.

```matlab
veh_A = build_vehicle();                          % all defaults
veh_B = build_vehicle('mass_car', 210);            % one field overridden
veh_C = build_vehicle('LLTD_front', 0.55, 'wheelbase', 1.55);  % several
```

To make a *permanent* change to the baseline car (not just a one-off
comparison), edit the actual default files:
`vehicle/vehicle_params_default.m`, `tires/tire_params_default.m`,
`aero/aero_params_default.m`, `engine/engine_params_default.m`,
`driveline/driveline_params_default.m`. Every one of them is a plain
function returning a struct of named fields with a comment on each —
read the comment before changing the number, since several fields have
non-obvious units or sign conventions.

---

## 3. The five-step method, end to end

This is the exact sequence `sim/lap_sim.m` runs, and it is worth
understanding as a whole before diving into any one piece's math:

1. **Build the GGV envelope** (`sim/build_ggv.m`) — for a *fixed* car, at
   every speed from 0 up to some maximum, compute the largest lateral
   acceleration the tires can sustain, the largest forward acceleration
   the tires+engine can produce, and the largest braking deceleration
   the tires can produce. This is done **once per vehicle** and reused
   for every track/event — it is the single most expensive step, so
   never rebuild it inside a loop over tracks.
2. **Corner speed limits** (`sim/apex_speeds.m`) — at every point around
   the track, given that point's curvature, what is the fastest speed
   the tires alone (ignoring whether you could actually get up to that
   speed, or slow down from it) would allow?
3. **Backward integration** (`sim/backward_integration.m`) — starting
   from each corner's speed limit and working *backward* along the
   track, cap the speed by how fast you could have been going and still
   braked down to the point ahead. This produces the maximum speed
   profile achievable **assuming you brake as late and as hard as
   possible** everywhere.
4. **Forward integration** (`sim/forward_integration.m`) — starting from
   the braking-limited profile and working *forward*, cap the speed by
   how fast the engine/tires could have accelerated you up from the
   point behind. This produces the final, physically consistent speed
   trace: at every point, you are going as fast as you possibly can,
   given that you also have to be slow enough for the corner ahead and
   you couldn't have gotten here faster than the engine/tires allow.
5. **Envelope coupling** — steps 3 and 4 don't just use straight-line
   accel/brake numbers; every acceleration/deceleration is squeezed
   through the **friction ellipse** (`sim/combined_ax_limit.m`) against
   whatever lateral demand exists at that same point, since a tire
   spending grip turning has less left over for speeding up or slowing
   down. This coupling is applied *inside* steps 3 and 4, not as a
   separate step.

The result is a full speed trace `V(s)` around the whole track, from
which lap time, telemetry, and everything else falls out by
straightforward integration (`sim/lap_sim.m`'s second half).

---

## 4. Theory Part A — the vehicle model

`vehicle/build_vehicle.m` assembles one struct (conventionally called
`veh` everywhere in this codebase) that every other function receives.
It groups five things:

- **Mass & geometry** at the top level: `mass_car`, `mass_driver`,
  `mass_total` (= the sum, recomputed every build — see the gotcha in
  §19), `cg_height`, `weight_dist_front`, `wheelbase`, `track_front`,
  `track_rear`, `wheel_radius`, `drive_layout`, `brake_bias_front`,
  `LLTD_front`, `overall_width_m`.
- **`veh.tire`** — Pacejka coefficients (`tires/tire_params_default.m`).
- **`veh.aero`** — downforce/drag coefficients (`aero/aero_params_default.m`).
- **`veh.engine`** — CBR600RR + restrictor parameters
  (`engine/engine_params_default.m`).
- **`veh.driveline`** — gearbox, final drive, differential
  (`driveline/driveline_params_default.m`).

Two derived quantities are computed once at build time and then treated
as fixed for the life of that `veh` struct:

```
mass_total       = mass_car + mass_driver
Fz_front_static  = weight_dist_front * mass_total * g
Fz_rear_static   = (1 - weight_dist_front) * mass_total * g
```

**This is important and explained fully in §19**: because these are
computed *once*, mutating `veh.mass_car` or `veh.weight_dist_front` on
an already-built struct does **not** update `mass_total` or the static
axle loads — you must call `build_vehicle(...)` again with the override
to get a self-consistent vehicle.

`build_vehicle.m` also runs three rule-compliance sanity checks
(warnings, not hard errors, since a placeholder value mid-development
shouldn't halt the whole tool): minimum wheelbase 1.525 m (rule V.1.2),
minimum track-width ratio 75% (rule V.1.3.2), and maximum displacement
710 cc (rule IC.1.1.1.b).

The current defaults (`vehicle/vehicle_params_default.m`) are a mix of
values *derived* from the team's actual suspension hardpoints
(`equations.txt` — wheelbase 1.530 m, front track 1.060 m, rear track
1.000 m) and outright **placeholders** the team has not yet supplied
(mass, CG height, weight distribution, brake bias, `LLTD_front`) — see
§18 for the full placeholder list.

---

## 5. Theory Part B — the tire model

### 5.1 Why a tire's grip depends on how hard you push it

A tire does not simply have "a coefficient of friction" the way a
textbook block-on-ramp problem assumes. Real tires exhibit **load
sensitivity**: the peak friction coefficient (force / vertical load)
*decreases* as vertical load increases. Doubling the load on a tire
less than doubles the grip force it can produce. This single fact is
*why* load transfer matters for lap time at all — if grip scaled
perfectly linearly with load, shifting load from one tire to another in
a corner would be a wash (one tire gains exactly what the other loses).
Because it doesn't scale linearly, an axle (or a whole car) with load
transferred unevenly between its tires produces **less total grip**
than the same axle with the load kept even — which is exactly why a
stiffer front anti-roll bar can make a corner *slower*, not faster, past
some point, and why this whole codebase bothers modeling load transfer
at all.

### 5.2 The Pacejka "Magic Formula"

`tires/pacejka_fx.m` and `tires/pacejka_fy.m` implement the classic
Pacejka Magic Formula for longitudinal and lateral tire force
respectively:

```
F = D * sin( C * atan( B*x - E*(B*x - atan(B*x)) ) )
```

where `x` is slip (longitudinal slip ratio `kappa` in percent for
`pacejka_fx`, slip angle `alpha` in degrees for `pacejka_fy`), and:

- **D** (peak factor) = load-sensitive peak friction × vertical load,
  i.e. `D = mu(Fz) * Fz`, with load sensitivity modeled as a simple
  linear de-rating from a reference load `Fz0`:
  `mu(Fz) = mu0 * (1 - mu_sens * (Fz/Fz0 - 1))`, floored at 0.05 so it
  never goes non-physical at extreme load.
- **B** (stiffness factor) controls how quickly force rises with slip
  near zero slip.
- **C** (shape factor) controls the overall curve shape/peakiness.
- **E** (curvature factor) controls how the curve behaves past its
  peak (whether it flattens or keeps rising).

The actual coefficients in `tires/tire_params_default.m` are
**generic, representative values**, not the team's real tire — genuine
FSAE Tire Test Consortium (TTC) data is confidential/NDA'd and its axes
are required to be de-identified in any public work, so it legally
cannot be reproduced here. The action item for the team is to fit real
`mu0`/`B`/`C`/`E` coefficients once TTC or Hoosier-supplied data is
available.

### 5.3 Why the GGV builder only needs the *peak*, not the full curve

`tires/tire_peak_forces.m` is a shortcut used everywhere the GGV
envelope is built: since a point-mass QSS lap sim never actually
computes a slip angle or slip ratio (there's no suspension/tire dynamics
to produce one), all it needs is each tire's **peak** achievable force
at its current vertical load — the `D` term of the Magic Formula, on its
own:

```
mu_y(Fz) = max(muy0 * (1 - muy_sens*(Fz/Fz0 - 1)), 0.05)
mu_x(Fz) = max(mux0 * (1 - mux_sens*(Fz/Fz0 - 1)), 0.05)
Fy_peak  = mu_y(Fz) * Fz
Fx_peak  = mu_x(Fz) * Fz
```

This is exactly the load-sensitivity relationship from §5.2 with the
slip-shape machinery (B/C/E) stripped out, because a QSS solver only
ever asks "what's the most this tire can give me right now," never "how
much am I actually asking of it in slip terms."

### 5.4 Combining longitudinal and lateral — the friction ellipse

A tire's total grip is a **budget**, not two independent quantities —
grip spent turning is grip not available for accelerating or braking,
and vice versa. This codebase applies that coupling once, at the
vehicle/axle level (not per-tire), via the classic friction ellipse in
`sim/combined_ax_limit.m`:

```
(ax / ax_straight)^n + (ay / ay_max)^n = 1        [n = 2, classic ellipse]

=>  ax_avail = ax_straight * sqrt(1 - (ay_demand/ay_max)^2)
```

Given the straight-line-only longitudinal capability `ax_straight` and
the car's max lateral capability `ay_max` at this speed, this returns
how much longitudinal accel/brake is actually available *given* a
simultaneous lateral demand `ay_demand`. At `ay_demand = 0` (pure
straight line) the full `ax_straight` is available; as `ay_demand`
approaches `ay_max` (cornering at the absolute limit), essentially none
is left over for speeding up or slowing down.

### 5.5 Camber sensitivity (added 2026-09-23)

`tire_peak_forces.m` gained an optional third argument, `camber_deg`,
called with `veh.static_camber_front_deg` / `veh.static_camber_rear_deg`
(`vehicle_params_default.m`) everywhere it feeds a **lateral** limit
(`build_ggv.m`'s and `build_ggv_surface.m`'s lateral fixed-point loops):

```
muy_eff = muy * (1 + camber_stiffness_per_deg * abs(camber_deg))
```

`camber_stiffness_per_deg` (`tire_params_default.m`, 0.020 = 2%/deg
placeholder) is a generic camber-thrust coefficient, not fitted to this
team's TTC data any more than `muy0`/`muy_sens` are. Three deliberate
scoping decisions, all documented in `tire_peak_forces.m`'s docstring:

- **Lateral only.** Longitudinal (`Fx_peak`) capacity is left
  camber-insensitive — the secondary camber effect on `Fx` is much
  smaller and less consistently characterized than lateral camber
  thrust, so it's scoped out rather than guessed at.
- **`abs(camber_deg)`, sign not tracked.** A real static-negative-camber
  setup (both wheels cambered "into" the chassis) puts the
  outside/loaded tire at a favorable angle in *either* turn direction —
  exactly matched by this point-mass model's lack of any left/right
  distinction (`ay = V^2*|kappa|`). A uniform positive boost is the
  correct symmetric-vehicle simplification here, not an error.
- **Static only, no camber gain.** There is no suspension-kinematics
  model in this codebase to derive dynamic camber-under-roll/travel
  from — that lives in the separate **FSAE_Suspension_Sim** project.
  Building this term into the tire model is the explicit prerequisite
  for linking that project's camber-gain-vs-travel curves in here later
  (see the project status doc's overlap/integration assessment): once
  you have a camber-gain curve, feed it a per-node camber angle (from
  roll angle × gain) in place of the flat static value used today.

A quick sanity check on the default vehicle (front -1.5 deg, rear -1.0
deg): peak `ay_max` rises about 2% over the zero-camber case — a small
but real, physically-explainable effect, not noise.

---

## 6. Theory Part C — load transfer (why corners aren't symmetric)

`tires/four_corner_loads.m` is the single function responsible for
turning "the car is accelerating at `ax` and cornering at `ay`" into
four individual tire vertical loads — the input everything in §5 needs.

### 6.1 Start from static + aero loads

Before any transfer, each axle already carries some load from the car's
static weight distribution plus aerodynamic downforce (split
front/rear by `aero.CoP_front_frac`, the center-of-pressure fraction):

```
Fz_f0 = Fz_front_static + Fdown * CoP_front_frac
Fz_r0 = Fz_rear_static  + Fdown * (1 - CoP_front_frac)
```

### 6.2 Longitudinal transfer (front <-> rear)

Braking or accelerating produces an inertial force `m*ax` acting at the
CG, height `h` above the ground. That force, resisted by the
wheelbase `L` acting as a lever arm, creates a pitching moment that
unloads one axle and loads the other:

```
dFz_x = m * ax * h / L
Fz_f  = Fz_f0 - dFz_x        (braking, ax<0, LOADS the front — correct: nose dives)
Fz_r  = Fz_r0 + dFz_x        (accelerating, ax>0, LOADS the rear — correct: squat)
```

### 6.3 Lateral transfer (left <-> right, within each axle)

Cornering produces an inertial force `m*ay` at the same CG height `h`,
now resisted by *each axle's own track width* as the lever arm.
**Through 2026-09-22** this codebase treated the ENTIRE roll moment as
routed through `LLTD_front` — the fraction of total lateral load
transfer carried by the front axle, this codebase's stand-in for the
real-world combination of front/rear spring rates, anti-roll-bar
stiffness, *and* roll-centre heights:

```
dFz_y_front = LLTD_front       * m * |ay| * h / track_front   (old, single-term)
dFz_y_rear  = (1 - LLTD_front) * m * |ay| * h / track_rear
```

The outside tire of each axle (relative to the turn direction) gains
half its axle's `dFz_y`; the inside tire loses the same amount. All
four resulting loads are floored at zero (a tire cannot pull the car
down — hitting zero represents the inside wheel lifting off the
ground, which is physically real for a tall, stiff car and worth
noticing if the sensitivity tooling or a GGV run shows it happening
across a wide speed range).

### 6.3a Splitting the roll centre from the CG (added 2026-09-23)

Real lateral load transfer travels through **two physically distinct
paths**, and lumping them into one `LLTD_front`-controlled term (as
above) hides that distinction:

1. **Geometric transfer**, which runs straight through each axle's own
   *roll centre* — the instantaneous point, set purely by the
   suspension linkage's control-arm angles, about which the sprung
   mass appears to roll. This path exists even in an infinitely stiff
   (zero roll-angle) car, and its size is set entirely by kinematics —
   spring rate and ARB stiffness have **no effect on it whatsoever**.
2. **Elastic transfer**, which runs through actual body roll reacted
   by the springs and anti-roll bars — this is the part `LLTD_front`
   correctly represents, and the part a team can actually tune by
   changing spring rates or ARB stiffness.

The single-term model above is exactly equivalent to assuming both
roll centres sit **at ground level** (`h_RC = 0`), which routes 100% of
the transfer through the elastic term. That's a fine simplification
when you don't know your real roll-centre heights, but it silently
throws away a real, common FSAE effect: front and rear roll-centre
heights are usually different by design (front often lower than rear
on a double-wishbone car), and that difference shifts part of the
front/rear balance by a **fixed geometric amount that no amount of ARB
tuning can move** — something a chassis designer deciding "should I
stiffen the front ARB, or should I raise the front roll centre by
changing control-arm angle" genuinely needs to be able to see
separately.

`tires/four_corner_loads.m` now computes both terms explicitly, given
two new parameters `veh.roll_center_height_front_m` /
`veh.roll_center_height_rear_m` (`vehicle/vehicle_params_default.m`):

```
% Roll axis height at the CG's longitudinal station (linear interpolation
% between the front/rear roll-centre heights by weight distribution):
h_roll_axis_cg = h_RC_front + (h_RC_rear - h_RC_front)*(1 - weight_dist_front)

% Geometric term -- per axle, using THAT axle's own roll-centre height and
% its own current (post-longitudinal-transfer) load Fz_f/Fz_r:
dFz_y_front_geo = Fz_f * (|ay|/g) * h_RC_front / track_front
dFz_y_rear_geo  = Fz_r * (|ay|/g) * h_RC_rear  / track_rear

% Elastic term -- the roll moment now depends on the CG's height ABOVE
% THE ROLL AXIS, not above the ground, and is still split by LLTD_front:
dFz_y_front_elastic = LLTD_front       * m*|ay|*(h_cg - h_roll_axis_cg) / track_front
dFz_y_rear_elastic  = (1 - LLTD_front) * m*|ay|*(h_cg - h_roll_axis_cg) / track_rear

dFz_y_front = dFz_y_front_geo + dFz_y_front_elastic
dFz_y_rear  = dFz_y_rear_geo  + dFz_y_rear_elastic
```

**Why this was judged a net-positive change to actually make** (per the
project's own "explain why, and skip it if it's bad" standard): it is
byte-for-byte backward compatible. Both new parameters default to
`0.0 m` — not an arbitrary placeholder, but the *exact* value that
collapses `h_roll_axis_cg` to 0, zeroes both geometric terms, and
reduces the elastic terms to precisely the old single-term formula.
Every lap time and GGV number already recorded in this project (part 1
through part 5) is unchanged unless real roll-centre-height data is
supplied. Verified directly: with default (0,0) roll-centre heights,
Acceleration and Skidpad reproduce the part-5 numbers (3.890 s / 4.529
s) to three decimal places; with a representative distinct pair
(front 30 mm, rear 90 mm — a plausible double-wishbone FSAE spread),
the mid-speed balance indicator moved from -2.05% to -3.50% (more
oversteer tendency, from the rear axle's now-larger geometric share of
transfer -- sign and wording corrected 2026-09-24, see §7.3) and Skidpad moved from 4.529 s to 4.540 s — a small but real,
explainable effect, not noise.

**Where this is honestly still a simplification, not a complete fix:**
the elastic term above still uses *total* vehicle mass rather than
*sprung* mass only. In a fully rigorous treatment, unsprung mass (the
wheels, uprights, brakes, and part of the control arms/springs) doesn't
participate in body roll at all — its own lateral load transfer is
100% geometric, routed through the contact patch and kinematics
directly, with zero elastic component. Using total mass in the elastic
term therefore slightly *overstates* unsprung mass's contribution to
the roll-stiffness-reacted term. This codebase does not model a
sprung/unsprung mass split anywhere (see the known-simplifications
list, §18) — fixing this precisely would require adding that split as
its own, separate feature. The error this introduces is small and
bounded (FSAE unsprung mass is typically ~15-20% of total mass) and is
the *same* simplification the original single-term formula already
made — so the two-term split above is a strict improvement over the
old model in every case, never a regression, even though it isn't the
textbook-perfect final word. Get real front/rear roll-centre heights
from the separate `FSAE_Suspension_Sim` kinematics project (a standard
output of any double-wishbone kinematics solve) to put this to use.

### 6.4 Why `LLTD_front` is the single highest-value number in this whole model

Look again at §5.1: grip is sub-linear in load. If `LLTD_front` is set
so the front axle carries *more* lateral transfer than its static
weight share (`LLTD_front > weight_dist_front`), the front tires'
combined grip degrades faster (relatively) than the rear's as cornering
force increases — the front reaches its own limit first as speed rises,
which is the textbook definition of **understeer**. The reverse
(`LLTD_front < weight_dist_front`) produces **oversteer**. `LLTD_front
= weight_dist_front` exactly is the "neutral" balance point where
neither axle is proportionally more stressed than the other. This is
precisely the number `build_ggv.m`'s `balance_indicator` output tracks
(§7.3), and precisely what `demo_LLTD_sweep.m` sweeps to show both the
lap-time and the balance consequence of a stiffer/softer front ARB —
turning a spring/ARB choice into a simulated number instead of a guess
made on paper.

---

## 7. Theory Part D — the GGV envelope

`sim/build_ggv.m` is the single most important function in this
codebase — every other simulation function depends on its output. "GGV"
means the envelope is a function of speed (**V**) of the maximum
lateral acceleration (**G**, i.e. `ay_max`), forward acceleration, and
braking deceleration the car can achieve — literally the car's entire
performance envelope, condensed into one lookup table.

### 7.1 Why speed matters at all (it's all downforce)

For a car with no aerodynamic device, tire load would be constant with
speed and the whole GGV envelope would be flat (every acceleration
number the same at every speed). The entire reason `ay_max`, etc. are
*functions of V* is aerodynamic downforce:

```
Fdown(V) = 0.5 * rho * V^2 * CL * A      (aero/aero_forces.m)
Fdrag(V) = 0.5 * rho * V^2 * CD * A
```

More speed -> more downforce -> more vertical load on every tire ->
more available grip (even after accounting for load sensitivity
knocking some of that gain back down) -> higher `ay_max` and (up to a
point) higher `ax_accel_max`. This is why a well-sorted aero car is
*faster in fast corners* specifically, not just "faster everywhere."

### 7.2 The lateral limit: a fixed-point loop, and why it has to be one

At each speed `V`, `build_ggv.m` needs the maximum `ay` the four tires
can sustain together. The catch: how much load each tire carries
depends on `ay` itself (§6.3), and each tire's *peak grip* depends on
its load (§5.3) — so the answer depends on itself. The code solves this
by **fixed-point iteration**: start with a guess for `ay`, compute the
four corner loads that guess implies, compute each tire's peak lateral
force at that load, sum them and divide by mass to get a *new* `ay`
estimate, and repeat until it stops changing (20 iterations, converging
to `<1e-4` in practice within far fewer):

```
ay_0 = 1.0*g                                  (initial guess)
repeat:
    [Fz_FL,Fz_FR,Fz_RL,Fz_RR] = four_corner_loads(veh, 0, ay, Fdown)
    Fy_i = tire_peak_forces(Fz_i, tire)  for each corner
    ay_new = sum(Fy_i) / mass_total
    if |ay_new - ay| < 1e-4: stop
    ay = ay_new
```

(Longitudinal `ax` is held at 0 for this loop — pure cornering has no
forward/braking demand, so there's no longitudinal load transfer to
couple in here.)

### 7.3 The handling-balance diagnostic

At the `ay_max` this loop converges to, the code also records, at every
speed:

```
front_grip_share(V)   = (Fy_FL + Fy_FR) / (total lateral force)
front_weight_share(V) = Fz_f_aero / (Fz_f_aero + Fz_r_aero)     [ay=0 reference]
balance_indicator(V)  = front_weight_share(V) - front_grip_share(V)
```

In steady-state cornering, yaw-moment equilibrium fixes how much lateral
force each axle must carry: the front must supply `m·ay·b/L`, i.e. its
weight share. `front_grip_share` is the front's share of the grip
*capacity* (every tire at its own peak). `balance_indicator > 0` means
the front has *less* capacity than its required share, so the **front
axle saturates first — understeer tendency**; `< 0` means the rear
saturates first — oversteer tendency (see §6.4 for why LLTD moves it).

> **Sign fix, 2026-09-24 (solver code review, finding L1):** until this
> date the indicator was defined as `front_grip_share - front_weight_share`
> and still labelled "> 0 = understeer". That was backwards: a front axle
> with more than its required share of capacity has spare grip, so the
> *rear* runs out first. A bisection of the yaw-balanced limit confirmed
> every LLTD_front from 0.30 to 0.55 was rear-limited while the old number
> read positive. Every balance value recorded before this date (e.g. the
> "+1.8 % mild understeer" in older status notes) flips sign — the default
> car is mildly **oversteer**-limited. Note that `ay_max` itself still sums
> all four tire peaks without yaw-moment balance (finding L2, not yet
> fixed), so this indicator says *which* axle limits, not how much grip
> the imbalance costs. This is the number `postprocess/plot_balance.m` plots
and `demo_LLTD_sweep.m` sweeps.

### 7.4 The forward-acceleration limit: another fixed-point loop

Analogous to §7.2, but now for longitudinal grip under acceleration,
which brings in **longitudinal** load transfer (squat, §6.2) that
depends on the very `ax` being solved for:

```
ax_0 = 0
repeat:
    dFz = mass*ax*cg_height/wheelbase
    Fz_f = Fz_f_aero - dFz;  Fz_r = Fz_r_aero + dFz
    Fx_traction = (driven-axle traction limit from Fz_f or Fz_r, per drive_layout)
    Fx_avail = min(Fx_traction, Fx_engine(V))     [Fx_engine from wheel_force_at_speed.m]
    ax_new = (Fx_avail - Fdrag) / mass
    if |ax_new - ax| < 1e-4: stop
    ax = ax_new
```

Note that this GGV-level acceleration loop always assumes an *ideal*
differential (traction = `2 * Fx_axle_max`, i.e. both driven wheels
carry equal load because `ay=0` here) — the actual differential-aware
calculation used **during** a lap (where `ay` is *not* zero at corner
exit) lives in a separate function, `sim/accel_ax_limit.m` (§9.2),
precisely because this is where diff choice starts to matter and the
plain GGV table stops being enough.

### 7.5 The braking limit

Same fixed-point structure as §7.4, but braking always uses **all four
wheels** (FSAE cars have 4-wheel brakes with no differential to model),
so there is no drive-layout branch:

```
axb_0 = -0.1*g
repeat:
    dFz = mass*axb*cg_height/wheelbase        (axb<0 -> front GAINS load: nose dive)
    Fx_brake = 2*Fx_f_max(Fz_f/2) + 2*Fx_r_max(Fz_r/2)
    axb_new = -(Fx_brake + Fdrag)/mass         (drag ASSISTS braking, note the sign)
    if |axb_new - axb| < 1e-4: stop
    axb = axb_new
```

`sim/ggv_lookup.m` is the small helper every other function uses to
read back `ay_max(V)`, `ax_accel_max(V)`, `ax_brake_max(V)` at an
arbitrary speed via linear interpolation over the pre-built table.

### 7.6 The true simultaneous-load-transfer surface (wired in 2026-09-23)

§7.2-7.5 above describe the *ellipse-formula* GGV: `ay_max` solved
independently at `ax=0`, then `ax_accel_max`/`ax_brake_max` solved
independently at `ay=0`, combined at run time by `combined_ax_limit.m`'s
friction ellipse (§5.4). `sim/build_ggv_surface.m` instead re-solves the
SAME 4-corner fixed point with **`ax` and `ay` both nonzero at once**,
across a whole grid (`V` × `ay_frac`, default 21 `ay` samples per
speed) — capturing effects the ellipse *assumes away*, most importantly
that trail-braking or corner-exit throttle loads the front/rear-outside
tire specifically (a diagonal shift), changing exactly that tire's
load-sensitive mu, not some independently-computed axle average.

As of 2026-09-23, this is no longer an optional diagnostic:
`build_ggv.m`'s third argument `build_surface` defaults to `true`, which
builds this surface and attaches it as `ggv.surface`; `sim/accel_ax_limit.m`
and `sim/backward_integration.m` both check `isfield(ggv,'surface')` and,
when present, look it up via `sim/ggv_surface_lookup.m` (2-D interpolation
of the surface at an arbitrary `(V, ay)` query) **instead of** the
ellipse formula. The largest measured discrepancy this closed: at low-
to-mid speed this car is *engine*-limited in a straight line (engine
force < rear-tire capacity), and the ellipse formula incorrectly shrinks
that engine ceiling under lateral load via `sqrt(1-r^2)` as if it were a
tire-grip ceiling — engine torque doesn't care about lateral tire load.
The surface holds `ax_accel` flat at the engine limit until tire grip
actually becomes binding, so it predicts measurably more corner-exit
acceleration exactly where the car is power- rather than grip-limited
(see `demo_ggv_surface.m`'s printed discrepancy report for live numbers
on your own vehicle).

Building the surface costs roughly `numel(V_grid)*21` four-corner
fixed-point solves per `build_ggv` call — cheap for a single build but
expensive for tools that rebuild many times per run
(`sensitivity_sweep.m`, `demo_LLTD_sweep.m`), which pass
`build_surface=false` and accept the older, faster ellipse
approximation — a fine trade for a *comparative/ranking* tool, not for
reading off an absolute lap time. The differential model
(`driveline/differential_axle_force.m`) is applied inside the surface's
acceleration loop exactly as it is in `accel_ax_limit.m` (§9.3), so
choosing to build the surface does not change which differential model
you're getting, only how accurately the load-transfer physics around it
is solved.

### 7.7 Brake system hardware cap (added 2026-09-23)

Everything above caps braking by **tire grip** and a fixed mechanical
`brake_bias_front` proportioning ratio — nothing checked whether the
physical caliper/pad/rotor/master-cylinder chain could actually generate
enough clamp force to reach that tire-limited deceleration in the first
place. `sim/brake_torque_capacity.m` closes that gap using real Wilwood
GP200 caliper data (`vehicle/wilwood_gp200_caliper.m`) plus placeholder
pedal/line-pressure inputs (`vehicle_params_default.m`:
`brake_pedal_force_max_N`, `brake_pedal_ratio`, `brake_MC_bore_in`,
`brake_pad_mu`, `brake_rotor_diam_in`, `brake_rotor_eff_radius_frac`):

```
P_line              = (F_pedal_max * pedal_ratio) / MC_bore_area
F_clamp_per_caliper = P_line * piston_area_m2 * 2      (2 pads/caliper)
F_friction_per_cal  = F_clamp_per_caliper * pad_mu
T_axle              = 2 * (F_friction_per_cal * r_effective)   (both wheels)
F_axle_max_hw       = T_axle / wheel_radius
```

This is **speed- and `ay`-independent**, so it's computed once per
`build_ggv`/`build_ggv_surface` call and applied as an additional
`min(...)` alongside the existing tire-grip cap: `Fx_f_max_total =
min(2*Fx_f_max, F_axle_max_hw)` (and the same for rear), evaluated
*before* the fixed-bias split. New diagnostic fields
`ggv.brake_hw_limited_front`/`_rear` (and the `env.` equivalents on the
surface) flag, per speed (or per `V, ay_frac` grid point), whether the
brake **system** — not the tires — is actually the binding constraint.
On the default placeholder vehicle, `F_axle_max_hw ≈ 9.6 kN`, well above
what the tires can use at any speed in this envelope, so the hardware
cap doesn't currently bind anywhere — it becomes load-bearing the moment
either the tires get grippier (e.g. real TTC coefficients typically peak
higher than the generic placeholders in §5.2) or the placeholder brake
spec is tightened toward whatever hardware actually gets built.
Identical hardware is assumed front and rear (matching the Wilwood
GP200's own "one caliper part works front/rear/left/right" pitch) — a
team running different rotor sizes or pad compounds per axle should
extend this to two independent calls.

### 7.8 Aero ride-height/pitch sensitivity (added 2026-09-23)

`aero/aero_forces.m` gained an optional third argument `ax`
(longitudinal acceleration, signed), used to make `CL`/`CD` linearly
sensitive to pitch attitude:

```
CL_eff = CL * (1 + pitch_sensitivity_CL_per_g * ax/g)
CD_eff = CD * (1 + pitch_sensitivity_CD_per_g * ax/g)
```

This codebase has no suspension-travel state (no spring/damper model,
no ride-height variable), so rather than fabricate an intermediate
"ride height in mm" that could never be calibrated against anything
real, `ax` is used directly as the pitch-attitude proxy this solver
already computes everywhere (braking dive = nose-down, corner-exit
squat = nose-up). Both sensitivity coefficients
(`aero_params_default.m`'s `pitch_sensitivity_CL_per_g`/`_CD_per_g`)
default to **exactly 0** — unlike the nonzero-but-generic placeholders
used elsewhere in this codebase (tire coefficients, brake spec), ground-
effect sensitivity is genuinely car-specific in both sign and magnitude
(depends on undertray/diffuser/splitter design), so a fabricated default
number would just be injecting an unverifiable bias into every result.
Set them once you have real ride-height-sensitivity data (a CFD or
wind-tunnel ride-height sweep, converted through an assumed effective
pitch stiffness, or empirically calibrated against track data).

`build_ggv.m`'s and `build_ggv_surface.m`'s accel/braking fixed-point
loops now call `aero_forces(V, veh.aero, ax)` **inside** each iteration
(recomputing `Fdown`/`Fdrag` from the current trial `ax`), rather than
once per speed at `ax=0` — the natural place to add this, since those
loops already iterate `ax` to convergence for the longitudinal-load-
transfer term. With both coefficients at their 0 default this is
numerically identical to the pre-2026-09-23 behavior (verified — see the
project status doc's regression numbers), so it's a pure opt-in
extension with zero risk to existing results.

---

## 8. Theory Part E — the powertrain

### 8.1 The engine: CBR600RR, restricted

`engine/cbr600rr_torque_unrestricted.m` provides the stock (no
restrictor) torque curve. As of 2026-09-24 this is **real 2006 CBR600RR
stock dyno data** by default (`engine/cbr600rr_dyno.csv`, two columns
`[RPM, Torque_Nm]`, 2,800-14,400 rpm, 100 rpm steps — vector-extracted
from an Akrapovic SuperFlow chassis-dyno graph, 25 May 2006, stock
exhaust) rather than the hand-shaped placeholder curve used before this
date (still the fallback if that CSV is absent). The torque column is
already **crank** torque: the source divided measured rear-wheel power
by engine angular speed, then by the motorcycle's own 0.92 drivetrain
efficiency — so nothing downstream in this codebase divides by a
drivetrain efficiency a second time (the car's own
`driveline_efficiency`, applied once in `wheel_force_at_speed.m`, is a
separate, later multiplication — see §8.2). Query RPMs outside the
CSV's own range are clamped to the nearest end rather than
extrapolated, and both that clamp and `ep.redline_rpm` (15,500)
exceeding the CSV's max RPM (14,400) are warned once per MATLAB
session — the top ~1,100 rpm of the usable range is therefore a clamped
extrapolation, not measured data.

FSAE rule IC.2.4 mandates all engine airflow pass through a single,
fixed-geometry circular restrictor: **IC.2.4.1** (one restrictor, all
airflow through it), **IC.2.4.2.a** (NA induction sequence — throttle
body, then restrictor, then engine), **IC.2.4.3.a/.b** (max diameter
20.0 mm gasoline / 19.0 mm E85), **IC.2.4.5** (the restricting
cross-section must be fixed and non-movable — this model has always
assumed a single fixed-geometry throat, so nothing changes there).

**The model was rebuilt 2026-09-24.** The OLD model (`engine/restrictor_model.m`,
pre-2026-09-24, still available verbatim via `ep.legacy_restrictor_model
= true` for exact reproducibility of old results) computed a fixed
choked-flow ceiling

```
mdot_max = Cd_eff * A_throat * P0 * sqrt(gamma/(R*T0)) * (2/(gamma+1))^((gamma+1)/(2*(gamma-1)))
```

(`Cd_eff` default 0.62, a single lumped coefficient) against a flat
volumetric-efficiency demand `mdot_demand(RPM) = VE * rho_ambient *
V_displacement * (RPM/120)`, then applied
`T_restricted(RPM) = T_unrestricted(RPM) * min(1, mdot_max/mdot_demand(RPM))`
directly to the whole torque curve. This has two physical problems: (1)
it's a hard corner — zero de-rating at all below the choke point, then
a sudden slope change, when a real restrictor imposes *some* pressure
drop (and therefore some de-rating) at any nonzero airflow, not just
past a single threshold; and (2) it scales friction/pumping torque down
along with airflow, which is backwards — friction doesn't go away just
because the engine is being starved of air.

The **new default model** (`engine/restrictor_model.m`,
`engine/engine_friction_torque.m`, `engine/fit_restrictor_params.m`)
solves a genuine quasi-steady supply=demand equilibrium for the intake
manifold (plenum) pressure at every RPM, and only de-rates the
*indicated* torque, not friction:

```
T_ind_stock(RPM)       = T_unrestricted(RPM) + T_fric(RPM)                          [engine_friction_torque.m]
mdot_demand_stock(RPM) = ep.beta * P_ind_stock_kW(RPM) * (ep.isfc_kg_per_kWh/3600) * ep.afr    (at p_man = p0)
demand(RPM, p_man)     = mdot_demand_stock(RPM) * (p_man/p0)
```

`ep.beta` is the team's own intake+exhaust breathing relative to the
stock system the unrestricted curve was measured with (1.0 = "breathes
exactly like stock"); `ep.isfc_kg_per_kWh`/`ep.afr` convert the
unrestricted curve's own implied indicated power into an implied air
requirement, replacing the old flat `VE` assumption with a shape that
tracks the actual (real, dyno-measured) torque curve.

The restrictor is modeled as a converging-diverging venturi: isentropic
flow from ambient stagnation `(p0, T0)` accelerates through the throat,
and a diffuser downstream recovers a fraction `ep.eta_rec` of the
throat's dynamic head back into the manifold. The throat is always the
lowest-pressure point (that's where the flow accelerates), so the
**throat's** drop from `p0` is the **manifold's** drop scaled *up* by
`1/(1-eta_rec)` — most of that throat drop gets recovered back by the
time the flow reaches the manifold:

```
p_throat = p0 - (p0 - p_man) / (1 - eta_rec)
```

*(Caught and fixed during acceptance testing, 2026-09-24: an earlier
draft of this formula, `p_throat = p0 - (1-eta_rec)*(p0-p_man)`, had
the relationship inverted — it made the throat LESS restricted than
the manifold, which is impossible for a venturi, and caused the beta=1
sanity check below to fail by ~24% at low RPM instead of the expected
<2%. Fixed before this model was used for any of the numbers reported
below.)*

Given `p_throat/p0`, the standard isentropic-nozzle relation gives the
supply the restrictor can pass (`Cd = ep.restrictor_Cd`), capped once
the throat reaches Mach 1 (the classic **choked-flow ceiling**,
independent of anything further downstream):

```
pr_crit = (2/(gamma+1))^(gamma/(gamma-1))                                    (~0.5283, gamma=1.4)
if p_throat/p0 <= pr_crit:  supply = Cd*A*p0*sqrt(gamma/(R*T0))*(2/(gamma+1))^((gamma+1)/(2*(gamma-1)))     (choked, constant)
else:                       supply = Cd*A*p0/sqrt(R*T0) * sqrt(2*gamma/(gamma-1) * (pr^(2/gamma) - pr^((gamma+1)/gamma)))
```

`ep.pulse_factor` derates this *steady*-flow supply for the real
pulsating 4-cylinder intake (a small plenum uses less of its nominal
steady capacity than a large one). For each RPM, the equilibrium
manifold pressure `p_man` is the root of
`ep.pulse_factor*supply(p_man) - demand(RPM, p_man) = 0`, found via
`fzero` (with a closed-form fallback for the rare case where demand
exceeds supply even at a 0.2·p0 floor). Once resolved, the actual
delivered air flow feeds back into torque via the same ISFC/AFR
relation, and the extra pumping work of breathing against a
below-ambient manifold is subtracted separately from friction:

```
mdot_actual   = demand(RPM, p_man)                          (achieved air flow at equilibrium)
T_ind_actual  = (mdot_actual / (isfc/3600 * afr)) * 1000 / omega
T_pump_extra  = (p0 - p_man) * V_displacement / (4*pi)
T_restricted  = T_ind_actual - T_fric(RPM) - T_pump_extra
```

Above roughly 11,000 rpm on the default parameters, the throat itself
goes sonic (choked) even though the manifold pressure hasn't reached
the model's numerical floor; past that point `mdot_actual` saturates at
the constant `pulse_factor * mdot_choked` regardless of RPM — a real,
physically-expected plateau, not a bug (see the ratio-curve smoothness
discussion below). This is the torque curve used **everywhere**
downstream in the vehicle — never the unrestricted curve.

**Calibration**: `engine/fit_restrictor_params.m` fits `beta` (and,
optionally, `restrictor_Cd`/`pulse_factor`) against a measured
*restricted* dyno pull via a 1-D grid search (or `fminsearch` for
multi-field fits). Fit against `engine/cbr600rr_restricted_dyno_digitized.csv`
(Shoman et al. 2025, digitized, 4,200-9,600 rpm) gives `beta ≈ 0.860`
with RMS ≈ 2.80 N·m over that range — cross-checked against an
independent Python re-implementation of the same physics, which
recovers the same `beta`/RMS to three significant figures. **This fit
is valid only over 4,200-9,600 rpm** — there is no restricted-dyno
validation data above 9,600 rpm in this project, so the model's
behavior from there up to `redline_rpm` (15,500) is extrapolation of a
fit that never saw data there; `fit_restrictor_params.m` prints this
warning explicitly every time it runs.

### 8.2 Gearbox, final drive, and picking the right gear

`driveline/driveline_params_default.m` holds the CBR600RR's stock
6-speed gear ratios and primary reduction, plus `final_drive` (the
sprocket ratio) as the main tuning knob teams actually change — FSAE
wheels are far smaller than the donor motorcycle's, so a much taller
overall gearing is normal.

`driveline/gear_total_ratio.m` combines primary reduction × gear ratio ×
final drive into one overall reduction. `driveline/rpm_from_speed.m` and
`driveline/speed_from_rpm.m` convert between wheel speed and engine RPM
in a given gear via that ratio and the wheel radius.

`driveline/wheel_force_at_speed.m` is the function that answers "how
much force can the driven wheels put down at this car speed" — it tries
**every gear**, keeps only the ones whose resulting engine RPM falls in
the legally/physically usable band (`min_usable_rpm` to `redline_rpm`),
computes the wheel force each would give (`T_restricted(RPM) *
gear_ratio * driveline_efficiency / wheel_radius`), and returns the
**best** one. This models an idealized driver who always short-shifts
optimally — exactly the assumption a QSS lap sim needs, since it never
simulates an actual shift event or the time lost during one.

### 8.3 Chain of custody: how thrust reaches the GGV and the lap sim

`wheel_force_at_speed` feeds directly into `build_ggv.m`'s acceleration
loop (§7.4) as `Fx_engine(V)`, and into `sim/accel_ax_limit.m` (§9.2)
the same way during the actual lap. Nowhere else in the codebase
computes engine thrust independently — this one function is the single
source of truth for "how hard can the engine push."

### 8.4 Launch / standing-start model (added 2026-09-23, rule D.9)

Before this addition, `wheel_force_at_speed.m`'s low-speed fallback (no
gear landing inside `[min_usable_rpm, redline_rpm]`) used **idle RPM**
as the car left a dead stop — physically wrong for a standing-start
launch, where a real driver slips the clutch to hold the engine near its
torque peak, not idle, and idle-RPM torque on a small restricted 4-
stroke is very low. This mattered disproportionately for the
Acceleration event specifically (§D.9, a 75 m run from rest) versus a
full lap, where the low-speed regime is a much smaller fraction of the
total distance/time.

The fix models the clutch-slip launch phase directly. A slipping
friction clutch, loaded to its capacity, transmits torque set by the
**engine-side RPM** (via the torque curve) independent of the RPM
difference across it — so below the speed at which 1st gear's *natural*
(no-slip) RPM first reaches a held launch RPM, wheel force is simply
that RPM's torque through 1st gear, regardless of actual wheel speed:

```
rpm_g1_natural = rpm_from_speed(V, 1, dl, r_wheel)
if rpm_g1_natural < ep.launch_rpm:
    Fx_wheel = T_restricted(ep.launch_rpm) * gear_total_ratio(1,dl) * driveline_efficiency / r_wheel
else:
    [existing per-gear search, unchanged]
```

`ep.launch_rpm` should ideally sit near the engine's peak *restricted*
torque RPM — wheel torque in a fixed gear is just engine torque × gear
ratio, so peak engine torque directly maximizes launch thrust. **As of
2026-09-24, `build_vehicle.m` sets this automatically by default**
(`ep.launch_rpm_auto = true`): it probes `engine_torque_restricted`
across the usable RPM range with whichever restrictor model (`ep.legacy_restrictor_model`
or the new default equilibrium model, §8.1) and breathing parameters
`veh.engine` already has, and takes the RPM of peak restricted torque
(10,551 rpm on the default new-model parameters, vs. the old fixed
9,500 rpm placeholder). Set `ep.launch_rpm_auto = false` to keep a
manually-set `ep.launch_rpm` instead — e.g. once a real clutch-slip
strategy or restricted-dyno peak is known and you want it fixed rather
than auto-tracking whatever the restrictor parameters happen to be at
build time. Either way the value is clamped to stay strictly above
`min_usable_rpm` (the continuity invariant below), and `build_vehicle.m`
warns if that invariant is violated. The handoff to the
normal gear-search loop is **exactly continuous**: at
`rpm_g1_natural == launch_rpm` both branches evaluate torque at the same
RPM, so there's no force discontinuity at the synchronization speed
`V_sync` — provided `launch_rpm > min_usable_rpm`, an invariant
`build_vehicle.m` now checks and warns on. On the default vehicle,
`V_sync ≈ 10.5 m/s` (~38 km/h), and peak wheel force at a dead stop rose
from ~1.7 kN (old idle-RPM model) to ~5.0 kN (launch model) — a ~3x
increase that is the direct cause of the measured Acceleration-time
improvement (see the project status doc's before/after numbers).

**Not modeled**: clutch torque *capacity* (whether the clutch itself can
hold `launch_rpm` without slip-related losses of its own — assumed
sufficient) and driver reaction time. On reaction time specifically: the
verified rule text (D.9.2.3.c/d, `docs/FSAE_Rules_2027_V1.pdf` pp.136-
137) states timing starts when the car crosses the start line and ends
at the finish line — **not** at a green-flag/reaction signal — so no
reaction-time term belongs in this model at all, and none is added. The
car is staged 0.30 m behind the line (D.9.2.3.a), a ~0.4% rolling-start
offset on a 75 m run, judged not worth modeling.

---

## 9. Theory Part F — the differential

### 9.1 Why the differential barely matters in a straight line

Both wheels of a driven axle carry equal load when `ay=0` (no lateral
load transfer), so no matter how a differential splits torque between
them, the axle's total traction capacity is the same. This is *why*
`build_ggv.m`'s acceleration loop (§7.4) doesn't need to know or care
what kind of differential the car has — it always assumes
`2 * Fx_axle_max`, which is correct at `ay=0`.

### 9.2 Why it matters a lot at corner exit

The moment the car corners *and* accelerates simultaneously (corner
exit — the single most common place a driver applies throttle while the
car is still turning), lateral load transfer (§6.3) makes the inside
driven wheel carry noticeably less load — and therefore noticeably less
grip — than the outside one. What happens next depends entirely on the
differential:

```
'open'  : Fx_axle_max = 2 * min(Fx_L_max, Fx_R_max)
          -- the spider gears cannot sustain a torque DIFFERENCE between
             output shafts, so the moment the inside wheel's grip is
             exceeded it spins, and that equalizing action caps BOTH
             wheels at whatever the inside wheel can hold. WORST case.

'locked': Fx_axle_max = Fx_L_max + Fx_R_max
          -- (spool/welded) each wheel driven independently up to its
             own limit. BEST straight-line/corner-exit traction, at the
             cost of extra tire scrub/understeer while actually turning
             (not modeled at this point-mass level).

'lsd'   : Fx_lo = min(Fx_L_max, Fx_R_max);  Fx_hi = max(Fx_L_max, Fx_R_max)
          Fx_axle_max = Fx_lo + min(Fx_hi, TBR * Fx_lo)
          -- a clutch-pack/Torsen-style limited-slip can sustain a
             torque DIFFERENCE up to a bounded ratio (the Torque Bias
             Ratio, TBR, typically 2-5 for FSAE). TBR=1 reduces exactly
             to the open-diff formula; TBR->infinity reduces to the
             locked-diff formula.
```

`driveline/differential_axle_force.m` implements exactly this
(`diff_type` + `diff_torque_bias_ratio` in
`driveline/driveline_params_default.m`).

### 9.3 Where this actually gets used during a lap: `accel_ax_limit.m`

This is the one function in the whole codebase that needed its own
fixed-point iteration bug fixed during development (documented in full,
including the exact regression numbers, in the function's own
docstring) — worth understanding because it's a good example of how
subtle these load-transfer couplings can be.

`sim/accel_ax_limit.m` recomputes the driven axle's traction limit **at
the node's actual, non-zero `ay`** (unlike the GGV's `ax_accel_max`,
which is built at `ay=0` and is diff-agnostic by construction — see
§9.1). It has to solve *another* fixed-point loop over `ax`, for exactly
the same reason `build_ggv.m`'s acceleration loop does (§7.4):
accelerating out of a corner produces longitudinal load transfer
("squat") onto the driven axle, which increases its grip, which
increases the achievable `ax`, which increases the squat...

```
ax_0 = 0
repeat:
    [Fz_FL,Fz_FR,Fz_RL,Fz_RR] = four_corner_loads(veh, ax, ay_demand, Fdown)
    Fx_i_max = tire_peak_forces(Fz_i, tire)   for each of the 4 corners
    Fx_traction = differential_axle_force(Fx_driven_L_max, Fx_driven_R_max, diff_type, TBR)
    Fx_avail = min(Fx_traction, Fx_engine(V))
    ax_new = max((Fx_avail - Fdrag)/mass, 0)
    if |ax_new - ax| < 1e-4: stop
    ax = ax_new
ax_straight = ax
ax_avail = combined_ax_limit(ax_straight, ay_demand, ay_max(V))    (friction ellipse, §5.4)
```

**The bug, for the record** (kept here and in the function's own
docstring deliberately, matching this project's practice of documenting
mistakes so they aren't repeated): an earlier version used a single
`ax=0` trial to get the corner loads, reasoning that longitudinal
transfer was "a second-order correction" on top of the lateral split —
this skipped the fixed point entirely and *systematically
underestimated* `ax`, worst at low speed (up to 2.34 m/s² low at 5 m/s,
shrinking to 0 by 20 m/s where engine power, not tire grip, becomes the
binding constraint). It was caught because the Acceleration event (D.9)
is a pure straight line (`ay=0` throughout, where differential choice
*must* be a complete no-op) — yet its simulated time got 3.5% slower
purely from the missing iteration. This is a good general lesson:
**whenever you add a new load-transfer-dependent calculation, check it
against a case where the new effect should be exactly zero** (here: a
straight line) — if the "control" case changes, you have a bug, not a
feature.

For `AWD`, front and rear differentials are treated **independently**
(no center-diff/torque-split-by-axle model) — a reasonable first-order
approximation, since most FSAE AWD cars split front/rear torque by a
separate fixed or electronically-controlled ratio not modeled here.

---

## 10. Theory Part G — backward/forward integration

This is the algorithm that actually produces a lap time from the GGV
envelope and a track's curvature — the heart of `sim/lap_sim.m`.

### 10.1 Track representation

A track (from any source — hand-built, procedural, GPS-imported, or
racing-line-optimized) is a set of **nodes** indexed `1..N` around the
lap, each carrying: `s(i)` (cumulative distance), `kappa(i)` (signed
curvature, 1/m, positive = left turn), `ds(i)` (segment length from node
`i` to the next node, wrapping to node 1 for a closed track), and
derived plan-view `x(i)`, `y(i)`, `heading(i)` for plotting.

### 10.2 Step 2: corner speed limits (`apex_speeds.m`)

At every node, ignoring for the moment whether you could actually reach
or leave that speed, what is the fastest speed the tires' lateral grip
alone permits? Physically, cornering at speed `V` and curvature `kappa`
demands `ay = V^2 * kappa`; the tires can only provide up to
`ay_max(V)` (itself a function of speed through downforce, §7.1-7.2).
Solve `ay_max(V) = V^2 * |kappa|` for `V` by fixed-point iteration
(again — because `ay_max` itself depends weakly on `V`):

```
V_0 = V_cap                       (the top of the GGV speed grid, i.e. "uncapped")
repeat:
    ay_max = ggv_lookup(V, ggv).ay_max
    V_new = sqrt(ay_max / |kappa|)
    V_new = min(V_new, V_cap)
    if converged: stop
```

Straights (`kappa ~= 0`) simply get `V_cap` — there is no cornering
limit to speak of there; the eventual actual speed on a straight is
decided entirely by steps 3-4 below.

### 10.3 Step 3: backward integration (braking)

Moving **backward** around the track (from a corner toward the straight
before it), the max speed you could be going at node `i` and *still*
brake down to the already-known max speed at node `i+1` follows from
basic kinematics (`v^2 = v0^2 + 2*a*d`, rearranged for the *starting*
speed given the ending speed, distance, and available deceleration):

```
V(i)^2 = V(i+1)^2 + 2 * ax_brake_avail * ds(i)
```

where `ax_brake_avail` is **not** just the straight-line braking number
`ggv.ax_brake_max(V(i+1))` — it's that number squeezed through the
friction ellipse (§5.4) against the lateral demand already implied at
node `i+1` (since you may also be turning while braking). The result at
node `i` is capped by whichever is smaller: this braking-derived speed,
or that node's own cornering limit from step 2 (you can never exceed
what the corner itself allows, no matter how much braking room you'd
have). `sim/backward_integration.m` implements this, sweeping backward
`N:-1:1` for a closed track (with 2+ full backward passes so the
wrap-around start/finish speed becomes self-consistent — see
`n_loops` below) or from the second-to-last node backward for an open
track (a finish line has no further braking constraint to satisfy).

### 10.4 Step 4: forward integration (traction/engine)

Symmetric to step 3 but moving **forward**, capping speed by how fast
you could have *accelerated up to* from the node behind:

```
V(i)^2 = V(i-1)^2 + 2 * ax_accel_avail(i-1) * ds(i-1)
```

capped again by the smaller of this or the braking-limited profile from
step 3. `ax_accel_avail` here comes from `accel_ax_limit.m` (§9.3) — the
differential-aware, fixed-point-iterated version, not a plain GGV
lookup — which is exactly why differential choice shows up in the final
lap time. `sim/forward_integration.m` implements this, and additionally
recovers gear/RPM telemetry for the final speed trace via
`wheel_force_at_speed` once the speed profile itself is settled.

For an **open** track (Acceleration event), `V_start` at node 1 is fixed
at 0 (a standing start) — there is no "before node 1" to integrate
forward from. For a **closed** track, node 1's own speed is whatever the
backward pass already converged to at the wrap-around, and it's refined
by running the whole backward+forward pair `n_loops` times (default 3)
so speed at the seam between "last node" and "node 1" becomes
self-consistent — a single pass would leave a small discontinuity there.

### 10.5 Putting it together: `lap_sim.m`

`sim/lap_sim.m` runs steps 2-4 in order (`apex_speeds` ->
`backward_integration` -> `forward_integration`), then does the
straightforward bookkeeping to turn the final speed trace `V(s)` into
everything else: segment-by-segment `ax` (from `dv^2/(2*ds)`), segment
duration `dt = ds / average(V_i, V_{i+1})`, cumulative time `t(s)`,
total `lap_time`, `top_speed`, and — recomputing `four_corner_loads` one
more time at each node's *actual* final `ax` and signed `ay = V^2*kappa`
— the real 4-corner tire loads and a `throttle`/`brake` 0-1 proxy
(`ax(i) / ax_accel_max(V(i))` when accelerating, the mirror image when
braking) for telemetry plots.

---

## 11. Theory Part H — the racing-line optimizer

`track/optimize_racing_line.m` computes a better-than-centerline path
within a closed track's corridor — the classic outside-inside-outside
line a real driver uses to straighten corners and carry more apex
speed. Only meaningful for closed tracks with real width to play with
(Autocross/Endurance) — Skidpad and Acceleration have fixed rule
geometry with no line-choice freedom.

### 11.1 Parameterizing the line

The racing line is described as a signed lateral offset `n(s)` from the
given centerline, measured along the centerline's local normal
direction (positive = left of the direction of travel, matching this
codebase's curvature sign convention).

### 11.2 Linearizing curvature

For a small offset `n(s)` from a reference curve of curvature
`kappa_ref(s)`, to first order (valid when `n` is small compared to the
corner radius, which is true at FSAE scale):

```
kappa_path(s) ~= kappa_ref(s) + n''(s)
```

(The exact expression has a `(kappa_ref + n'')/(1 - n*kappa_ref)`
denominator and extra heading-derivative terms; dropping those
higher-order terms is standard practice and — critically — keeps the
whole problem *exactly quadratic* in `n`, which is what makes it
solvable in one direct linear-algebra step rather than needing a
general nonlinear optimizer.)

### 11.3 The optimization problem, and why it needs a ridge term

Minimize total squared curvature along the whole lap, as a proxy for
"easiest/quickest path":

```
J(n) = sum_i ( kappa_ref(i) + (D2*n)(i) )^2  +  ridge * sum_i n(i)^2
```

where `D2` is the discrete second-derivative operator along the closed
track (finite differences on the *actual*, possibly non-uniform node
spacing, with periodic/wrap-around indexing since the track is a
closed loop — no special start/finish boundary condition needed).

The `ridge * sum(n^2)` term is not a tuning knob for "how tight to make
the corners" — it exists because `D2 * n = 0` for *any constant* `n`
(shifting the entire line sideways by a fixed amount doesn't change its
curvature, to this linear approximation), so the pure curvature
objective is flat along that direction and the underlying linear system
is **singular**. A very small ridge weight (default `1e-4` relative to
the curvature operator's own scale) breaks the tie by picking the
minimum-curvature solution that *also* stays closest to the centerline
— a sensible default, and it's what makes the system solvable at all.

### 11.4 Track-limit constraints and how they're enforced

The offset is bounded: `-n_max <= n(i) <= +n_max`, where
`n_max = track.width/2 - veh.overall_width_m/2 - safety_margin_m` (the
car's own half-width and a safety margin are kept off both edges).

### 11.5 Solving it: a direct sparse solve, not gradient descent

The (ridge-regularized) quadratic has a closed-form solution via its
normal equations:

```
(D2'*D2 + ridge*I) * n = -D2' * kappa_ref
```

`D2'*D2` is sparse and banded (pentadiagonal), so MATLAB's backslash
solves this in one step, no iteration or convergence tolerance needed.
Constraints are then applied by clipping `n` to `[lb, ub]`, and — if any
node got clipped — running **one** active-set correction pass: pin the
clipped nodes at their bound and re-solve the same regularized system
for just the remaining free nodes (exact for a single active-set
change, which covers the common case of only a short stretch pushing
against the track limit).

**Documented mistake, kept deliberately** (from the function's own
docstring): an earlier version used projected *gradient descent*
instead of the direct solve. A second-difference operator is *extremely*
ill-conditioned — its condition number grows like `N^4` for `N` track
nodes — so gradient descent needs an iteration count that scales the
same way to resolve the smooth, large-scale part of the solution.
Testing showed 4000 gradient steps on an ~800-node track left the
*smooth* component of `n(s)` barely moved while spurious
high-frequency noise had already "converged," producing a jittery,
worse-than-centerline result. The direct solve sidesteps
ill-conditioning entirely — **lesson: recognize when a discretized
differential operator is the source of an optimization's difficulty,
and reach for a direct linear solve instead of an iterative method
whenever the problem is exactly quadratic.**

### 11.6 Building the final geometry — consistently, not by re-differencing

The final `track_opt` struct's curvature is **exactly the quantity the
optimizer minimized**, not re-derived from finite-differencing the
offset `(x,y)` point cloud (an approach that was tried and rejected —
see the function's docstring for why it silently reintroduces the same
high-frequency noise the optimization was meant to remove, and in
testing produced a path with *higher* curvature than the centerline
despite the linear-model objective correctly decreasing):

```
kappa_opt(s)   = kappa_ref(s) + (D2*n)(s)                 (clamped to the track's own min-radius floor)
ds_opt(s)      = ds_ref(s) * (1 - kappa_ref(s)*n(s))      (first-order arc-length relation)
heading_opt(s) = heading_ref(s) + dn/ds(s)                (first-order tangent-rotation relation)
```

The offset point cloud `x_opt, y_opt` is still computed and returned
for plotting/animation (small cosmetic inaccuracy there is harmless),
but it is **not** used to derive `kappa_opt`, `ds_opt`, or
`heading_opt` — that separation is what keeps the physics internally
consistent.

### 11.7 What this does and doesn't capture

Minimizing curvature is **not** exactly the same as minimizing lap time
— a true minimum-*time* line also accounts for where braking/
acceleration zones fall and the traction-circle coupling between
longitudinal and lateral grip (see the more advanced "minimum time
trajectory optimization" literature — e.g. Heilmeier et al. 2019,
building on Braghin et al. 2008, which this implementation is a
simplified, toolbox-free relative of). Minimum-curvature is the
standard, much simpler, and still very effective first step used across
the field.

---

## 12. Theory Part I — track geometry (built, procedural, and real GPS)

Every track source in this codebase produces the **same struct schema**
(`s`, `kappa`, `ds`, `closed`, `length`, `x`, `y`, `heading`, and
usually `width`), which is exactly what lets `lap_sim`, the racing-line
optimizer, and every plotting/animation function work identically
regardless of where the track geometry came from.

### 12.1 Hand-built segment tracks (`track/build_track.m`, `track/tracks_fsae.m`)

`build_track.m` takes a list of segments — `{'straight', length_m}` or
`{'corner', radius_m, arc_deg}` (positive radius = left turn) — meshes
each at `ds_mesh` spacing, and stitches them into one continuous `s`,
`kappa` sequence. `track/tracks_fsae.m` uses this to build the four
Dynamic Event tracks with **exact rule geometry where the rules specify
one**, and an **illustrative example** where they don't:

- **Acceleration** (D.9): a single 75 m straight (rule D.9.1.1), open
  (not closed — standing start).
- **Skidpad** (D.10): the figure-eight's mean driving-path radius,
  `(15.25 + 21.25)/4 = 9.125 m` (from D.10.1.1's inner diameter 15.25 m
  and outer diameter 21.25 m), modeled as **one steady-state
  constant-radius circle** — right and left circles are identical by
  symmetry in a point-mass model with no yaw dynamics, so simulating
  one stands in for both.
- **Autocross** (D.11) and **Endurance** (D.12): rule D.11.1.1 /
  D.12.2.2 specify only an *envelope* (max straight length, corner
  diameter ranges, min track width, target lap/total length) — no
  official layout is published, because the real course is a temporary
  cone layout designed fresh at each competition. `autocross_example`
  and `endurance_example` are illustrative segment lists built to
  satisfy that envelope, useful for exercising the tool but **not** a
  real course.

`track/endurance_laps_for_distance.m` is the trivial helper that turns
one Endurance lap length into the number of laps needed to reach the
~22 km total distance (rule D.12.2.1).

### 12.2 Procedural generation (`track/generate_procedural_track.m`)

For exploring the tool on *novel* track shapes without hand-authoring a
segment list (used throughout the sensitivity, differential, and
racing-line demos), this function:

1. Scatters `n_waypoints` around a circle of radius
   `target_length_m/(2*pi)`, with random radial jitter
   (`radius_jitter_frac`) and angular jitter (`angle_jitter_frac`).
2. Fits a **closed Catmull-Rom spline** through the waypoints
   (`track/catmull_rom_closed.m`) — a cubic Hermite spline whose
   tangent at each waypoint is set from its neighbors, guaranteeing the
   curve closes with continuous position *and* tangent (no visible seam
   at the start/finish, and no sharp kinks anywhere).
3. Resamples the dense spline at uniform arc-length spacing
   (`ds_mesh`), via ordinary 1-D interpolation on cumulative chord
   length.
4. Derives curvature directly from the resampled point sequence: the
   heading of each outgoing edge via `atan2(dy,dx)`, the turn angle
   between consecutive edges via `atan2(sin(dtheta),cos(dtheta))` (safe
   across the +-180° wrap), divided by segment length — then smoothed
   with a **circular moving average** (`track/circular_movmean.m`, which
   wraps its window around the loop rather than treating the seam as an
   edge) to suppress finite-difference noise, and finally hard-clamped
   to `+-1/min_radius_m` as a physical safety floor.

`track/track_gen_params_default.m` holds the event-specific defaults
(Autocross: 4.5 m min radius per the 9 m hairpin-OD floor in D.11.1.1.d,
3.5 m min width per D.11.1.1.g; Endurance: same min radius per
D.12.2.2.d, 4.5 m min width per D.12.2.2.g). This approximates the
rules' *envelope* via a smooth curve — it does not check every discrete
clause (max straight length, slalom cone spacing) since those are
properties of a segment list, not a continuous curve.

### 12.3 Real logged GPS tracks (`track/import_gps_track.m`)

**Why this exists:** Autocross and Endurance courses are temporary cone
layouts, re-laid at every competition and torn down afterward — no
organizer (SAE International, Formula Student Germany, IMechE/FS-UK,
etc.) publishes a reusable digital file of a given year's course, and
no centralized archive of past layouts exists. So "real, historic FSAE
tracks" cannot mean pulling from a database, because none exists. What
*does* realistically exist — and is exactly what OpenLAP/OpenTRACK
themselves support as a track-generation mode ("from logged data") — is
a team's own **real GPS log**: a car's data-acquisition system logging
position during a run, or a phone GPS-logger app carried on foot around
a course during a track walk, or around a fixed permanent venue (a
competition's paddock/skidpad area, or the team's own test track).

`track/import_gps_track.m` turns such a trace (a plain lat/lon CSV/TXT
file, or an in-memory Nx2 matrix) into the same track-struct schema as
every other source. The pipeline, in order:

1. **Load & orient**: read two numeric columns, `'lonlat'` or `'latlon'`
   order (configurable — GPS logger exports vary).
2. **Project to local meters**: a simple equirectangular (flat-Earth)
   projection anchored at the trace's own mean latitude —
   `x = R_earth*cos(lat0)*(lon - lon0)`, `y = R_earth*(lat - lat0)`,
   accurate to a small fraction of a percent at the few-hundred-meter to
   low-kilometer scale of an FSAE track, though not a general-purpose
   geodesy tool.
3. **Loop closure**: a real trace of a closed lap almost never starts
   and ends at *exactly* the same point (GPS fixes carry a few meters of
   position noise, and a driver's/walker's exact entry/exit line rarely
   repeats exactly). The function searches the trace — after skipping
   an initial fraction of its length, so the very first few points near
   the start line aren't mistaken for the finish — for the point that
   comes closest back to the start, trims everything after that (a
   trailing "cooldown"/pit-in tail), and treats the trimmed sequence as
   spatially periodic. The wrap-around point is placed at an s-coordinate
   *strictly greater* than the last real point's distance (that
   point's distance **plus** the actual closing-gap distance, with a
   tiny numerical floor) — getting this wrong produces a duplicate
   sample point that `interp1` correctly rejects; this was a genuine bug
   caught while validating the function (see `demo_gps_import.m`'s
   results and the function's own docstring for the full story).
4. **Pre-smooth** the raw noisy `(x,y)` point cloud (heavier smoothing
   than the procedural generator needs, since real GPS jitter — typically
   a few meters per fix — is much noisier than synthetic spline output)
   before resampling at uniform arc-length spacing.
5. **Derive curvature** the same way `generate_procedural_track.m` does
   (§12.2 step 4): finite-difference heading changes, circular moving
   average, hard minimum-radius clamp.

Track corridor **width** is not something a single-line GPS trace can
ever tell you — `opts.width_m` must be supplied by the user (default
3.5 m, the FSAE Autocross rule minimum, D.11.1.1.g).

**Validation approach**: since there is no ground truth for a real
unlabeled GPS trace, `demo_gps_import.m`'s default mode builds a
*known*-shape synthetic track, projects it to real-world lat/lon with
realistic GPS-typical position noise and subsampling and an imperfect
loop-closure tail added back in, and checks that `import_gps_track.m`
recovers the known shape (length within a few percent, no NaN/Inf,
sensible curvature bounds) — this is the only way to numerically verify
a GPS-import pipeline's correctness, since a real trace's "true" answer
isn't independently knowable. The demo also has a `use_real_file` switch
ready to point at genuine external GPS data (e.g. a team's own DAQ
export, or a real example located during development — a 2019 Tampere
Formula Student log published at `github.com/Rasori/GPS2curv`) —
deliberately not auto-downloaded and bundled into this repo, since
reproducing someone else's GPS data through an AI web-fetch summary
risks silently corrupting digits and calling the result "real data"
would then be dishonest.

---

## 13. Theory Part J — sensitivity analysis

`sim/sensitivity_sweep.m` answers the question every design director
eventually has to ask: **of all the parameters a team could spend
engineering time/money/weight on, which ones actually move the lap
time the most?**

### 13.1 The method: one-factor-at-a-time (OFAT)

1. Build the baseline vehicle (`build_vehicle()` with no overrides) and
   simulate once to get `t_base`.
2. For each parameter in a list, build **two** perturbed vehicles — one
   nudged down, one nudged up from baseline — with every *other*
   parameter held fixed. Rebuild the GGV (almost every parameter here
   changes the fundamental GGV envelope, not just how the solver uses
   it — see §7) and re-simulate both.
3. Record `dt_low = t_low - t_base`, `dt_high = t_high - t_base`, and
   rank every parameter by `impact = max(|dt_low|, |dt_high|)`.

This is deliberately the *simplest possible* sensitivity method — it
does not capture interaction effects between parameters (maybe a
stiffer front ARB only helps paired with more front downforce; OFAT
can't see that, only a full factorial or Monte-Carlo sweep can). It is,
however, exactly the right *first* tool: cheap (linear, not exponential,
in the number of parameters), trivially easy to interpret (one number
per parameter), and it is what a "tornado chart" — a completely standard
decision-support tool in engineering and finance — *is*, by definition.
Reach for a full factorial sweep only after OFAT has told you which 2-3
parameters are worth that much more expensive analysis.

### 13.2 The gotcha: perturbing a field correctly

Two categories of parameter need different handling, and getting this
wrong produces a *silent* wrong answer rather than a crash — worth
understanding in detail because it was a real bug caught during
development:

- **Nested fields** (`tire.muy0`, `aero.CL`, `driveline.diff_torque_bias_ratio`,
  etc.) have no *other* quantity in `build_vehicle.m` derived from
  them, so directly mutating a copy of the already-built baseline
  vehicle is safe — and it's the *only* option, since
  `build_vehicle`'s own `varargin` override mechanism only reaches
  top-level fields.
- **Top-level fields** are a different story: some of them feed a
  quantity `build_vehicle.m` computes **once**, at build time —
  `mass_total = mass_car + mass_driver`, and
  `Fz_front_static/Fz_rear_static = f(weight_dist_front, mass_total)`.
  Mutating `veh.weight_dist_front` (or `.mass_car`/`.mass_driver`) on an
  *already-built* struct leaves those derived fields silently **stale**
  — the perturbation looks like it changed the parameter, but the
  physics never feels it. The fix is to re-run `build_vehicle(field,
  value)` itself, which correctly re-derives everything downstream.
  `mass_total` itself can't be swept directly for the same reason (any
  override to it is immediately clobbered by its own recomputation) —
  sweep `mass_car` (or `mass_driver`) instead.

**The tell that caught this bug**: an early version swept
`weight_dist_front` by direct mutation and got `impact = 0.0000` — a
*hard* zero across **both** perturbation directions on a parameter that
obviously should matter. That specific pattern (exactly zero, both
directions, on a parameter with an obvious physical effect) is the
signature of a perturbation silently not taking effect — as opposed to
a *genuinely small* impact from a parameter the physics legitimately
does consume, like `brake_bias_front` (§13.3, now wired into
`build_ggv.m`'s braking model as of 2026-09-22) when its value happens
to be close to that speed's ideal split. **General lesson: a
suspiciously clean zero on a parameter you expect to matter is a reason
to suspect the test itself, not the model.**

### 13.3 Brake bias: a real front/rear split, not an ideal-bias sum (updated 2026-09-22)

`brake_bias_front` was previously a genuine placeholder: defined in
`vehicle_params_default.m` but not consumed by `sim/build_ggv.m`'s
braking loop, which summed each axle's own independently-computed max
tire force (`2*Fx_f_max + 2*Fx_r_max`) — implicitly assuming a PERFECT,
speed-varying bias that always keeps both axles exactly at their own
grip limit simultaneously. That's only physically achievable with ABS or
an actively-controlled proportioning valve, not the fixed mechanical
bias `brake_bias_front` actually represents.

**Fix**: `build_ggv.m`'s (and `build_ggv_surface.m`'s) braking loop now
models a FIXED proportioning ratio directly. For any total commanded
brake force `F_total`, the front axle receives `bias*F_total` and the
rear `(1-bias)*F_total`; as pedal effort rises both shares rise together
in lockstep, so the FIRST axle to reach its own tire-grip ceiling caps
what's achievable:
```
F_total_max = min(Fx_f_max_total/bias, Fx_r_max_total/(1-bias))
```
solved as the same kind of fixed-point iteration as everywhere else in
this codebase (load transfer under `ax` depends on the very `ax` being
solved for). Two new diagnostic fields fall out of this, mirroring
`balance_indicator` for cornering:
- `ggv.brake_binding_front(V)` — which axle is actually the limiter at
  that speed (true = front locks first under this bias).
- `ggv.brake_bias_utilization(V)` — achieved combined force as a
  fraction of the theoretical ideal (both axles maxed simultaneously);
  well below 1.0 means real braking performance is being left on the
  table by the current fixed bias.

`brake_bias_front` (0.62 placeholder) and (on gentle tracks)
`diff_torque_bias_ratio` can still show SMALL sensitivity-sweep impact
even now that the physics is real — that's expected, not a leftover bug,
whenever the current bias happens to already be close to ideal at the
speeds a given track actually uses. Re-run `demo_sensitivity.m` after
deliberately mis-setting `brake_bias_front` (e.g. 0.85, very front-heavy)
to see the impact grow, and check `ggv.brake_bias_utilization` directly
for a speed-by-speed view of how much is being left on the table.

- `diff_torque_bias_ratio`'s impact is track-dependent (§9.1-9.2): on a
  fast, flowing track with gentle corners, the two driven wheels rarely
  see a large grip mismatch, so the differential barely matters no
  matter how it's set — see `demo_differential.m` for the same finding
  from a different angle, and re-run the sensitivity sweep on a
  tighter, more technical track to see this number grow.

### 13.4 Visualizing it: the tornado chart

`postprocess/plot_tornado.m` renders `sensitivity_sweep`'s output sorted
by impact (biggest bar at top — the shape that gives this chart its
name). Each parameter's bar spans its full lap-time-change range; an
orange circle marks the low-perturbation result, a blue square the
high-perturbation one. If the low-value marker sits to the *right* of
the high-value marker, the low value of that parameter was actually
*slower* than the high value — worth a second look if that's the
opposite of what you'd naively expect. A bar sitting entirely on one
side of zero means *both* perturbations made the car slower than
baseline — watch for this on parameters with a genuine interior optimum
(e.g. `LLTD_front`, which trades off understeer vs. oversteer rather
than "more is always better").

---

## 14. Theory Part K — Competition points scoring (D.9-D.13)

`sim/efficiency_model.m` implements the fuel/CO2 side of rule D.13
(Efficiency Event), driven off one simulated Endurance lap's telemetry.
§14.3 (added 2026-09-23) covers the corresponding points layer for the
other four Dynamic Events (D.9-D.12), built the same way.

### 14.1 Estimating fuel burn from simulated telemetry

Engine crank power at each track node is approximated from the
already-computed throttle proxy and restricted torque curve:

```
P_engine(i) = throttle(i) * T_restricted(rpm(i)) * omega_engine(rpm(i))
```

converted to fuel mass flow via a constant **brake-specific fuel
consumption** (BSFC, g/kWh — a placeholder in
`engine_params_default.m` until a real BSFC map is available), then
integrated over each segment's duration and summed over the lap:

```
mdot_fuel(i) = BSFC/3600/1000 * P_engine_kW(i)          [kg/s]
fuel_kg_lap  = sum( mdot_fuel(i) * dt(i) )
```

Fuel mass converts to volume via density, and volume to CO2 mass via
the rule's own conversion factors (D.13.4.1): gasoline 2.31 kg CO2/L,
E85 1.65 kg CO2/L.

### 14.2 The scoring formula (rule D.13.4)

The full Efficiency Score (D.13.4.6) needs numbers this tool cannot
know on its own — the fastest *eligible* competitor's time and the
lowest CO2 mass at the actual competition, which only exist after the
event happens. `efficiency_model.m` therefore computes everything that
*can* be derived from your own simulation alone (fuel/lap, CO2/lap,
your own Efficiency Factor per D.13.4.4, and the rule's own zero-points
floor from D.13.4.5), and accepts an optional `bench` struct
(`Tmin`, `LapTotal_Tmin`, `CO2min`, `LapTotal_CO2min`,
`EfficiencyFactor_max`) to complete the calculation once real
competition numbers are available — see the function's own docstring
for the exact field list and the D.13.4.4 ratio formula it implements.

### 14.3 Acceleration, Skidpad, Autocross, Endurance points (added 2026-09-23)

This codebase originally stopped at **seconds** — a real lap/run time —
for every event except Efficiency. That matters because FSAE dynamic-
event scoring is a *nonlinear* function of your time relative to the
field's best and worst-acceptable time, not raw seconds: a sensitivity
sweep ranking design changes by seconds saved is not the same ranking
you'd get by points won, especially near the "floor" or deep into
diminishing returns near the field's best time. `postprocess/points_*.m`
closes this gap using the exact scoring formulas, **verified 2026-09-23
by direct visual read of `docs/FSAE_Rules_2027_V1.pdf` pp.136-147**
(the plain-text PDF conversion used earlier in this project had silently
lost every table/formula in Section D — visually reading the actual
pages was the fix).

**Shared formula shape.** Three of the four events (Acceleration,
Autocross, Endurance-time) share one formula, factored into
`postprocess/time_score_linear.m`:

```
if T_corrected < Tmax:  score = score_range * [(Tmax/T-1)/(Tmax/Tmin-1)] + score_floor
else:                   score = score_floor
```

Skidpad uses the same shape with the ratio **squared**
(`postprocess/time_score_quadratic.m`, D.10.4.2). `Tmin`/`Tmax`/the
coefficients differ per event:

| Event | Corrected Time | Tmax | range | floor | max score |
|---|---|---|---|---|---|
| D.9 Acceleration | RunTime + DOO*2 | 150%*Tmin | 95.5 | 4.5 | 100 |
| D.10 Skidpad | (Right+Left)/2 + DOO*0.125 | 125%*Tmin | 71.5 | 3.5 | 75 |
| D.11 Autocross | RunTime + DOO*2 + OC*20 | 145%*Tmin | 118.5 | 6.5 | 125 |
| D.12 Endurance (time) | RunTime + DOO*2 + OC*20 | 145%*Tmin | 250 | **0** | 250 |

Endurance's Time Score has **no additive floor** — unlike the other
three, a non-finishing car scores zero Time Score, not a consolation
minimum (the car must actually complete the event to earn Endurance
time points at all). Endurance also has a separate **Laps Score** (up to
25 points, `Endurance Score = Time Score + Laps Score`, max 275) —
`postprocess/points_endurance.m` implements this as `25 *
(laps_completed/laps_total)`, but **flags it explicitly as an
assumption**: the rules text caps this term at 25 points "based on the
laps and/or parts of Endurance completed" without ever giving the
interpolation formula the way it does for every other number in this
section. `out.LapsScore_is_assumption = true` is a machine-readable
marker for exactly this gap — check it against the real scoring
spreadsheet or judge guidance before trusting it for anything decision-
critical.

**The `bench` problem — this is true of every event, not just
Efficiency.** `Tmin` in every formula above is *the best Corrected Time
recorded by any team at the actual competition* — a number that,
definitionally, does not exist until the event happens, and cannot be
derived from simulating your own car no matter how accurate the
simulation is. `postprocess/points_*.m` follows the exact pattern
`efficiency_model.m` already established for D.13: called with
`bench=[]` (or omitted), each function still returns everything it
*can* compute on its own — raw time, Corrected Time, and (for
Endurance) the Laps Score — with `Score` left `[]` and a `note`
explaining what's missing. Supply `bench.Tmin` (a real number once you
have one, or an assumed/target value, e.g. "if the field's best stays
near last year's ~4.0 s, where do we land?") to get a real 0-100-ish
Score. `postprocess/fsae_total_score.m` sums whatever event scores ARE
available into an overall total (max 675 = 100+75+125+275+100 across
D.9-D.13; static/design events are out of scope for this tool),
tracking which events were excluded so a partial sum is never mistaken
for a real overall score.

**What this does NOT do**: convert `sensitivity_sweep.m`'s own
ranking from seconds to points. Doing that for real would need a
per-parameter sensitivity of `Tmin` itself (how does the *field's* best
time move when you change your own front roll stiffness? — it doesn't,
directly; the connection is indirect and competition-dependent), which
this tool has no way to know. The scoring formulas above ARE nonlinear
near the ends (diminishing returns near `Tmin`, and a cliff-like drop-
off approaching `Tmax`), so a seconds-based tornado chart and a true
points-based one would not rank parameters identically in general —
treat `demo_sensitivity.m`'s output as "seconds saved," and re-derive a
points-based version yourself with `postprocess/points_*.m` plus a
`bench` estimate if you need to rank by championship impact specifically
rather than raw pace.

---

## 15. Function-by-function reference

Organized by folder, in the order you'd typically read them. Every
entry: **signature — what it does — key equation(s) — see also**.

### 15.1 `vehicle/`

- **`vehicle_params_default() -> p`** — every placeholder/derived
  default parameter for the car (mass, CG, geometry, brake bias,
  `LLTD_front`, `overall_width_m`). See §4.
- **`build_vehicle(varargin) -> veh`** — assembles the full `veh` struct
  from all five parameter files, applies `varargin` name/value
  overrides (top-level fields only), recomputes `mass_total` and the
  static axle loads, and runs three rule-compliance warnings
  (wheelbase, track ratio, displacement). See §4 and the gotcha in §19.

### 15.2 `tires/`

- **`tire_params_default() -> tp`** — Pacejka B/C/D/E-style coefficients
  (generic placeholders — real TTC data is NDA'd, see §5.2).
- **`pacejka_fx(kappa_pct, Fz, tp) -> [Fx, D]`** — Magic Formula
  longitudinal force. See §5.2.
- **`pacejka_fy(alpha_deg, Fz, tp) -> [Fy, D]`** — Magic Formula lateral
  force. See §5.2.
- **`tire_peak_forces(Fz, tp) -> [Fy_peak, Fx_peak]`** — the peak-grip
  shortcut used everywhere the GGV is built (no slip angle/ratio
  needed). See §5.3.
- **`four_corner_loads(veh, ax, ay, Fdown) -> [Fz_FL,Fz_FR,Fz_RL,Fz_RR,Fz_f,Fz_r]`**
  — the load-transfer engine: static+aero loads, longitudinal transfer,
  lateral transfer split by `LLTD_front`. See §6 in full.

### 15.3 `aero/`

- **`aero_params_default() -> ap`** — CL, CD, frontal area, center-of-
  pressure front fraction, air density.
- **`aero_forces(V, ap) -> [Fdown, Fdrag]`** — `Fdown/Fdrag = 0.5*rho*V^2*C*A`.
  See §7.1.

### 15.4 `engine/`

- **`engine_params_default() -> ep`** — CBR600RR spec, restrictor
  diameter/Cd/eta_rec/pulse_factor, breathing/friction/ISFC-AFR
  parameters, BSFC, CO2 factors, dyno CSV hooks (unrestricted +
  restricted), automatic-`launch_rpm` switch. See §8.1, §8.4.
- **`cbr600rr_torque_unrestricted(rpm, ep) -> T`** — stock torque curve;
  real dyno data (`engine/cbr600rr_dyno.csv`) by default as of
  2026-09-24, clamped (with a once-per-session warning) rather than
  extrapolated outside the CSV's RPM range. See §8.1.
- **`engine_friction_torque(rpm, ep) -> [T_fric, S_p]`** (added
  2026-09-24) — FMEP-based friction torque, linear in mean piston speed.
  See §8.1.
- **`restrictor_model(rpm, ep) -> [p_man, mdot_actual, mdot_choked]`**
  (rewritten 2026-09-24) — per-RPM quasi-steady manifold-pressure
  equilibrium (supply=demand via `fzero`) for the new default restrictor
  model. See §8.1.
- **`engine_torque_restricted(rpm, ep) -> [T_rest, T_unrest, ratio, diag]`**
  (rewritten 2026-09-24) — three-way dispatch: a real restricted-dyno
  CSV (bypasses the restrictor model entirely), `ep.legacy_restrictor_model
  = true` (byte-for-byte the pre-2026-09-24 formula), or the new default
  equilibrium model. Use this one everywhere, never the unrestricted
  curve. See §8.1.
- **`fit_restrictor_params(dyno_csv_path, veh, opts) -> [fit, diag]`**
  (added 2026-09-24) — calibrates `beta` (default) or `beta`/`restrictor_Cd`/
  `pulse_factor` together against a measured *restricted* dyno pull;
  prints an explicit extrapolation warning outside the CSV's own RPM
  range. See §8.1.

### 15.5 `driveline/`

- **`driveline_params_default() -> dl`** — gear ratios, primary
  reduction, final drive, driveline efficiency, differential type/TBR.
- **`gear_total_ratio(gear, dl) -> ratio`** — primary × gear × final drive.
- **`rpm_from_speed(V, gear, dl, r_wheel) -> rpm`**,
  **`speed_from_rpm(rpm, gear, dl, r_wheel) -> V`** — the two directions
  of the wheel-speed <-> engine-RPM conversion.
- **`wheel_force_at_speed(V, ep, dl, r_wheel) -> [Fx_wheel, rpm, gear]`**
  — tries every legal gear, returns the one giving max wheel force
  (optimal-shift-driver assumption). See §8.2.
- **`differential_axle_force(Fx_L_max, Fx_R_max, diff_type, tbr) -> Fx_axle_max`**
  — open/locked/LSD torque-split math. See §9.2.

### 15.6 `track/`

- **`build_track(segments, ds_mesh, closed) -> track`** — straight/
  corner segment list -> meshed `s`/`kappa`/`x`/`y`/`heading`. See
  §12.1.
- **`tracks_fsae(ds_mesh) -> tracks`** — the four Dynamic Event tracks
  (exact rule geometry for Acceleration/Skidpad, illustrative examples
  for Autocross/Endurance) plus `endurance_target_total_m`. See §12.1.
- **`catmull_rom_closed(wp_x, wp_y, samples_per_seg) -> [x, y]`** —
  closed cubic Hermite spline through waypoints, no toolbox needed. See
  §12.2.
- **`circular_movmean(x, w) -> y`** — moving average with wrap-around
  boundary handling, shared by the procedural generator, the GPS
  importer, and the racing-line optimizer's curvature smoothing.
- **`generate_procedural_track(event, opts) -> track`** — random-jitter
  waypoints -> closed spline -> uniform resample -> smoothed/clamped
  curvature. Autocross/Endurance only (Skidpad/Acceleration have fixed
  geometry). See §12.2, and `track_gen_params_default.m` for every
  option's default and rule justification.
- **`track_gen_params_default(event, opts_in) -> opts`** — event-specific
  defaults (waypoint count, jitter fractions, min radius, width, mesh
  spacing) for the procedural generator.
- **`endurance_laps_for_distance(lap_length_m, target_total_m) -> n_laps`**
  — `ceil(target/lap_length)`, target defaults to 22,000 m (D.12.2.1).
- **`import_gps_track(source, opts) -> [track, info]`** — real logged
  GPS trace -> the same track struct schema. See §12.3 in full for the
  five-step pipeline (load/orient, project, close the loop, smooth,
  derive curvature) and the loop-closure bug history.
- **`optimize_racing_line(track, veh, opts) -> [track_opt, info]`** —
  minimum-curvature line via a direct sparse quadratic solve. See §11
  in full.

### 15.7 `sim/`

- **`build_ggv(veh, V_grid) -> ggv`** — the whole performance envelope
  (`ay_max`, `ax_accel_max`, `ax_brake_max`, handling-balance
  diagnostics) as a function of speed. Build once per vehicle, reuse
  across every track. See §7 in full. **Argument order matters**:
  `veh` first, `V_grid` second (a real bug from swapping these was
  found and fixed while writing this document — see §19).
- **`ggv_lookup(V, ggv) -> [ay_max, ax_accel_max, ax_brake_max]`** —
  linear interpolation into the GGV table at arbitrary speed(s).
- **`combined_ax_limit(ax_straight_mag, ay_demand, ay_max, n) -> ax_avail`**
  — friction-ellipse coupling, `n=2` by default. See §5.4.
- **`apex_speeds(kappa, ggv, V_cap) -> V_corner`** — per-node cornering
  speed limit, fixed-point solve of `ay_max(V) = V^2*kappa`. See §10.2.
- **`backward_integration(track, V_limit, ggv, n_loops) -> V_brake`** —
  step 3 of the 5-step method: braking-limited speed profile. See
  §10.3.
- **`forward_integration(track, V_brake, ggv, veh, n_loops, V_start) -> [V_final, gear, rpm]`**
  — step 4: traction/engine-limited speed profile, differential-aware
  via `accel_ax_limit`. See §10.4.
- **`accel_ax_limit(V, ay_demand, veh, ggv) -> ax_avail`** — the
  differential- and load-transfer-aware acceleration limit used
  *during* a lap (as opposed to the GGV's `ay=0` reference number). See
  §9.3 for the full fixed-point derivation and its bug history.
- **`lap_sim(track, veh, ggv, n_loops) -> res`** — orchestrates steps
  2-4 and produces the full telemetry struct (`s`, `V`, `t`, `ax`,
  `lat_g`, `long_g`, `throttle`, `brake`, `rpm`, `gear`, `Fz_FL/FR/RL/RR`,
  `Fz_front/rear`, `lap_time`, `top_speed`). See §10.5.
- **`efficiency_model(res, veh, n_laps, bench) -> eff`** — fuel/CO2 and
  the D.13.4 scoring terms. See §14.
- **`sensitivity_sweep(track, params, opts) -> [results, t_base]`** —
  OFAT parameter sweep, ranked by lap-time impact. See §13 in full.
- **`build_ggv_surface(veh, V_grid, n_ay) -> env`** — the true
  simultaneous-load-transfer GGV surface, wired into `build_ggv.m` by
  default since 2026-09-23. See §7.6.
- **`ggv_surface_lookup(V, ay_actual, env) -> [ax_accel, ax_brake]`** —
  2-D interpolation into the surface at an arbitrary `(V, ay)` query;
  consumed by `accel_ax_limit.m`/`backward_integration.m`. See §7.6.
- **`brake_torque_capacity(veh) -> F_axle_max_hw`** — brake SYSTEM
  (caliper/pad/rotor/MC) hardware torque-capacity cap, added 2026-09-23.
  See §7.7.

### 15.8 `postprocess/`

- **`plot_track(track, title_str, speed_kmh) -> fig`** — 2D plan-view
  track map, optionally a speed heat-map centerline.
- **`plot_telemetry(res, event_name)`** — 6-panel distance-based
  telemetry (speed, g's, throttle/brake, RPM, gear, axle loads).
- **`plot_gg_diagram(res, ggv, event_name)`** — achieved G-G scatter
  with the theoretical GGV boundary overlaid at sample speeds.
- **`plot_balance(ggv, veh) -> fig`** — the handling-balance diagnostic
  plot (front grip share vs. weight share, and the balance indicator).
  See §7.3.
- **`plot_tornado(results, t_base, opts) -> fig`** — the sensitivity
  sweep's ranked tornado chart. See §13.4.
- **`animate_lap(track, res, veh, save_path, opts)`** — renders an MP4:
  track map with a moving car icon + trail, live speed trace, live G-G
  scatter, and a text HUD.
- **`time_score_linear(T, Tmin, Tmax, range, floor) -> score`** /
  **`time_score_quadratic(...) -> score`** — the shared FSAE scoring
  formula shapes underlying every `points_*.m` function below. See §14.3.
- **`points_acceleration(res, bench) -> out`**,
  **`points_skidpad(res, bench) -> out`**,
  **`points_autocross(res, bench) -> out`**,
  **`points_endurance(res, n_completed, n_total, bench) -> out`** —
  per-event D.9-D.12 points scoring, `bench`-optional (same pattern as
  `efficiency_model.m`). Added 2026-09-23. See §14.3.
- **`fsae_total_score(scores) -> total`** — sums whichever of the 5
  event scores are available into an overall total (max 675), tracking
  which were excluded. Added 2026-09-23. See §14.3.
- **`getfield_or(s, field, default) -> val`**,
  **`score_str(score, max_score) -> s`** — small formatting/lookup
  helpers used by `main_FSAE_LTS.m`'s points-scoring printout.

### 15.9 Top level

- **`setup_paths()`** — adds every subfolder to the MATLAB path. Run
  once per session.
- **`main_FSAE_LTS.m`** — the numeric pipeline: build vehicle, build
  GGV, run all four track-based events + Efficiency, print a summary,
  make the core plots, save `results/FSAE_LTS_results.mat`.
- **`run_visualizer_demo.m`** — the visual pipeline: track maps +
  animations for the four fixed events, plus a procedural-regeneration
  demo (fresh Autocross seeds, a tighter Endurance layout).
- **`demo_LLTD_sweep.m`**, **`demo_racing_line.m`**,
  **`demo_differential.m`**, **`demo_sensitivity.m`**,
  **`demo_gps_import.m`** — the five feature demos, one per §6, §11,
  §9, §13, §12.3 respectively.

### 15.10 `gui/` (added 2026-09-23)

- **`LTS_GUI()`** — interactive `uifigure`-based front-end: parameter
  fields/dropdowns for mass/geometry, brakes, camber, and
  differential/launch settings, an event picker, an optional bench
  `Tmin` field, and a Run button. Displays lap time/Corrected
  Time/Score and a one-bar summary chart; an optional checkbox also
  pops up the existing `plot_track`/`plot_gg_diagram`/`plot_balance`
  windows unmodified. See §16.
- **`LTS_GUI_run(top_overrides, nested_overrides, event_name, bench) ->
  out`** — the UI-free simulation core `LTS_GUI.m` calls: builds the
  vehicle (top-level overrides via `build_vehicle`'s own mechanism,
  plus `nested_overrides.diff_type`/`.diff_torque_bias_ratio`/
  `.launch_rpm` applied directly to `veh.driveline`/`veh.engine` since
  `build_vehicle` can't reach nested fields), builds the GGV, runs the
  requested event, and scores it. Callable directly from the command
  line with no figure involved — see §16 for a worked example.

---

## 16. Common workflows / recipes

**"I just want a lap time for the current car."**
```matlab
setup_paths
veh = build_vehicle();
ggv = build_ggv(veh, 0:0.25:45);
tracks = tracks_fsae();
res = lap_sim(tracks.autocross_example, veh, ggv, 3);
res.lap_time
```

**"I changed the mass in `vehicle_params_default.m` — now what?"**
Nothing else needs to change. Just re-run `build_vehicle()` — it reads
the file fresh every call. If you're comparing to an *old* `veh`
struct you built earlier, remember it is now stale; build a new one.

**"I want to compare two setups side by side."**
```matlab
veh_A = build_vehicle('LLTD_front', 0.45);
veh_B = build_vehicle('LLTD_front', 0.55);
ggv_A = build_ggv(veh_A, 0:0.25:45);
ggv_B = build_ggv(veh_B, 0:0.25:45);
res_A = lap_sim(track, veh_A, ggv_A, 3);
res_B = lap_sim(track, veh_B, ggv_B, 3);
res_A.lap_time - res_B.lap_time
```
(This is exactly what `demo_LLTD_sweep.m`, `demo_differential.m`, and
`sensitivity_sweep.m` all do, just automated over a list.)

**"I want to test on a track that doesn't exist yet."**
```matlab
track = generate_procedural_track('autocross', struct('seed', 123, ...
    'n_waypoints', 12, 'target_length_m', 750));
```
Pass the same `seed` again any time to get the *exact* same track back
— useful for A/B vehicle comparisons where you want the track held
constant.

**"I have a real GPS log from testing or a competition."**
```matlab
[track, info] = import_gps_track('my_log.csv', struct('format', 'lonlat', 'width_m', 3.5));
res = lap_sim(track, veh, ggv, 3);
```
See `demo_gps_import.m` for a full worked example including the
synthetic validation approach (§12.3).

**"I want the best possible line, not just the centerline."**
```matlab
[track_opt, info] = optimize_racing_line(track, veh);
res = lap_sim(track_opt, veh, ggv, 3);   % same call, different track struct
```

**"Which of my design choices should I actually spend time on?"**
```matlab
params(1) = struct('name','Car mass (kg)', 'field','mass_car', 'delta_frac',0.10, 'delta_abs',[]);
params(2) = struct('name','Tire peak mu',  'field','tire.muy0','delta_frac',0.08, 'delta_abs',[]);
% ... add more (see demo_sensitivity.m for an 11-parameter example)
[results, t_base] = sensitivity_sweep(track, params);
plot_tornado(results, t_base);
```

**"I want to see it, not just read numbers."**
```matlab
plot_track(track, 'My Track', res.V*3.6);   % speed heat-map track map
plot_telemetry(res, 'My Event');            % 6-panel distance telemetry
plot_gg_diagram(res, ggv, 'My Event');      % achieved vs. theoretical G-G
animate_lap(track, res, veh, 'results/my_lap.mp4');   % rendered video
```

**"I don't want to edit .m files to try a change."** (added 2026-09-23)
```matlab
LTS_GUI
```
Opens an interactive window (`gui/LTS_GUI.m`) with numeric fields/
dropdowns for the highest-impact vehicle/setup parameters (mass, CG
height, roll-centre heights, `LLTD_front`, brake bias and hardware,
static camber, differential type/TBR, launch RPM), an event picker, an
optional Tmin field for a real points Score, and a Run button. Results
(lap time, top speed, Corrected Time/Score) print in the window; check
"Detail plots" to also pop up the existing G-G diagram / track map /
handling-balance plots. Every parameter left at its default reproduces
the normal `build_vehicle()` default exactly — this is a convenience
layer on top of the existing pipeline, not a separate code path. The
actual simulation call is factored into `gui/LTS_GUI_run.m`, which has
no UI code and can be called directly from the command line the same
way as any other function here (useful for scripting a batch of
GUI-equivalent runs without opening a window):
```matlab
out = LTS_GUI_run(struct('LLTD_front', 0.55), struct('diff_type','lsd'), ...
    'Skidpad', struct('Tmin', 4.3));
out.res.lap_time, out.pts.Score
```

**"I want to compare a 10" vs. 13" wheel/tire choice."** (added 2026-09-23,
part 7) This tool has exactly ONE lever for wheel size: `wheel_radius`
(loaded radius, m). It feeds two places: `driveline/gear_total_ratio.m`'s
`total_ratio = primary_reduction*gear_ratios(gear)*final_drive` chain
(wheel speed at a given RPM scales with `wheel_radius`), and
`sim/brake_torque_capacity.m` (rotor/caliper packaging headroom is a
separate, already-modeled `brake_rotor_diam_in` field, but the wheel's
INSIDE diameter is what physically constrains how big a rotor can fit —
this tool doesn't check that constraint automatically, so check it by
hand against the candidate wheel's real inside clearance). A smaller
wheel/tire's other classic real-world benefit — less unsprung mass and
rotational inertia, which helps mechanical grip over bumps and
transient response — has NO model to plug into here at all: this is a
quasi-steady-state point-mass solver with no suspension/road-input
dynamics anywhere, so that part of the decision has to be made from
outside this tool (or via `FSAE_Suspension_Sim`, if that project grows
a transient layer). If separate tire compounds are used per wheel size
(a real consideration — 10" and 13" FSAE slicks are typically different
Hoosier compounds, e.g. R20 vs. R60A, not just different sizes of the
same rubber), that difference needs its OWN `tires/tire_params_default.m`
Pacejka coefficients per candidate — this tool cannot infer a compound
difference from wheel diameter alone. Practical recipe: run the
GUI (or `LTS_GUI_run`) once per candidate with `wheel_radius` (and
`mass_car`, if the team has a real mass delta from the lighter/heavier
wheel-tire-brake package) changed, and — since re-gearing normally goes
hand-in-hand with a wheel-size change — usually `final_drive` too (see
the next recipe and the gear-selection finding in §18).

**"I want to change the gearing (final drive, primary reduction, or the
full gear-ratio set)."** (added 2026-09-23, part 7) Three ways, in order
of convenience:
1. **GUI**: the "Driveline / engine" section now has "Final drive
   ratio", "Primary reduction", and "Gear ratios (1st..Nth, comma-sep)"
   fields (`gui/LTS_GUI.m`) — edit and click Run, no MATLAB code needed.
2. **Command line / scripting**, via `LTS_GUI_run`'s `nested_overrides`:
   ```matlab
   nested = struct('final_drive', 3.20, 'gear_ratios', [2.750 2.000 1.632 1.381 1.208 1.083]);
   out = LTS_GUI_run(struct(), nested, 'Autocross', []);
   ```
   (this is exactly the mechanism used to produce the `final_drive`
   sweep numbers in §18's gear-selection finding.)
3. **Permanent default change**: edit `dl.final_drive`/`dl.primary_reduction`/
   `dl.gear_ratios`/`dl.driveline_efficiency` directly in
   `driveline/driveline_params_default.m` — every future `build_vehicle()`
   call then picks it up with no override needed.
Whichever path is used, keep `wheel_radius` in the same override set
when it's also changing (both feed the same `total_ratio` chain) —
see the previous recipe.

---

## 17. FSAE rule citations used in this codebase

All citations are to **Formula SAE Rules 2027, Version 1.0** (1 Sept
2026).

| Rule | What it specifies | Where it's used in code |
|---|---|---|
| V.1.2 | Minimum wheelbase, 1525 mm | `build_vehicle.m` warning check; `vehicle_params_default.m` (1.530 m, derived from `equations.txt`) |
| V.1.3.2 | Smaller track >= 75% of larger | `build_vehicle.m` warning check; defaults give 94.3% |
| V.4.1 | Minimum wheel diameter, 203.2 mm (8.0") | Referenced in `vehicle_params_default.m`'s wheel radius comment |
| IC.1.1.1.b | Max displacement, 710 cc | `build_vehicle.m` warning check; CBR600RR is 599 cc |
| IC.2.4.1 | Single circular restrictor, all engine airflow through it | `engine/restrictor_model.m` docstring |
| IC.2.4.2.a | Restrictor sequence (throttle body -> restrictor -> engine, NA) | `engine/restrictor_model.m` docstring |
| IC.2.4.3.a/.b | Max restrictor diameter: 20.0 mm gasoline, 19.0 mm E85 | `engine_params_default.m` (`restrictor_d_mm`), `restrictor_model.m` |
| IC.2.4.5 | Restricting cross-section must be fixed/non-movable | `engine/restrictor_model.m` docstring (single fixed-geometry throat, no variable-geometry logic anywhere in this model) |
| D.9 / D.9.1.1 | Acceleration: 75 m straight | `track/tracks_fsae.m` (`tracks.accel`) |
| D.10 / D.10.1.1 | Skidpad: inner dia 15.25 m, outer dia 21.25 m, 3.0 m driving path | `tracks_fsae.m` (`R_skidpad = (15.25+21.25)/4 = 9.125 m`) |
| D.11 / D.11.1.1 | Autocross envelope: turns 23-45 m dia, hairpin >=9 m OD, min width 3.5 m, ~0.80 km/run | `tracks_fsae.m` illustrative layout; `track_gen_params_default.m` Autocross defaults |
| D.12 / D.12.2.1-2 | Endurance: ~22 km total, turns 30-54 m dia, hairpin >=9 m OD, min width 4.5 m | `tracks_fsae.m`; `endurance_laps_for_distance.m`; `track_gen_params_default.m` Endurance defaults |
| D.13.4.1 | CO2 conversion factors: gasoline 2.31 kg/L, E85 1.65 kg/L | `engine_params_default.m`; `efficiency_model.m` |
| D.13.4.4-6 | Efficiency Factor and Score formulas | `efficiency_model.m` |
| D.9.2.3.c/d | Acceleration timing starts/ends at the start/finish line (no reaction-time signal) | `postprocess/points_acceleration.m` docstring (why no reaction-time term is modeled) |
| D.9.3.1-2, D.9.4.1-3 | Acceleration DOO/OC penalties and scoring formula | `postprocess/points_acceleration.m` |
| D.10.1.1, D.10.2.3, D.10.3.1-2, D.10.4.1-3 | Skidpad course, lap timing sequence, penalties, scoring formula | `track/tracks_fsae.m`; `postprocess/points_skidpad.m` |
| D.11.3.1-2, D.11.4.1-3 | Autocross DOO/OC penalties (OC = +20 s, NOT a DNF) and scoring formula | `postprocess/points_autocross.m` |
| D.12.5.1-3 | Endurance Corrected Time, Tmax, Time Score (no additive floor), Laps Score (up to 25 pts, interpolation formula NOT given in rules text -- flagged assumption) | `postprocess/points_endurance.m` |

Two corrections made while writing this document, worth noting:
`engine_params_default.m`'s comment previously cited the restrictor
rule as "IC.7"; the correct current citation (verified directly against
the FSAE Rules 2027 V1.0 PDF) is **IC.2.4** (IC.7 is actually Exhaust
and Noise Control). Also worth double-checking periodically: rule
numbers can shift between rule-book revisions, so re-verify citations
here against whatever rules version is current for your competition
year.

---

## 18. Known simplifications and placeholders

**Modeling simplifications (apply to the whole tool, not fixable by
just changing a number):**

- No suspension travel, roll angle, or transient roll dynamics — load
  transfer is quasi-steady and instantaneous.
- Single effective CG height is still used for LONGITUDINAL transfer (no
  separate pitch-centre split). LATERAL transfer now supports separate
  front/rear roll-centre heights (added 2026-09-23, §6.3a) — opt-in via
  `roll_center_height_front_m`/`_rear_m`, defaulting to 0 (= old,
  100%-elastic behavior) — but the elastic term still uses total mass
  rather than a true sprung-mass-only split, since this codebase does
  not model sprung/unsprung mass anywhere.
- Friction-ellipse coupling (longitudinal vs. lateral grip) is applied
  once at the vehicle/axle level, not per individual tire.
- The racing-line optimizer minimizes curvature, not lap time directly
  (§11.7) — a true minimum-time line also needs braking-zone placement
  and traction-circle coupling.
- The differential model is a static torque-bias relationship — no
  preload breakaway, ramp-angle-dependent lockup, or the extra tire
  scrub/understeer a locked or aggressive LSD adds while actually
  turning.
- Braking is still a quasi-steady peak-grip model with no lockup/ABS
  dynamics or thermal fade — `brake_bias_front` (§13.3) now caps
  achievable deceleration by whichever axle reaches its own tire limit
  first under a fixed proportioning ratio, but doesn't model an actual
  lockup event or a driver modulating pedal pressure through one.
- AWD treats front/rear differentials independently — no center-diff or
  torque-split-by-axle model.
- `import_gps_track.m` cannot recover track width or elevation/banking
  from a single-line GPS trace (§12.3) — width is a flat user-supplied
  assumption, elevation is not modeled anywhere in this codebase.
- No thermal or tire-degradation modeling — every lap is simulated as
  if tires and brakes are at a constant, ideal operating temperature
  throughout.
- Launch model (added 2026-09-23, §8.4) holds a fixed RPM via clutch
  slip below the synchronization speed, but does not model clutch
  torque *capacity* (assumed sufficient) or wheelspin beyond what the
  existing tire-grip cap already enforces — no explicit slip-ratio
  dynamics during the launch phase itself.
- The restrictor model (rebuilt 2026-09-24, §8.1) has one genuine,
  physically-expected non-smoothness: a small kink in the
  torque-restriction ratio right at the RPM where the throat itself
  transitions from subsonic to sonic flow (~11,000 rpm on default
  parameters) — any choked-nozzle model has this, since the choked and
  unchoked mass-flow formulas match in VALUE but not in SLOPE at that
  boundary. It is roughly half the magnitude (peak-to-local-median
  second-difference ratio) of the old model's artificial min()-cutoff
  corner, and above that RPM delivered air flow (and hence the
  de-rating ratio's rate of change) saturates smoothly rather than
  hitting a hard ceiling.
- No unsprung-mass or rotational-inertia model exists anywhere in this
  codebase — a smaller wheel/tire's classic real-world benefit (less
  unsprung mass and rotational inertia -> better mechanical grip over
  bumps, quicker transient response) is NOT captured by this
  quasi-steady-state point-mass solver. See §16.1 (added 2026-09-23,
  part 7) for what a 10" vs. 13" wheel choice DOES and doesn't let this
  tool actually simulate.
- Gear selection (`driveline/wheel_force_at_speed.m`) searches ALL gears
  at every speed node and always uses whichever gives maximum thrust —
  there is no persistent shift-sequence state, no shift-time penalty,
  and no shift hysteresis. Verified 2026-09-23 (sweeping `final_drive`
  from 2.50 to 5.20 on the illustrative Autocross track, PRE-rebuild —
  see the track-geometry fix immediately below for why the absolute
  numbers here are now historical, though the finding itself still
  holds): lap time and top speed were essentially UNCHANGED (28.26-28.29
  s, 104.6-104.7 km/h) across that entire range — only the *gear-number
  label* used to cover a given speed shifts. At the stock CBR600RR ratio (`final_drive =
  2.687`, already noted below as the un-tuned reference value), the
  same lap time/top speed is reached using at most 3rd gear; at the
  current placeholder `final_drive = 4.00`, the identical performance
  is reached via gears up to 6th. So "the sim shows 6th gear" on the
  illustrative Autocross/Endurance tracks is a `final_drive`-placeholder
  labeling artifact, not a real physical requirement of those tracks —
  and because shifting is modeled as free and instantaneous, even the
  gear-6 usage that *does* show up (a real, non-trivial ~8-14% of track
  distance, not a one-node blip) overstates its real-world value versus
  what a rider's actual shift sequence would cost on a 45-77 m straight.
  This did NOT explain a separate, independently-verified finding from
  the same investigation: the ORIGINAL illustrative Autocross track's
  simulated average speed (~68.3 km/h) exceeded FSAE rule D.11.1.1's
  stated Autocross average-speed target (40-48 km/h) at every
  `final_drive` tested. Root-caused (2026-09-24, part 7 follow-up) to
  the TRACK, not the vehicle: a quick check of the tire/aero placeholder
  magnitudes (`tp.muy0=1.55`, `veh.aero.CL*A=2.2 m^2` — aero alone adds
  2.8%-20.3% to peak lateral g between 10-30 m/s) showed nothing so far
  outside a plausible competitive-FSAE range as to be the primary cause;
  the original track's corner diameters (mostly 36-44 m, near the TOP of
  D.11.1.1.c's 23-45 m legal range) and generous straight lengths (up to
  60 m) were the actual driver. `track/tracks_fsae.m`'s
  `autocross_example`/`endurance_example` were REBUILT (tighter turn
  diameters mostly at the legal minimum, added slalom/chicane sequences
  per D.11.1.1.e/f, shorter straights) with ZERO vehicle-physics changes
  — verified: Autocross now 47.2 km/h average (inside the 40-48 km/h
  target), 82.9 km/h top speed, max gear 5th (was 68.3 km/h / 104.7 km/h
  / 6th); Endurance (no explicit rule average-speed target was found,
  but the same generous-corner pattern was present, so the same fix was
  applied for consistency) now 53.7 km/h average, 89.9 km/h top speed
  (was 75.8 km/h / 114.5 km/h). See `track/tracks_fsae.m`'s header
  comment for the full before/after numbers and rule citations.
- Camber sensitivity (added 2026-09-23, §5.5) is STATIC only — no
  camber gain from roll or suspension travel (needs kinematics data
  from the separate FSAE_Suspension_Sim project), and affects lateral
  grip only, not longitudinal.
- Aero ride-height/pitch sensitivity (added 2026-09-23, §7.8) uses
  longitudinal acceleration as a pitch-attitude proxy rather than a real
  ride-height/suspension-travel state (none exists in this codebase),
  and defaults to exactly 0 (off) since sign/magnitude are genuinely
  car-specific and unverifiable without real data.
- Brake system hardware cap (added 2026-09-23, §7.7) assumes identical
  caliper/pad/rotor hardware front and rear, and does not model brake
  fade/thermal derating over a run.
- FSAE points scoring (added 2026-09-23, §14.3) needs a `bench` struct
  of real competition benchmark values (the field's best time) that no
  simulation of your own car alone can supply — every `points_*.m`
  function returns everything computable without it and leaves `Score`
  empty otherwise. Endurance's Laps Score interpolation is an explicit,
  flagged ASSUMPTION (linear in laps completed) — the rules text does
  not give the real formula.

**Placeholder values the team still needs to supply (not derivable from
rules or CAD alone):**

- Car mass, CG height, weight distribution, yaw inertia, brake bias —
  `vehicle/vehicle_params_default.m`.
- `LLTD_front` (front/rear roll-stiffness distribution) — placeholder
  0.50 until springs/anti-roll-bars are sized; re-run
  `demo_LLTD_sweep.m` the moment real numbers exist.
- `roll_center_height_front_m`/`_rear_m` — placeholder 0.0/0.0 m (=
  treat all lateral transfer as elastic, the original model's
  behavior); get real values from FSAE_Suspension_Sim's kinematics
  solve, see §6.3a.
- `overall_width_m` (bodywork envelope) — placeholder, refine once
  bodywork exists.
- `diff_type` / `diff_torque_bias_ratio` — placeholders in
  `driveline/driveline_params_default.m`; replace once real hardware is
  chosen/measured.
- Real Pacejka tire coefficients — `tires/tire_params_default.m` uses
  generic representative values (real TTC data is NDA'd, see §5.2).
- Real CBR600RR **restricted** dyno data — `engine_params_default.m`'s
  `dyno_restricted_csv_path` hook bypasses the restrictor model entirely
  when a file is present there; no such file ships by default. (The
  **unrestricted** curve, `dyno_csv_path`, IS real data by default as of
  2026-09-24 — see §8.1 — so this bullet now covers only the restricted
  side.) `engine/fit_restrictor_params.m` calibrates `beta` against
  `engine/cbr600rr_restricted_dyno_digitized.csv` in the meantime (valid
  4,200-9,600 rpm only).
- Restrictor breathing/friction parameters (added 2026-09-24,
  `engine_params_default.m`) — `ep.eta_rec` (diffuser recovery fraction,
  0.85), `ep.pulse_factor` (steady-flow capacity actually usable by a
  pulsating intake, 0.92), `ep.restrictor_Cd` (venturi discharge
  coefficient, 0.97), `ep.beta` (team's own intake/exhaust breathing
  relative to stock, 1.0), `ep.isfc_kg_per_kWh`/`ep.afr` (indicated
  specific fuel consumption / WOT air-fuel ratio, 0.245 / 12.8), and
  `ep.friction_fmep_a_bar`/`_b_bar_per_mps` (FMEP friction-torque model,
  0.40 / 0.06) are all placeholders — typical-literature or
  physically-reasonable defaults, not measured on this team's actual
  hardware. `beta` is the one a real restricted dyno pull calibrates
  most directly (see above); the rest need either a real restricted
  pull across a wider RPM band to separate them, or independent
  measurement (e.g. `eta_rec`/`restrictor_Cd` from the team's own
  restrictor/diffuser geometry).
- Final drive ratio / gearing — placeholder in
  `driveline/driveline_params_default.m` (`final_drive = 4.00`, vs. the
  stock CBR600RR's own `2.687`). See the gear-selection bullet above:
  this placeholder's main verified effect is WHICH gear number the
  solver reports at a given speed, not lap time or top speed, so it is
  safe to leave alone for lap-time work but should be replaced with a
  real target once the team picks a final sprocket/chain (and revisited
  together with `wheel_radius` — see §16's GUI tooltip on that field —
  since both feed the same `total_ratio` chain in
  `driveline/gear_total_ratio.m`).
- BSFC map — `engine_params_default.m` uses a constant placeholder.
- Real Autocross/Endurance track layouts — no official one is published
  (§12.1); use the procedural generator, the illustrative examples, or
  `import_gps_track.m` with a real logged trace the moment one is
  collected.
- Static camber (`static_camber_front_deg`/`_rear_deg`) and the camber-
  thrust coefficient (`camber_stiffness_per_deg`) — `vehicle_params_default.m`
  / `tire_params_default.m`, generic placeholders, see §5.5.
- Brake system spec (`brake_pedal_force_max_N`, `brake_pedal_ratio`,
  `brake_MC_bore_in`, `brake_pad_mu`, `brake_rotor_diam_in`,
  `brake_rotor_eff_radius_frac`) — `vehicle_params_default.m`, see §7.7.
  Only the caliper piston area (real Wilwood GP200 data) is verified
  real hardware; the rest are placeholders.
- `ep.launch_rpm` — as of 2026-09-24 this is computed **automatically**
  by default (`ep.launch_rpm_auto = true`, see §8.4) as the peak of
  whatever restricted-torque curve `veh.engine`'s current parameters
  produce, so it is no longer itself a placeholder in the normal case;
  it only reverts to a fixed placeholder value if you explicitly set
  `ep.launch_rpm_auto = false`.
- Aero pitch-sensitivity coefficients (`pitch_sensitivity_CL_per_g`/
  `_CD_per_g`, `aero_params_default.m`) — default to exactly 0 (off);
  see §7.8 for why a nonzero default would be unverifiable.
- Competition `bench` data (Tmin per event, CO2min, EfficiencyFactor_max)
  for the points-scoring layer (§14.3) — fundamentally cannot be
  derived from simulating your own car; supply real numbers once you
  have them, or an assumed/target value for design-stage what-if study.

---

## 19. Troubleshooting

**`build_ggv` argument order.** The function signature is
`build_ggv(veh, V_grid)` — vehicle struct first, speed grid second.
Swapping them (`build_ggv(V_grid, veh)`) makes MATLAB try to index
field access (`.aero`, `.tire`, etc.) on a plain numeric vector and
fail immediately. This exact mistake was present in
`run_visualizer_demo.m` and was found and fixed while writing this
document (2026-09-21) — if you ever see an error like
`"Unrecognized field name"` or `"Invalid data type"` immediately inside
`build_ggv.m`, check the call site's argument order first.

**Mutating a `veh` struct's top-level fields after building it doesn't
do what you'd expect.** `build_vehicle.m` computes `mass_total` and the
static axle loads (`Fz_front_static`, `Fz_rear_static`) **once**, at
build time, from whatever `mass_car`/`mass_driver`/`weight_dist_front`
were at that moment. If you do `veh.mass_car = 200;` on an
already-built struct, `veh.mass_total` does **not** update — every
downstream calculation keeps using the old (now-wrong) mass. **Always
go back through `build_vehicle(...)` with the override** rather than
poking a built struct's fields directly (this is exactly the bug §13.2
documents in detail, for the sensitivity-sweep tool specifically, but
the same trap applies anywhere in your own scripts too).

**A parameter shows exactly zero sensitivity/effect.** Before assuming
that's correct, check: (1) is the field actually *read* anywhere
downstream (grep the codebase for it — every top-level `veh` field is
consumed somewhere as of 2026-09-22; `brake_bias_front` was the one
historical example that wasn't, fixed in §13.3), and (2) if it's a
top-level `veh` field, was the perturbed vehicle built via
`build_vehicle(field, value)` rather than direct struct mutation
(§13.2)? A hard zero in *both* perturbation directions on a parameter
with an obvious physical mechanism is more often a test-setup bug than
a genuine finding.

**`interp1: Sample points must be unique.`** Usually means two
consecutive points in a track-building or resampling pipeline coincided
exactly — this happened once in `import_gps_track.m`'s loop-closure
logic (§12.3) when the wrap-around point was placed at exactly the same
distance as the last real point. If you extend the track-building code
yourself and hit this, look for a place where a "closing" or
"wrap-around" distance was computed as *equal to* rather than *strictly
greater than* the preceding node's cumulative distance.

**A `MATLAB__evaluate_matlab_code` / `run_matlab_file` tool call times
out after 60 s, but the computation is still running.** This is a
tool-transport limitation, not a MATLAB crash — long GGV/sensitivity
sweeps routinely take longer than 60 s of wall-clock time. Wait, then
poll with a trivial command (e.g. `disp('poll'); who`) to check whether
the expected result variables now exist in the workspace, and read them
directly rather than re-running the original (already-executing) call.

**Procedural or GPS-imported tracks look "spiky" or have implausible
tight corners.** Check `min_radius_m` (procedural:
`track_gen_params_default.m`; GPS import: `import_gps_track.m`'s
`opts.min_radius_m`) — it's a hard safety clamp, not a smoothing
strength; if it's set too loose, genuine noise (or, for a real GPS
trace, real position jitter) can survive into the curvature signal as
unphysical spikes. Increasing `smoothing_window_m` (or, for GPS,
`position_smoothing_m`) addresses noise *before* curvature is derived;
`min_radius_m` is the backstop after that.
