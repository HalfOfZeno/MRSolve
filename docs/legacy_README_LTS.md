# FSAE Lap Time Simulation (LTS) — CBR600RR

A MATLAB lap time simulator for Formula SAE, built from scratch in the
architecture pioneered by the open-source **OpenLAP / OpenTRACK / OpenVEHICLE**
suite ([mc12027/OpenLAP-Lap-Time-Simulator](https://github.com/mc12027/OpenLAP-Lap-Time-Simulator)),
but re-implemented natively for this project so the vehicle model, tire
model, restrictor physics and event scoring are wired directly to the
**FSAE Rules 2027 V0 DRAFT** and to a **Honda CBR600RR (2006)** powertrain.

## Theory / Method

Quasi-Steady-State (QSS) point-mass vehicle model:

1. **G-G-V envelope** (`sim/build_ggv.m`): for a grid of speeds, balance
   tire grip (Pacejka Magic Formula peak force, load-sensitive) against
   aero downforce and engine/traction limits to get `ay_max(V)`,
   `ax_accel_max(V)`, `ax_brake_max(V)`.
2. **Corner apex speeds** (`sim/apex_speeds.m`): solve `ay_max(V) = V^2 * kappa(s)`
   at every track node.
3. **Backward integration** (`sim/backward_integration.m`): from every
   node, integrate backward under max braking (friction-ellipse-coupled
   with cornering) to find the max speed you could have carried in.
4. **Forward integration** (`sim/forward_integration.m`): from every
   node, integrate forward under max traction/engine thrust (again
   friction-ellipse-coupled with cornering).
5. **Envelope coupling**: the final trace is `V(s) = min(cornering limit,
   backward-braking limit, forward-traction limit)` — steps 3-4 apply this
   min as they go, so no separate step is needed.

This two-pass "sweep the whole track backward, then forward" formulation
is mathematically equivalent to running per-apex backward/forward
integration (as literally described in the project brief) and is exactly
how OpenLAP's own solver works — it's just more efficient to implement as
one global backward sweep + one global forward sweep, iterated a few
times around closed circuits for a self-consistent start/finish speed.

## Powertrain: CBR600RR + FSAE intake restrictor

`engine/` builds a **physically-derived restricted torque curve**, not
just a flat de-rating multiplier:

- `cbr600rr_torque_unrestricted.m` — the stock curve (peak 64 N·m @ 11,000
  rpm, 87 kW/117 hp @ 13,000 rpm, per published Honda figures), or your own
  dyno CSV if you drop one at `engine/cbr600rr_dyno.csv`.
- `restrictor_model.m` — models the mandatory single circular restrictor
  (rule IC.2.4, 20.0 mm gasoline / 19.0 mm E85) as **choked compressible
  flow** through the throat, giving a fixed max air mass flow
  `mdot_max` regardless of RPM, versus the engine's own 4-stroke breathing
  demand `mdot_demand(RPM) = VE * rho_amb * Vd * RPM/120`.
- `engine_torque_restricted.m` — `T_restricted(RPM) = T_unrestricted(RPM) *
  min(1, mdot_max/mdot_demand(RPM))`.

The one knob you should calibrate once you dyno the restricted engine is
`ep.restrictor_Cd_eff` in `engine/engine_params_default.m` — it lumps the
ideal choked-flow discharge coefficient together with real losses from
the engine's pulsating (non-steady) intake flow.

## Tires: Pacejka Magic Formula

`tires/pacejka_fy.m` / `pacejka_fx.m` implement the standard Magic
Formula `y = D sin(C atan(Bx - E(Bx - atan(Bx))))` with load-sensitive
peak friction `D = mu(Fz)*Fz`. **The coefficients in
`tire_params_default.m` are generic placeholders**, not real Hoosier
data — actual FSAE Tire Test Consortium (TTC) data is under NDA and its
axes are legally required to be de-identified in any public work, so it
cannot be shipped here. Replace them with your own TTC fit when you have
tire access.

## What's a placeholder vs. what's rules-derived

| Rules-derived (cite-able)                          | Team-supplied placeholder            |
|-----------------------------------------------------|---------------------------------------|
| 710 cc displacement cap (IC.1.1.1.b)                | Car mass, CG height, weight dist.      |
| 20.0/19.0 mm restrictor (IC.2.4.3)                   | Track width, wheelbase (>=1525mm min)  |
| Min wheelbase 1525 mm (V.1.2)                        | Aero CL/CD/frontal area                |
| Track ratio >=75% (V.1.3.2)                          | Tire Pacejka coefficients              |
| Min wheel dia 203.2 mm (V.4.1)                       | Final drive ratio (chain sprocket)     |
| Event geometry: 75 m accel (D.9), skidpad R=9.125m  | Autocross/Endurance exact layout       |
| (D.10), Autocross/Endurance envelopes (D.11/D.12)   | (only the ENVELOPE is fixed by rules)  |
| Efficiency CO2 factors, D.13.4.1/D.13.4.5            | BSFC map                               |

Update `vehicle/vehicle_params_default.m`, `aero/aero_params_default.m`,
`driveline/driveline_params_default.m`, and `tires/tire_params_default.m`
as your design matures — every other file reads from these, nothing is
hardcoded elsewhere.

## Running it

```matlab
setup_paths           % adds every subfolder to the MATLAB path
main_FSAE_LTS         % runs all 4 dynamic-event tracks + Efficiency + plots
```

Outputs: console summary (lap times, top speeds, restricted vs.
unrestricted power), distance-based telemetry plots (speed, g's,
throttle/brake proxy, RPM, gear, axle loads), a G-G scatter with the
theoretical GGV boundary overlaid, and `results/FSAE_LTS_results.mat`.

## Known simplifications (by design, given the QSS point-mass brief)

- **No lateral load transfer** (needs a 2-track/roll model, not a point
  mass) — only longitudinal (accel/braking) load transfer is modeled.
  Left/right wheel loads are reported as half the axle load.
- **Throttle/brake % are a proxy** (`achieved ax / max available ax`),
  not a literal pedal position, since the QSS solver works in the
  acceleration domain directly.
- **Autocross/Endurance layouts are illustrative examples** built to the
  rulebook's geometric envelope (D.11.1.1 / D.12.2.2) — swap in a real
  digitized track (`track/build_track.m` accepts any straight/corner
  segment list; extending it to import raw XY/curvature data, like
  OpenTRACK's "data" mode, is a natural next step).
- **Efficiency scoring** needs competition-wide benchmark values
  (Tmin, CO2min, EfficiencyFactor_max from OTHER teams) to get the final
  D.13.4.6 0-100 score — `sim/efficiency_model.m` computes everything
  that's derivable from your own simulation alone (fuel burn, CO2 mass,
  your own Efficiency Factor) and accepts a `bench` struct to finish the
  score once you have real competition numbers.

## References

- OpenLAP / OpenTRACK / OpenVEHICLE / OpenDRAG:
  https://github.com/mc12027/OpenLAP-Lap-Time-Simulator
- Honda CBR600RR (2006, PC37/PC37A) specs: manufacturer claims / Wikipedia
- FSAE Rules 2027 V0 DRAFT (project doc): sections D (Dynamic Events),
  IC (Internal Combustion), V (Vehicle), T.7 (Aero)
