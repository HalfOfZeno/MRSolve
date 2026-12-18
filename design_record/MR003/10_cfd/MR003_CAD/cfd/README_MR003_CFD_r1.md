# MR003 CFD geometry r1: mesh-ready simplified car (22 Nov 2026)

Midnight Racing, RIT Dubai, FS 2027.

**What this is:** a simplified external-aero model of MR003 for the aero team's CFD. It holds 21 components, each one closed, watertight, 2-manifold STL with no self-intersections. Every component was checked with manifold3d and trimesh; the counts are in `MR003_CFD_r1_parts.json`.

**Overlaps between components are intentional.** Frame tubes cross the bodywork, and the links run through the bodywork openings. They are meant for a surface wrapper (Star-CCM+ wrapper, Fluent fault-tolerant meshing, or a snappyHexMesh-style approach). If you need one single watertight car, wrap or Boolean-union the components.

## 1. Frame, units, attitude
- **Units:** mm.
- **Car frame:** X rearward, Y left, Z up. Origin at the front-axle centre on the ground. **The ground plane is Z = 0.**
- **Attitude: car (d2) static ride height.**
  - The sprung parts are pitched nose-up by asin(10/1550) = 0.370° about the rear-axle ground line (X 1550, Z 0). That is the front static +10 mm of the ride-height package.
  - Wheels sit at the loaded radius 255.83 mm (tyre centre height).
  - As a result, the front-wing low point is Z 58.8 and the floor is Z 33.3 (T 2.2.1 requires at least 30).
- **Left-handed car frame.** These are not the SolidWorks `_rh` files: the `_rh` sources were mirrored back.

## 2. Components (`stl/MR003_CFD_r1_<NAME>.stl`)

| Name | Source (simplification) | Boundary condition suggestion |
|---|---|---|
| WHEEL_FL / FR / RL / RR | Hoosier 20.0×7.5-13 (43167) on a 13×8 rim: OD 20.6 in (523.2 mm), section 9.4 in (238.8 mm), tread 8.0 in (203.2 mm) [S]. Revolved profile; rim faces closed; flat contact patch at Z 0 (5.8 mm deflection) | rotating wall, ω = V / 0.2558 m |
| FRONT_WING | r4 at hole L (flap 28°), skirt +8 mm; 11 bodies unioned | wall |
| FW_MOUNTS | F1 arm r2 (7075) | wall |
| REAR_WING | r3.1 three-element plus endplates, hole M | wall |
| RW_SWAN_NECKS | S1 swan necks and pylons | wall |
| BODYWORK | Config A r1: nose, cockpit surround, sidepods, BA1 floor (11 mm overhang). Solids under 2 cm³ removed (fasteners, nuts) | wall |
| RAD_CORE_L / RAD_CORE_R | Config A cores, 330 × 350 × 32 mm, twin, in series | **porous zone** (see §4) |
| COOLING_SHROUDS_FAN | shrouds, ducts, tanks, SPAL 10 in puller (left) | wall; fan as a fan / momentum-source surface if wanted |
| DRIVER_95M | ANSUR II 95th-percentile male in pose B, helmet included | wall |
| SUSPENSION_LINKS | wishbones r1 and front tie rods (rod-end level) | wall |
| ACTUATION | F05C front and RR5 rear: pushrods, rockers, TTX25 dampers | wall |
| EXHAUST_H2 | 4-2-1 headers, tail, transverse muffler, shield | wall (thermal off) |
| INTAKE_PLENUM_R1 | plenum r1, runners, throttle body, Ø110 × 120 filter | wall |
| FRAME_TUBES | issued frame r6.3e as straight cylinders, node to node (82 members); hoops as chords | wall |
| ENGINE_ENVELOPE | convex hull of the CBR600RR solid | wall |
| DRIVETRAIN_ENVELOPE | convex hull of the diff, sprockets, carrier and half-shafts | wall |

`MR003_CFD_r1_all_parts_preview.stl` concatenates every component, for viewing only. **Do not mesh it**: it has overlaps.

## 3. Suggested runs
- **Speeds:** 15 m/s (the mean autocross speed is about 56 km/h) and 25 m/s. Use a moving ground at V and rotating wheels.
- **Baseline:** static attitude, 0° yaw, steer straight ahead.
- **Ride-height sweep:** pitch the sprung components about the rear axle line to reach front ride height −20 / −10 / 0 / +10 mm relative to this file, rear 0 / ±10 mm. Do not move the wheels. The MRSolve aero map is built on hF / hR, so these points map directly.
- **Yaw:** 3° and 6° once the baseline is validated.
- **Report:**
  - ClA and CdA (force / q, reference area 1 m²);
  - front-axle share of downforce (CoP) and the pitching moment about the front-axle ground point;
  - per-component forces;
  - radiator core mass flow.

## 4. Radiator porous zones
Core faces are 330 × 350 mm, 32 mm deep. The two cores are in series on the coolant side and separate on the air side.

What MRSolve assumes for comparison: pod inlet 0.0693 m² per side, exit 0.056 m², cooling-drag CdA 0.0507 m², heat rejection 25.17 kW on the 9-course average [C, MRSolve e059 / rad_AB_r1]. The core loss coefficients (Darcy and inertial) are **not** in hand. Take them from the core supplier's ΔP–velocity curve, or use a published double-pass automotive core curve and state which one.

## 5. MRSolve low-order comparison (for validation, not truth)
- Car (d2), vortex-lattice map with the BA1 body-aero model, static: ClA ≈ 7.89, CdA ≈ 2.13, CoP (front share) ≈ 0.44 at the map reference before the skirt raise [C, low fidelity; r4score / e133].
- The skirt raise costs a few percent of front-wing ClA [A].
- Expect CFD to land lower on ClA: the map has no separation, tyre wake or interference terms.

## 6. Known simplifications
- Uprights, hubs, brakes and wheel spokes are not modelled; the wheels are closed discs. Steering parts are inside the bodywork.
- The engine and drivetrain are convex envelopes, so they overfill the engine bay and underbody near the diff. Use the real STEP if the rear diffuser and engine-bay flow matter.
- Bodywork fastener holes and small mount cut-outs stay; the wrapper closes them.
- Front-wing edge beads, flap inserts and hard blocks are not modelled (concept CAD).
- Suspension links are not re-solved for the 10 mm front lift: they pitch with the body, up to about 10 mm of offset at the outboard joints.

## 7. Files
- `stl/`: 21 component STLs (binary, mm).
- `MR003_CFD_r1_parts.json`: per-part watertight flag, face count, volume and bounds.
- `MR003_CFD_r1_preview_*.png`: iso, side and front views.
- `build_cfd.py`: the generator, so the set can be rebuilt when parts change.
