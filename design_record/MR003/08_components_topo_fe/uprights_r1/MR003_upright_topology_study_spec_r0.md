# MR003 uprights: interfaces, design space and SOLIDWORKS 2025 Topology Study spec (r0, 20 Nov 2026)

Midnight Racing, RIT Dubai. Car MR003A (F04G + R05B, frame r6.3b). Rules: FS 2027 v1.0.
Car axes: origin at the front-axle centre on the ground, X rearward, Y left, Z up, mm. Everything below is the LEFT
corner. **The SolidWorks assembly uses the `_rh` copies: Y_sw = -Y_car.** Every coordinate and force is given in both
frames in the CSV files; the tables here quote the SolidWorks (`_sw`) frame where the SolidWorks agent needs it.
"dy" means mm inboard of the wheel plane.

Loads: Task A true-mass set (`MR003_upright_loads_by_case_r1.csv`, 310.58 kg). **Wheel (lead decision, 20 Nov): Keizer 13 in,
4×100, keep the hub.** The OZ part in the SolidWorks assembly is a visual stand-in only. The hub stays offset-agnostic
through a per-rim spacer.

**Revision r0b (20 Nov, lead decisions):**
- Keizer envelope r ≤ 154.
- Rear LBJ changed to COM-M10 / M10 10.9 (clevis bore 10.2, gap 31.5).
- Front steering arm integral with the upright, recorded as a basis change from D8.
- STEPs re-issued.

Labels used below: **[S]** sourced, **[D]** derived here, **[A]** assumption.

---

## 1. Interfaces per corner

The full list with positions, axes, sizes and fits is `MR003_upright_interfaces_r1.csv` (36 rows). The decisions and
the reasons behind them follow.

### 1.1 Hub, flange and the offset-agnostic approach

- **Decision: one fixed integral hub flange, the same on both axles, plus a hub-centric spacer family.**
  - Flange outboard face **HF0 at 10.0 mm outboard of the wheel plane**. The front pilot already reaches that far.
  - Flange: OD 120 mm, 7 mm thick, 7075-T6.
  - Studs: 4 × M12×1.5 class 10.9, solid steel (T 2.6.2), pressed in on PCD 100 at 45°.
  - Pilot: Ø56 g6, matching the Keizer Slepen 4×100 centre bore of 56.0 mm.
- **Spacer family** for a rim whose mounting face lies X mm outboard of the wheel plane: spacer thickness t = X - 10.
  - Range: X = 10 to 40 mm, so t = 0 to 30 mm.
  - Standard thicknesses 4 / 8 / 12 / 16 / 20 / 25 / 30 mm, plus 0.5 / 1.0 mm shims.
  - **Per-rim spacer:** for the Keizer split and centre that is bought, measure X on the Keizer CAD and fit
    t = X - 10. For scale, the OZ stand-in sits at X = 22.1, which would need 12 mm.
  - Spacer: 7075-T6, hard-anodised, hub-centric (Ø56 pilot spigot on the wheel side, Ø56 bore on the hub side), four
    Ø13 clearance holes. The wheel studs pass through it.
  - Stud protrusion needed: t + rim pad thickness + 1.25 d (15 mm) + 2 full threads. For t above 15 mm, use stepped
    studs or a bolted stud-adapter.
- **Why fixed flange plus spacers** rather than a family of hubs:
  - one machined hub per axle;
  - the bearing, disc and caliper stack does not move with the rim choice;
  - the flange root stays at the shortest overhang (the hub journal bending in basis 4.3 is set by the outer bearing to
    contact patch distance, not by the flange);
  - a spacer adds one clamped joint. The friction check is unchanged: studs 54.8 kN preload each, μ 0.15 on 50 mm
    gives slip torque 1645 N m against 693 N m of brake torque (factor 2.37).
- **Lower limit of the range.** No rim with X under about 8 to 10 mm can be used with this brake package, whatever the
  hub. The GP200 outboard end sits at the wheel plane (dy -0.05 [D] from the vendor STEP), and the rim's spoke and
  centre region needs room behind the mounting face. That limit is set by the disc / caliper plane, not by the hub.
- **Clearance check across the range** (in SolidWorks, with the Keizer CAD of the chosen split and centre; the OZ stand-in is not the wheel). For X = 10, 22.1 and
  40:
  1. GP200 to the barrel and to the spokes ≥ 5 mm (T 2.6.4). Keizer shell r 159.0 against GP200 r 142.8 gives 16.2 mm
     radially (basis F7). Check the axial room to the Keizer centre and the rim-half bolts in the Keizer CAD.
  2. Upright, bracket and tie-rod end to the barrel ≥ 5 mm over the full steering and travel sweep.
  3. Lug-nut socket clearance at the spokes.
  4. The tyre stays centred on the wheel plane. This fixes which rim offsets are allowed for a given spacer.
- Disc: 10 in (254 × 6.35), floating on a bell from the flange back face to the **disc plane at dy 35** (corners r0).
  Effective pad radius 108 mm **[A3]**.
- **Bearing retention.** Inner rings: hub shoulder (outboard), ground inner spacer, then a slotted lock nut with a tab
  washer (T 10.1.1, T 10.2.2). Outer rings: a central housing land. No circlips (T 10.2.3).

### 1.2 Wheel bearings: angular-contact pair, back to back, both axles

| | Front | Rear |
|---|---|---|
| Bearing **[S]** | 2 × SKF 71813 ACD/P4A (DGA universally matchable, light preload) | 2 × SKF 71816 ACD/P4A (DGA) |
| Size, d × D × B | 65 × 85 × 10 | 80 × 100 × 10 |
| C / C0 | 12.7 / 14.0 kN | 13.8 / 17.0 kN |
| Mass | 0.13 kg each | 0.15 kg each |
| Abutments | da min 68.2, Da max 81.8 | da min 83.2, Da max 96.8 |
| Centres (dy) | **5 / 40** (seats 0-10 and 35-45); land Ø80 | **10 / 60** (seats 5-15 and 55-65); land Ø95 |
| Effective spread **[D]** | 35 + 2 × (d + D)/4 × tan 25° = **70.0 mm** | 50 + 42 = **92.0 mm** |
| Worst static P0 (true-mass loads; caliper at 150° / 60°) | 6.73 kN (max lateral, outer), **s0 = 2.08** | 7.01 kN, **s0 = 2.43** |
| L10 if 100 % of the distance were at that peak | 6.7 Mrev ≈ 10 800 km | 7.6 Mrev ≈ 12 300 km |
| Fallback | 61813-2RS1 in the same seats (s0 ≈ 1.0 at 5/40: only with the seats moved back to 20/72, which brings back the clash) | none (two 61816 fail, basis F1) |

Ratings are from the SKF super-precision tables (copies on baa.vn). The 25° contact angle comes from the "AC" suffix
(listed by acorn-ind for the 71813 ACD/P4DGB pair).

**Why this choice**
1. **Packaging (fixes the 1.1 mm clash).** The swept front lower wishbone housing comes within r 45.3 mm of the axle
   between dy 46 and 78 [D, kinematic sweep]. A Ø85 bearing seat plus a 4 mm wall needs r 46.5, so no Ø85 seat may sit
   in that band. Moving the front pair to dy 5 / 40 puts both seats outboard of it. The angular-contact pair keeps the
   static factor at 2.08 despite the short 35 mm spacing, because its load centres lie 17.5 mm outside each bearing.
   A deep-groove pair at the same spacing would give s0 1.0.
2. **Stiffness and zero play.** A preloaded DB pair has no radial or axial internal clearance. That serves the camber
   compliance target (section 4) better than a 618-series deep-groove pair with CN clearance.
3. **Commonality.** The same family, mounting rules and preload method on both axles.

**Against:** open bearings. Seal them with V-rings on the hub shoulders and a labyrinth at the 3 mm gap between the
flange back face (dy -3) and the housing face (dy 0). Re-grease interval TBD. Cost is roughly 3 to 4 × a 618 pair
(estimate).

**Preload.** SKF light preload class A as matched (DGA). The inner spacer is ground to the same length as the housing
land, with the bearing set's built-in offset doing the preload. Check the drag torque after assembly. The preload value
was not read from SKF in this session (look up the product page before ordering). A light preload is overrun by the
2.4 kN peak thrust; the unloaded bearing then only loses stiffness, which is acceptable for a wheel bearing.

**Fits [A, verify against SKF / ISO 286]**
- The inner ring rotates against a load fixed in space, so it needs an interference fit: hub journal **k5** (Ø65 front,
  Ø80 rear, 7075-T6). Light alloy expands faster than steel, so this fit tightens when hot.
- The outer ring carries a stationary load in a 7075 housing. Specify **10 to 25 µm interference at 20 °C** (M6-class)
  and assemble with the housing heated.
  - Reason: 60 K of brake heat opens an Al bore by 85 × (23.6 - 11.7)e-6 × 60 ≈ 0.06 mm against the ring.
  - Add a bearing-retaining compound (Loctite 641 class). It is not a fastener-locking method, so T 10.2.1 does not
    apply.
- Seat surface Ra 0.8 µm. Coaxiality of the two seats 0.01 mm. Land faces perpendicular to the axis within 0.01 mm.

### 1.3 Ball joints (spherical bearings in the wishbones, clevises on the upright)

Clevis gap = 2 × [H/2 cos(θ + 1.5°) + R sin(θ + 1.5°)] + 2 × 1 mm. θ is the largest tilt of the wishbone housing
against the bolt axis over -30 to +30 mm of travel (with ±33.84 mm of rack at the front) [D, `ifc.py`].

| Joint | Centre, car (X, Y, Z) | Bolt | Housing tilt | Gap | Ears | Notes |
|---|---|---|---|---|---|---|
| F LBJ | -23.84, 562.40, 197.38 | vertical, **M10 10.9** | 5.7° | **31.5** | 2 × 6 mm, OD 4 d0, clipped where the arm legs sweep | COM-M10, H 25.4 / R 16 housing |
| F UBJ | -22.44, 535.80, 380.83 | vertical, M8 10.9, **on the shimmed bracket** | 6.0° | 21.5 | bracket 6 mm ears | COM-M8 |
| R LBJ | 1490.00, 541.00, 196.92 | vertical, **M10 10.9** (lead decision) | 5.3° | **31.5** | 2 × 6 mm, bore 10.2 H8, OD 40.8 | **COM-M10** (was COM-M8): the rear lower wishbone housing grows to OD 32 (as the front), a change for the corners owner; nut on top, spanner room only (housing above) |
| R UBJ | 1490.00, 515.06, 364.76 | vertical, M8 10.9 on the bracket | 6.0° | 21.5 | bracket | |

**Bolt bending in the wide lower clevises** (design load, loose stack, M = F/2 × (t/2 + g + b/4)) [D]:
- Front M10 at 8.37 kN: 650 MPa. That is 0.69 of class 10.9 (940 MPa) and fails class 8.8.
- Rear, now M10, at 5.68 kN: 441 MPa = **0.47** of class 10.9. It was 875 MPa (0.93) with M8.
- **So:** class 10.9 bolts, with hardened, clamped misalignment spacers, so the stack acts as a pin. **Rear changed to
  COM-M10 / M10 (lead decision).**
- Upper joints (gap 21.5): 0.52 front, 0.40 rear. Fine.

**Upper joint on a bolted bracket with camber shims (keeps basis D8 shims).** Pad face on the upright, normal along
-Y_car:
- Pad face at dy **62.20 (front) / 62.94 (rear)**.
- 50 × 48 mm pad, 2 × M8 10.9 into steel thread inserts.
- Shim stack 2 mm nominal, U-slotted. Camber: 3.24 mm per degree front, 2.96 mm per degree rear.
- The friction capacity of 2 × 22.8 kN preload × μ 0.2 = 9.1 kN covers the 4.55 kN design UBJ load in shear.

**Basis change from D8 (front), decided by the lead on 20 Nov: "Integral arm".** The steering arm (TRO clevis) is
integral with the upright; only the UBJ sits on the shim bracket.
- Gain: a direct, stiffer toe path, and a short bracket.
- Cost: toe must be reset after a camber change, as on the rear.
- The alternative (TRO on the bracket) needs a bracket about 110 mm long.

### 1.4 Tie-rod and toe-link clevis

- Aurora AB-M8T (LH) rod end, ball 12 mm. Gap **18 mm** (2 × 3 mm spacers). Ears 2 × 5 mm, M8 10.9.
- Bolt axis perpendicular to the mean link direction: front (-0.003, -0.071, 0.997), rear (0.013, -0.072, 0.997), car
  frame.
- Rod-end misalignment in the clevis over the sweep: 4.3° front, 5.4° rear, against an 18° limit.
- **FLAG (T 2.6.4).** The front TRO is at r 139.6 mm.
  - The rod-end head reaches about r 151 and the frozen clevis ears r 161.
  - Against the Keizer shell (r 159.0, so r 154 at 5 mm): the rod-end head is 8 mm inside the shell, so it fails the
    5 mm rule by 2 mm (basis F2).
  - The frozen ears cross the shell radius itself.
  - The SolidWorks agent is measuring the real rim. **The TRO point is left unchanged until that result is in.**
  - If it fails, TRO moves about 7 to 12 mm radially inward. That means re-solving F04G, which also bears on bump
    steer (F13).
  - The design space is clipped to r 154; the frozen ears are not.

### 1.5 Caliper mount (Wilwood GP200, 10 in disc)

- Lug mount, axial bolts (parallel to the wheel axis). Two holes Ø8.0 on **60.90 mm** centres, measured on the vendor
  STEP (the sheet says 2.38 in = 60.45).
- GP200 inboard mounting face (local x = 0) at **dy 71.95**.
- Bolt-hole centres at r 106.8 from the axle. Clock position (0° = top, measured toward the rear): **150° front, 60°
  rear** (basis 2.5: lower rear is best for front bearing loads; lower rear is blocked at the rear by the toe link).
- Upright lugs: Ø18 bosses, 12 mm thick, face flush with the caliper face (flatness 0.05, perpendicular to the axle
  0.05).
- Bolts: 5/16 in UNF or M8 class 10.9 with all-metal lock nuts or safety wire (T 10.2.1; no nylon near the disc).
  **Confirm the caliper hole thread on the part** (the STEP shows a plain Ø8.0).
- Pad removal corridor (radially outward, 25 mm) is kept free.
- Mount line 102.3 mm from the axle. That is 3.2 mm out from the sheet's 99.1: the vendor model touches a 254 mm disc
  at 99.1 (corners r0).

### 1.6 Pushrod, sensor and brake line

- Pushrod: on the lower wishbone (FPRO / RPRO), **not on the upright**. It appears only as a swept keep-out.
- Wheel-speed sensor boss **[A: sensor part TBD]**: radial M12×1 boss with jam nut.
  - Front: at dy 52, top (0°), tip at r 42. Trigger = slotted flange on the hub nut.
  - Rear: at dy 75, clock 330°, tip at r 44. Trigger = teeth on the tripod-housing OD.
- Brake-line boss: M6 × 10, axis Y, for a P-clip / hose bracket. Front at clock 105°, r 100, dy 80. Rear at clock
  15°, r 110, dy 80.

---

## 2. Design space (files)

All files are in `/mnt/user-data/outputs/MR003_uprights_r1/`. Car frame (left) and `_rh` (mirrored about XZ, Y
negated, body names with suffix `_RH`). The `_rh` set is also copied to `C:\MR003_CAD\uprights\`.

| File | Bodies |
|---|---|
| `MR003_upright_designspace_{F,R}_r1[_rh].step` | `DESIGN_SPACE_x` (designable) and `FROZEN_x_*`: BEARING_HOUSING, LBJ_CLEVIS_0/1, TIE_CLEVIS_0/1 or TOE_CLEVIS_0/1, UBJ_BRACKET_PAD, CALIPER_LUGS_0/1, SENSOR_BOSS, BRAKELINE_BOSS; plus `REF_x_UBJ_BRACKET` (separate part, not design). 12 bodies, names checked against geometry |
| `MR003_upright_topology_body_{F,R}_r1[_rh].step` | `UPRIGHT_DS_x`: design ∪ frozen fused into **one solid**, ready for the Topology Study. Front 1.943e6 mm³ (5.46 kg of 7075), rear 1.316e6 mm³ (3.70 kg) |
| `MR003_upright_keepouts_{F,R}_r1[_rh].step` | 21 / 22 named keep-out solids, for clearance checks. On the laptop the front `_rh` set is split, because the 42 MB file would not transfer: `..._F_r1_rh_parta` (pushrod, tie rod), `_partb1..b3` (wishbone sweeps), `_partc` (hub, disc, caliper, access, bracket) |
| `MR003_upright_designspace_r1.png` | picture of the design space (blue) and the frozen regions (red) |

**How the design space was built** [D, `ds.py`]:
1. **Envelope:**
   - Cylinder about the wheel axis, **r ≤ 154.0** (Keizer brake-clearance radius 159.0, basis 1.3, minus the 5 mm of
     T 2.6.4), from the housing outboard face (dy 0 front, 5 rear) to dy 100.
   - The OZ stand-in barrel is r 149.3. If the team ever runs OZ, rebuild with r 144.3.
   - Intersected with the convex hull of all frozen regions inflated by 12 mm.
2. **Minus these keep-outs** (each inflated by 2 mm):
   - bearing bore and hub nose;
   - everything outboard of the housing face;
   - the disc, bell and flange zone (r ≥ 82 outboard of dy 41.2);
   - the GP200 (vendor STEP, placed) plus a 25 mm radial pad-removal corridor;
   - swept volumes relative to the upright over -30 to +30 mm of travel (9 steps) and, at the front, ±33.84 mm of rack
     (5 steps): both wishbone outboard housings, 170 mm of each wishbone leg, the pushrod lug, the pushrod (rod end plus
     170 mm of tube), the tie rod or toe link (head, shank, jam nut, tube);
   - rear only: the half shaft and CV boot (r 45 [A], from the outboard joint 40 mm inboard on the hub axis to a joint
     125 mm from the diff centre [A8]);
   - tool access: LBJ socket Ø26 × 25 (rear top: Ø18 × 10, nut side), tie-rod bolt access, caliper bolt access Ø17 × 30;
   - the UBJ bracket envelope.
3. **Minus the frozen regions.** These are added back as separate bodies.

The swept volumes are convex hulls over the poses. The wishbone moves relative to the upright as a rotation about the
ball centre, so the hull is close to the true sweep.

**Clash with the front lower wishbone housing: fixed by necking.**
- The swept housing comes within r 45.3 mm of the axle at dy 46 to 78.
- The front bearing seats now end at dy 45. The design space in that band is cut by the swept housing plus 2 mm, which
  necks the upright around the hub nose (r 39.5).
- Measured: frozen housing to the swept wishbone housing **3.7 mm** (1.7 mm to the keep-out plus its 2 mm).

Other clearances from frozen bodies to real swept parts (keep-out distance + 2 mm):
- LBJ and TIE ears to the arm legs: ≥ 2.0 mm (the ears are clipped there).
- Rear housing to the CV boot: 3.7 mm.
- Rear sensor boss to the boot: 2.9 mm.
- Caliper lugs: they touch the caliper face, as intended (the 0.2 to 0.3 mm figures are the inflation).

**Frozen bodies against r 154:**
- Front TIE_CLEVIS reaches r 161 and is NOT clipped (see 1.4: waiting on the SolidWorks measurement).
- The UBJ pads and brackets (r 150.7 front, 152.8 rear) are inside 154.

The design body is clipped, and the fused topology body is a single solid.

`DESIGN_SPACE_F/R` contains internal voids (STEP `BREP_WITH_VOIDS`): small fully enclosed keep-outs. SolidWorks reads
them as interior cavities. Leave them.

---

## 3. SOLIDWORKS 2025 Topology Study: click by click

The SolidWorks agent works in `_rh` parts. All values below are `_sw` (Y negated). Do this once per corner (F, R).
The right-side car parts are the mirror again.

**Interface names below are as I recall them from SW 2018 to 2025; confirm each label on screen.** If a feature named
here is missing in the install, use the fallback in brackets.

### 3.1 Part preparation
1. Open `MR003_upright_topology_body_F_r1_rh.step` and import as a part, single body `UPRIGHT_DS_F_RH`.
2. Also insert `MR003_upright_designspace_F_r1_rh.step` as a second part. It is used to pick the frozen faces: hide it
   after picking.
3. Create the reference points for the remote loads (Reference Geometry > Point > by coordinates). Use the `_sw` values:

| Point | Front (sw) | Rear (sw) |
|---|---|---|
| P_UBJ | (-22.44, -535.80, 380.83) | (1490.00, -515.06, 364.76) |
| P_LBJ | (-23.84, -562.40, 197.38) | (1490.00, -541.00, 196.92) |
| P_TIE / P_TOE | (-112.92, -548.76, 337.89) | (1618.41, -540.37, 219.92) |
| P_CAL (pad centre, disc plane) | (54.00, -590.00, 162.30) | (1643.53, -570.00, 309.83) |
| P_WC (wheel centre) | (0, -625, 255.832) | (1550, -605, 255.832) |

### 3.2 Study and material
1. Simulation tab > New Study > **Topology Study**. Name it `TOPO_F_r1`.
2. Material: custom **7075-T6** **[S unless marked]**:

| Property | Value | Source |
|---|---|---|
| E | 71.7 GPa | standard ASM / MatWeb value, quoted from memory: verify against the SW library "7075-T6 (SN)" |
| ν | 0.33 | same |
| ρ | 2810 kg/m³ | same |
| Yield | **450 MPa** | PoliTO SC22 billet value, basis 4.1 (T651 thin plate is 503) |
| Ultimate | 530 MPa | PoliTO SC22 |
| α | 23.6e-6 /K | from memory, verify |
| Allowable for rotating / reversed load at the bore | 200 MPa at about 2.3e6 reversals | Chalmers thesis, basis 4.1 |

### 3.3 Fixtures (topology does not use inertia relief: fix the bearing bore)
1. Fixtures > **Fixed Geometry**: select both bearing-seat cylindrical faces (Ø85 or Ø100) and the two land shoulder
   faces.
2. This is the physical reaction path. The hub reacts all of the tyre force through the bearings. The loads in 3.4 are
   the forces of the links and the caliper on the upright, so the fixture reaction equals the bearing load.
3. Check after the run (Result Force on the fixture). The reaction should equal minus the sum in the table:
   - front BRK: (+3201, 0, +1482) N raw, car frame; that is ×1.5 on the design values;
   - front LAT_OUT: (0, +1491, -1613) N raw, car frame;
   - in `_sw` the Y component flips sign.
4. **Known modelling residual.** The suite applies unsprung inertia at the contact patch, not at the wheel centre. The
   fixed bore therefore reacts a small torque about the axle in the braking cases: front about 90 N m raw against the
   693 N m brake torque. Accept it. It is conservative for the caliper lugs.

### 3.4 External loads: **Remote Load (Load/Mass)**, type **Rigid connection**
[Fallback if Remote Load is not offered in the topology study: a **Force** on the selected faces, "per item", half on
each ear-hole face. That is exact for the clevises, because the ball centre sits midway between the ears.]

| Remote load | Location | Faces to connect |
|---|---|---|
| UBJ | P_UBJ | UBJ pad face + both pad bolt-hole faces |
| LBJ | P_LBJ | both LBJ ear hole faces + inner ear faces |
| TIE / TOE | P_TIE / P_TOE | both ear hole faces |
| CAL | P_CAL | both caliper-lug hole faces + lug contact faces. Braking cases only |

Force components, **design values (already ×1.5 / ×1.15), N, `_sw` frame**. Full table:
`MR003_upright_topology_loads_r1.csv`.

**Front**

| Case | UBJ | LBJ | TIE | CAL |
|---|---|---|---|---|
| BRK (max braking) | 4240, -1508, 681 | -7746, 539, -3114 | -26, 969, -155 | 8334, 0, 4812 |
| CMB_OUT (combined, outer) | 4101, -536, 449 | -7398, -1856, -3192 | -30, 1183, -210 | 7595, 0, 4385 |
| LAT_OUT (max lateral, outer) | 374, 1153, -235 | -360, -3902, -2107 | -14, 512, -78 | 0 |
| BUMP 3 g | 246, -535, 142 | -248, 624, -2031 | 2, -90, 14 | 0 |
| CURB 3 g + 2 g | 281, 580, -112 | -273, -2223, -1720 | -8, 290, -45 | 0 |
| CMB_IN (combined, inner) | 2025, -1326, 387 | -3683, 1525, -1887 | -10, 353, -40 | 4191, 0, 2420 |

**Rear**

| Case | UBJ | LBJ | TOE | CAL |
|---|---|---|---|---|
| LAT_OUT | 1348, 2562, -694 | -1178, -4779, -2792 | -170, -1017, 204 | 0 |
| CMB_OUT | 2804, 2056, -216 | -4215, -3170, -2100 | -208, -1221, 162 | -2397, 0, 4151 |
| BRK | 2065, -332, 270 | -3424, 621, -1372 | -50, -288, 20 | -2346, 0, 4064 |
| TRAC (max traction) | 1386, -872, 338 | 888, -668, -2009 | 264, 1540, -176 | 0 |
| BUMP 3 g | 985, -1068, 505 | -1012, 899, -3524 | 28, 169, -41 | 0 |
| CURB 3 g + 2 g | 1194, 1372, -395 | -1099, -2947, -2806 | -95, -575, 141 | 0 |

**Multiple cases.**
- If the 2025 topology study accepts the **Load Case Manager**: put the 6 cases in it and optimise for all of them.
- Otherwise: copy the study 6 times (one case each, same settings and mass target), then **union** the retained
  material of the 6 results in CAD. Do not add the cases together into one load set.

### 3.5 Goals and Constraints
1. Goal: **Best Stiffness to Weight ratio** (the default; minimises compliance at the given mass).
2. Constraint 1, **Mass constraint**: "Reduce mass by (percentage)".
   - Mass targets **[A]**: front 0.65 kg, rear 0.70 kg, including the frozen regions (0.355 / 0.461 kg) and excluding
     bearings and the bracket. Published machined uprights are 0.40 to 0.89 kg (basis 3.1).
   - Front: **88 %** (keeps 11.9 % of 5.46 kg). Rear: **81 %** (keeps 18.9 % of 3.70 kg). Frozen mass: 0.355 kg front,
     0.475 kg rear.
   - If "Target mass" is offered, enter 0.65 / 0.70 kg instead.
   - First run 80 / 75 % to see the load paths, then the target.
3. Optional constraint 2, **Displacement constraint**: resultant displacement at P_UBJ ≤ 0.25 mm in LAT_OUT. That is
   the camber budget of section 4 at the design load. Only add it once the unconstrained run converges.

### 3.6 Manufacturing Controls
1. **Preserved Region**: select every face of the frozen bodies, with "Preserved area depth" ticked:
   - bearing seats, lands and housing end faces: 4 mm;
   - ear faces and holes: 3 mm;
   - pad face and holes: 6 mm;
   - lug faces and holes: 4 mm;
   - boss faces and holes: 2 mm.

   SolidWorks also keeps material at the fixture and load faces by default (keep-out around loads and fixtures):
   leave it on.
2. **De-mold Control** (3-axis): pull direction **along the wheel axis**. Reference: a plane normal to Y_sw through
   P_WC.
   - Pick **both directions / mid-plane**. The upright is machined in two set-ups, outboard face up and inboard face up.
   - Mid-plane at **dy 45 front / 50 rear**, i.e. Y_sw = -580 / -555.
   - The clevis and lug holes in other directions are frozen features drilled in their own set-ups; they are not
     de-mold features.
3. **Thickness Control**: minimum member thickness **6 mm**.
   - Reasons: Ø6 end mill reach in 7075; ears and webs above 4 mm after finishing; fatigue at the edges.
   - Leave the maximum off.
4. **Symmetry**: none (the upright is not symmetric).

### 3.7 Mesh
1. Solid, **curvature-based (blended)**: maximum element 4 mm, minimum 0.8 mm, 4 Jacobian points, high quality.
2. Mesh Control 1.5 mm on all preserved faces.
3. Expect about 300 to 500 k elements. If RAM runs short, raise the maximum to 5 mm.

### 3.8 Run and results
1. Run.
2. Material Mass plot: set the slider to the target, then **Calculate Smoothed Mesh**, then **Export Smoothed Mesh** as
   a solid body to `C:\MR003_CAD\uprights\MR003_upright_F_topo_r1.SLDPRT`.
3. Overlay the original part ("Settings: show original"). Screenshots of three views.
4. **Re-draw a machinable part** over the smoothed shape:
   - pockets planar from ±Y only;
   - corner fillets ≥ 3.5 mm (Ø6 tool + 0.5);
   - pocket floors ≥ 3 mm;
   - ribs ≥ 5 mm;
   - break all edges 0.5 mm;
   - stay inside the design space (check against `MR003_upright_keepouts_*`).

---

## 4. Verification plan (after topology, on the re-drawn part)

1. **Static FE, all 12 cases** (6 per corner, design loads above):
   - Study `STATIC_F_r1`, same fixtures, remote loads, mesh 1.5 mm with 0.5 mm at holes and fillets.
   - Pass: von Mises ≤ 450 MPa / 1.0 at the design loads (factors already applied). Peak away from the frozen
     interfaces ≤ 300 MPa.
   - Also run the 4 secondary cases from the r1 CSV (lateral inner, traction front, curb and bump on the other wheel).
2. **Camber and toe compliance [A: target; MRSolve has no stiffness target yet, basis 7 item 10]:**
   - Separate study, fixtures reversed: pin P_UBJ, P_LBJ, P_TIE as Remote Fixtures (translations fixed, rotations free).
   - Apply the tyre force at the contact point (0, -625, 0)_sw front, as a remote load rigidly connected to the bearing
     seats (the hub taken as rigid).
   - Camber = rotation of the bore axis about X, from the displacement of two points on the axis at dy 0 and dy 45.
   - Target: **≤ 0.03°/kN of lateral tyre force** (front LAT_OUT raw: 1.74 kN → ≤ 0.052°; rear 2.42 kN → ≤ 0.073°).
   - Rear toe ≤ 0.02°/kN.
   - Upright only. Bearings, links and the bracket shim joint come on top; check the shim joint separately (bolt
     preload model).
3. **Lugs and clevises** (EN 1993-1-8 as in the tab note; basis 4.5), design loads, 7075 at 450 MPa: bearing, tear-out
   and net section ≤ 0.6 utilisation.
   - Check on the as-drawn ear shapes, including the clipped sides: the LBJ and TIE ears are crescents on the leg side.
   - Bolt bending with the final gaps (1.3).
   - Caliper lugs: shear 2 × F_cal / 2 plus the couple, prying.
4. **Bearing bore:**
   - Ovalisation of each seat under BRK / LAT_OUT ≤ 0.01 mm diameter (P4 bearing class).
   - Hoop stress from the fit: interference 25 µm plus the thermal case (-0.06 mm at +60 K means the fit opens; check
     creep torque with retaining compound).
   - Contact pressure on the land ≤ 0.6 Sy.
5. **Fatigue at the bores and ear holes:** stress range over the endurance spectrum, with Kt from FE.
   - Goodman against Se 200 MPa (Chalmers, about 2.3e6 cycles) and Sut 530.
   - Target n ≥ 1.5 at the largest raw-load range: LAT_OUT left ↔ right, and BRK ↔ TRAC at the rear.
   - Damage-tolerance inspection every 500 km (team decision): dye-penetrant at seats, ear roots and lug roots.
6. **Clearance sweep:**
   - In SW, import `MR003_upright_keepouts_*_rh.step`, or animate with the kinematic points.
   - Upright ≥ 2 mm to every moving part; ≥ 5 mm radial to the Keizer shell (T 2.6.4) static and at full lock and
     travel.
   - Caliper ≥ 5 mm to the barrel and spokes.
   - Socket access to all bolts.
7. **Mass:** report the CAD mass against 0.65 / 0.70 kg.
8. **Drawing checklist:**
   - Datums: A = the two bearing seats (common axis), B = the outboard land face, C = the LBJ bolt bore.
   - Seats Ø85 / Ø100: tolerance per 1.2, cylindricity 0.005, coaxial 0.01 to A, Ra 0.8.
   - Land faces: perpendicular 0.01 to A.
   - Clevis bores: H8, position 0.05 to A|B|C, perpendicular 0.02 to the ear faces, ear gap +0.1/0.
   - Caliper lug faces: coplanar 0.05, perpendicular 0.05 to A; holes position 0.05.
   - UBJ pad: flatness 0.02; insert holes position 0.1.
   - All corner radii ≥ 3.5; edges broken 0.5.
   - Material 7075-T651 billet with a material certificate; anodise sulphuric type II (mask seats and holes).
   - Grain direction stated.
   - Torques and locking for every fastener (T 10.1, T 10.2): lock nuts with 2 full threads through (T 10.2.4); no
     nylon at the caliper.
   - Part number with L/R marking; inspection plan reference.

---

## 5. Assumptions and open items

| # | Item | Status |
|---|---|---|
| B1 | Wheel is Keizer 4×100 (lead). Shell r 159.0 and the Slepen centre data come from the Keizer drawings read as text (basis 1.3); split and centre not chosen yet, so the face position X is not known | Keizer STEP of the chosen split and centre; per-rim spacer |
| B2 | Keizer Slepen 4×100: bore 56.0, 13 mm lug holes, 60° seats, pad 17.86 (basis 1.3) | confirm in the Keizer CAD |
| B3 | Bearing fits as numeric interference, preload class A: not read from SKF this session | SKF product pages |
| B4 | Sensor part, trigger rings, brake-line routing | TBD |
| B5 | Mass targets 0.65 / 0.70 kg; camber target 0.03 °/kN | lead / vehicle dynamics |
| B6 | Half-shaft boot r 45, tripod inboard point (A8) | RCV / Drexler drawings |
| B7 | 7075 E, ν, ρ, α from memory | SW library / MatWeb |
| B8 | Front TRO against the rim (1.4): the SolidWorks agent is measuring; TRO unchanged until then | possible F04G re-solve |
| B9 | Rear LBJ now COM-M10 / M10 (bolt 0.47); the rear lower wishbone housing grows to OD 32 | corners owner to update the wishbone |
| B10 | Basis change from D8: steering arm integral (lead decision, 20 Nov) | closed |
