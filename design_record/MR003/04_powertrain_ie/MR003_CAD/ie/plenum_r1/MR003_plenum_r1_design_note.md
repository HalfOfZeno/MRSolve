# MR003 plenum r1: detail design (22 Nov 2026)

Car frame: X rearward, Y left, Z up, mm. FS 2027 v1.0. Tags: [S] sourced, [C] computed, [A] assumption, [O] open.
Scope (lead, 22 Nov): intake/exhaust stays at **concept** level, except the **plenum**, which is taken to manufacture level here. The exhaust is H2, unchanged, and only re-checked on frame r6.3e.

## 1. What changed from H2, and why

| Item | H2 (provisional) | r1 | Reason |
|---|---|---|---|
| Stack tilt / diffuser | 15° forward, 4.0° × 157 mm | **30° forward, 4.5° × 139.8 mm** (Ø20 → Ø42, area ratio 4.41) | H2's diffuser touched a bellmouth (81 mm³) and ran through the runner-face wall (155 mm³): it could not be built. A scan of tilt × half-angle (`difscan.py`) gave 30° / 4.5° as the lowest angle with ≥ 20 mm to the bellmouths and walls and 32 mm (≈ 0.8 D) from the exit to the floor. 4.5° is inside the 3–6° band that FS restrictor CFD favours [S: handoff §5A, Raj 2016 / Singhal 2013] |
| Plenum box | 122 × 170 × 330 | **122.2 × 170.1 × 363.0** (Y −169.5 … +193.5) | 6.000 L net at 1.6 mm walls (the H2 width gave 5.41 L net once real walls, fillets, bellmouths and the diffuser were subtracted). It stays inside the reserved H2 hull (Y −178 … +202) |
| Whole intake position | — | shifted **ΔX −6.6, ΔZ +4.1** | Makes room for a 10 mm 6061 head flange under the runners. The runner length (head face → bellmouth tip) stays **200.0 mm** on all four runners [C] |
| 4.8 L option | "removable spacer" | **removable PVC-foam volume block** (1.200 L, 35.5 mm, notched around the diffuser), bolted to the inside of the far cover | A spacer ring was not possible: shortening the box along any axis hits the stack boss, the bellmouths or the diffuser. Fit or remove the block when the cover is off |

## 2. Parts (STEP `MR003_plenum_r1.step` car frame, `MR003_plenum_r1_rh.step` SolidWorks handedness; masses in `MR003_plenum_r1_mass.csv`)

| Part | Material / process | Key dimensions | Mass |
|---|---|---|---|
| Plenum body | CFRP wet layup, 2×2 twill 200 gsm, **8 plies = 1.6 mm**; runner face **+3 plies doubler = 2.2 mm**; high-temperature laminating epoxy post-cured to Tg ≥ 120 °C [A]. One-piece female mould machined from tooling board on the 3-axis CNC, 2° draft toward the open (+d) face | 5-sided box, external fillets R25, inward flange 15 × 3.2 mm with 12 × M5 aluminium rivnuts | 0.44 kg (body + doubler) |
| Far cover | CFRP / PVC foam sandwich: 0.6 skins + 8 mm Divinycell H100 core, flat panel, potted inserts at the bolts; FKM 1 mm gasket | 12 × M5 | 0.15 kg (+ 0.03 gasket) |
| Bellmouth inserts × 4 | SLS PA12-CF; bonded from the inside before the cover goes on | elliptical lip (semi-axes 18.8 axial × 10 radial), Ø38.6 → Ø58.6 mouth, **20 mm protrusion**, 20 mm external socket (ID 45.2) for the runner | 0.09 kg |
| Stack boss | 6061-T6, bonded into the upper face | OD 64 / ID 47, bonding flange Ø90 × 2 | 0.07 kg |
| Restrictor + diffuser | 6061-T6, one turned part | ISO 9300 toroidal throat, torus R40 (2d), **throat 19.95 ± 0.02**, inlet Ø48 to suit the throttle body, then 4.5° × 139.8 mm diffuser, 1.5 mm wall; flange Ø64 × 5 on the boss with an O-ring | 0.13 kg |
| MAP port / drain | 6061 bosses, bonded | MAP: M5 barb at the far upper corner, away from the jet. Drain: M8 plug at the lowest point (front-lower edge, Y +12) | 0.01 kg |
| Runner manifold | SLS PA12-CF, one print: 4 runners Ø38.6 ID / 3.2 wall, R50 bend from the flange top, 8 mm foot plate, 4 injector bosses | 10 × M5 to the head flange with steel compression limiters; FKM face O-rings | 0.43 kg |
| Head flange | 6061-T6 plate, 10 mm | 4 × Ø38.6 ports, O-ring grooves both faces | 0.48 kg |
| Injectors | team injectors (placeholder EV14-class, Ø14 lower O-ring [A]) | axis **10° forward of the port axis, aimed 45 mm into the port**, tip 3 mm outside the runner bore | — |
| Fuel rail | 6061 20 × 20 bar, Ø10 bore, 4 cups Ø14.5 × 14, AN-6 ends | 2 × 6061 4 mm brackets to the flange ears | 0.31 kg |
| Isolated stays × 2 | 6061 pad (bonded) → NR bobbin Ø25 × 15 M6 → 6061 bracket → 4130 3 mm tab welded on CT–CU | left and right | 0.17 kg |
| **Total** | excluding throttle body, injectors, filter and the 4.8 L block | + 0.13 kg adhesive and fasteners | **2.47 kg** [C] |

**Material choice:**
- **CFRP for the plenum.** It gives the best stiffness and strength per mass for flat panels under ±60 kPa. The Cambridge FS CFRP plenum (Tg > 175 °C epoxy, 2.8 mm) replaced an ABS/GFRP plenum that delaminated unpredictably [S]. Printed polymers in FS intakes have also failed from thermal ageing plus fuel attack: SAE 2025-36-0234, an ABS printed runner [S].
- **SLS PA12-CF for the runners and bellmouths.** Loads there are low (§3), and the shape benefit is large: integrated bends, bosses and lips. PA12 is a fuel-resistant nylon.
- **Wet layup rather than prepreg,** to match the team's process capability.

## 3. Load cases and checks

- **Pressure.** Design suction −60 kPa, which is the measured −40 kPa × 1.5 [S: Cambridge FS plenum]. Backfire overpressure +60 kPa [A, same magnitude; confirm with a pressure test on the first part]. Panels are treated as plates with all edges fixed (Roark Table 11.4 case 8). Woven wet layup taken at E 45 GPa and an allowable of 120 MPa (≈ 360 MPa ÷ 3) [A].

  | Panel | b × a (mm) | t (mm) | σ (MPa) | Ratio to allowable | Deflection (mm) |
  |---|---|---|---|---|---|
  | Runner face | 120 × 312 | 2.2 | 88.9 | 1.35 | 0.72 |
  | Upper / lower | 97 × 312 | 1.6 | 110.1 | 1.09 | 0.80 |
  | Y ends | 97 × 120 | 1.6 | 87.0 | 1.38 | 0.57 |

  At 1.3 mm the upper and lower panels would have been 167 MPa, so 1.6 mm is the minimum.
- **Cover sandwich.** Skin stress 40 MPa (SF 3.0 on the allowable). Core shear 0.59 MPa against H100 1.6 MPa (SF 2.7) [A: datasheet to confirm]. Bolt load 308 N per M5.
- **Support (CV 1.3.3 / 1.3.4).**
  - The manifold is mounted to the cylinder head through the 6061 flange with critical fasteners (M6 8.8 + Nord-Lock, T 10.1 / 10.2).
  - Plenum + throttle body is about 1.6 kg [C/A] on 4 SLS runners: 0.54 MPa root stress at 3 g with the stays ignored [C].
  - The runner cantilever gives a first mode of about **116 Hz**, which 2nd-order engine excitation crosses at about 3,500 rpm.
  - Hence two **rubber-isolated stays** to the CT–CU tubes. They damp that crossing and, being compliant, pass no chassis-torsion or engine-motion stress into the intake (CV 1.3.4).
- **Volume.** 6.001 L net without the block, 4.801 L with it [C]. Net = inner cavity minus the bellmouth envelopes, the diffuser envelope, the flange ring, the doubler and the boss. 0-D model: above 2 L there is no steady-flow gain; refill time is about 91 ms at 6.0 L and 73 ms at 4.8 L [S: handoff §5A.1]. The lead to pick after OpenWAM and the dyno.
- **Restrictor.** CV 1.7.1 order is throttle → restrictor → engine ✓. Throat Ø19.95 ± 0.02 ✓ (≤ 20.0, CV 1.7.2). The bore between the throttle and the restrictor is Ø48 ≤ 60 (CV 1.8.4) ✓. CV 1.7.3: remove the throttle body (two clamps) and the throat can be gauged from above ✓. Fixed and not part of the throttle (CV 1.7.4) ✓.

## 4. Clearances (r1 on frame r6.3e; `checks_external.json`)

| Check | Result |
|---|---|
| CV 1.3.1 / T 1.1.18 surface envelope (plane from the MH top to the rear-box top) | inside everywhere; min **40.4 mm** (throttle body), cover 45.2, body 55.3 |
| CV 1.3.2 (intake < 350 mm above ground) | lowest intake part Z 539 (flange) → not applicable ✓ |
| Frame tubes | rail to harness bar M3 **17.4**; brackets 20.1; injectors 26.8; plenum body to CT_L–CU_L 49.5; throttle body to HR 92.9 |
| Filter F1 | throttle body **36.7** (H2 was 41.7) |
| Cam cover / head top (engine solid 0) | rail 36.6, injectors 32.3, flange 7.5, runner foot 3.9, rail bracket **3.0** (all engine-fixed, no relative motion; tight for assembly) |
| Stock throttle bodies / boots in the engine STEP (solids 2/4/6/7, bores Ø38.5 → 46 on each port) | occupied by the new manifold by design; **remove them in CAD** before any clearance check |
| Internal | diffuser to bellmouths 20.9, block to diffuser 10.0, block to body 3.0 |
| CV 2.2.3 exhaust ≥ 50 mm from the fuel system | rail **208.9**, injectors 175.0, tank r3 78.8 ✓ |

## 5. IE compliance on r6.3e (exhaust = H2 concept)

| Rule | Value | Status |
|---|---|---|
| Frame r6.3e vs H2 (members changed: ME_L-EB → strut, ME_R-EA → strut, M8_R-EA → stub, + DLa-DHb) | no H2 clearance reduced; primary 1 improved 41.1 → 54.6; tail to M8_R-CU_R 26.7; guard at the notch 6.0 (grommet) | PASS |
| T 2.1.3 rear keep-out | min 31.1 (tail, CAD tyre: inboard 509.75, R 255.83); 34.0 (can, conservative: inboard 485.5, R 261.5). The handoff quoted 28.4 under a different zone reading; the conservative 485.5 plane also covers an 8 in rim tyre | PASS |
| CV 1.3.1 intake envelope | ≥ 40.4 | PASS |
| CV 1.3.2 | intake ≥ 539 mm above ground | PASS |
| CV 2.2.3 | ≥ 78.8 (tank), 175 (injectors) | PASS |
| CV 3.1.1 / 3.1.2 outlet | rearward tip X 1931.6 (≤ 2000, 68.4 margin), Z 484.2 (≤ 600, 115.8) | PASS |
| CV 3.1.3 heat shield | vented two-layer guard over X 1279–1574 (must stay vented) | PASS as designed |
| CV 3.1.4 no fibrous wrap | rigid sheet | PASS |
| CV 3.2.1 noise 110 dB(C) | muffler internals not designed | **OPEN** |

**Concept items, not detailed:** muffler isolated straps (two to DHb / PM_R, about 100 mm cantilever), the guard grommet at the 6 mm notch, the reflective patch on the S1 pylon edge, muffler internals, and the OpenWAM tail-length run.

## 6. h005 lap-sim cases (MRQ 20 Nov, older base car 604.69 uncapped / 574.96 capped; deltas are what matter)

| Case | Peak torque / power | Δ uncapped | Δ capped | Δ FSG |
|---|---|---|---|---|
| G_nom (tuned set) | 57.4 N·m @ 11,000 / 67.9 kW @ 11,600 | +2.03 | +0.04 | +1.48 |
| G_lo / G_hi amplitude | 55.0 / 59.5 N·m | +1.09 / +2.08 | +0.04 | +0.79 / +1.51 |
| H_r180 / H_r180_p320 | 57.3 / 57.0 N·m | +1.93 / +1.80 | +0.04 | +1.41 / +1.32 |
| **G_cd (Cd 0.99)** | 57.7 N·m / 68.7 kW | **+3.81** | +0.04 | **+2.77** |
| G_cd_eta80 / eta90 | 56.8 / 58.7 N·m | +2.42 / +4.45 | +0.04 | +1.77 / +3.24 |
| G_cd_T313 (40 °C intake air) | 57.3 N·m | +1.65 | +0.04 | +1.21 |
| flat_cd | 53.7 N·m | +1.43 | +0.04 | +1.03 |

Capped is at its ceiling. Restrictor Cd, diffuser recovery (η) and intake air temperature are the levers, which supports the ISO nozzle, the machined 6061 diffuser and a cold-air feed to F1.

## 7. Open items

1. **[O] Head bolt pattern:** transfer it from the stock PC37 intake insulators and add the holes to the flange (M6 8.8 + Nord-Lock). The flange outline may need to grow.
2. **[O] Injector:** confirm the type and lower and upper O-ring diameters (bosses are Ø14 [A]). Confirm spray targeting with the cam timing / valve geometry.
3. **[A] Material data to confirm:**
   - laminating epoxy Tg ≥ 120 °C after post-cure;
   - PA12-CF heat deflection temperature ≥ 150 °C at 0.45 MPa from the SLS vendor;
   - Divinycell H100 shear strength;
   - FKM gaskets and O-rings (fuel and 120 °C).
4. **[A] Backfire:** proof-test the first plenum. Use water or a slow fill, not compressed gas.
5. **Mass trims** (−1.25 to −1.53 pts/kg):
   - rail to Ø16 × 1 tube with brazed cups: about −0.13 kg;
   - head flange pocketed to 8 mm between the ports: about −0.15 kg.
6. **CFD (Ansys requested):** diffuser recovery at 4.5° and the impingement of the 30° jet; cylinder-to-cylinder mass flow within ±2 %.
7. **CAD:** remove the stock throttle bodies / boots from the engine model in the assembly. The throttle body and duct spigot here are H2 placeholders rotated to the 30° stack.

## 8. Files
- `MR003_plenum_r1.step` / `_rh.step`: 25 named bodies.
- `MR003_plenum_r1_mass.csv`.
- `MR003_ie_capsules_revH2.csv`: intake r1 plus H2 exhaust, in the revH format (764 rows). The exhaust centrelines were recovered from the H2 solids by section marching. Capsule radii are primaries 21, secondaries 23, collector 26, tail 28, can 63, guard 51.5, and every H2 surface point lies inside its capsule (≤ 0.2 mm, tessellation noise). Measured lengths: secondaries 94.3 / 95.3, tail 854 (port to can 1421 as per H2).
- PNG: section views at Y 48 and Y 12, the runner-plane section, and an iso view.
- `MR003_plenum_r1_scripts.zip`: `build_plenum.py`, `build_manifold.py`, `chk.py`, `calcs.py`, `difscan.py`, `capsules.py`, `t213.py`, `views.py`, `export.py`. Run `build_plenum.py -169.5 193.5 35.5`, then `build_manifold.py`.
