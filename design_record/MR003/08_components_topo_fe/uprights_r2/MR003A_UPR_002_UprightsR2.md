# MR003A_UPR_002 — Uprights r2 (front / rear), Midnight Racing RIT Dubai — 22 Nov 2026

**Status:** front **PROVISIONAL (FE not complete)**, rear **PROVISIONAL (FE not complete)**. Rules FS 2027 v1.0. Car frame X rearward from the front axle, Y left, Z up, mm.
Tags: [S] sourced, [C] computed here, [A] assumed. Hardpoints unchanged (r6.3e skeleton, steering r1d TRO, RR5 RPRO).

## 1. What changed from r1 and why
- **Static camber built into the bore** [S MRSolve `wheel.staticCamber0` −3.03119° F / −1.58152° R, `deck_figs/kin_F|R_heave.csv` at 0 travel].
  The r1 design space assumed zero camber (r0 A1). Everything is built in a *wheel frame* W (bearing axis = +Y_W). The hardpoints and
  the swept links are mapped into W, and the finished part is rotated +3.03° / +1.58° about X through the wheel centre.
  In W the kingpin top sits further outboard: UBJ dy 82.5 F / 86.9 R; LBJ and TRO dy 65.6.
- **Camber adjustment:** a UBJ bracket on a shim plane normal to the bore axis, with a 2 mm nominal U-slotted shim pack (0.5 / 1.0 shims, 0–4 mm).
  Rate 3.28 mm/° F and 2.94 mm/° R [C] (r1 had 3.24 / 2.96), which gives ±0.61° F and ±0.68° R about the static values.
  The front steering arm is integral (r1 B10), so reset toe after any camber change.
- **TRO moved to r1d** (−86.819, 553.334, 345.328) with a new integral clevis: gap 18, ears 5 mm, M8 10.9, bolt normal to the link.
- **Loads** are re-resolved at the travelled pose with the r1d / RR5 geometry. They are an **envelope of two mass bases**:
  - A: the brief d2, 315.71 kg, CG X 896.4 / Z 320.3.
  - B: the coordinator instruction of 22 Nov [A, conservative]: 320.76 kg (MRSolve dash3 `MR003_d2_car.mat`), front 38.55 %, CG Z kept at 320.3 (the .mat gives 306.7).
  - Per corner and case, the basis with the larger governing load is used. Section 2.
- **Material:** 7075-T6 billet, Sy 450 / Su 530 MPa [S r0 4.1 PoliTO]; E 71.7 GPa, ν 0.33, ρ 2810 [S r1 3.2].
- **Construction:** 3-axis machining in two set-ups (±Y_W). The arms are 2.5D prisms, each over its own dy range. They are cut by 3D keep-outs:
  - swept wishbones r1, tie rod r1d, toe link, pushrods F05C / RR5 and half shaft, each as a hull + 2 mm (front: rack ±27 × travel −25…+32.7);
  - the GP200 vendor solid with its pad sector;
  - the disc / bell zone (r ≥ 82 for dy < 41.2) and the hub nose / ring nut;
  - socket access at the LBJ, TRO and caliper bolts, and the UBJ bracket envelope.

  The part is then intersected with **r ≤ 153.5** about the bore. That is the rim barrel r 159 [S wheels r2] minus the 5 mm of T 2.6.4, minus a 0.5 mm tolerance band.

## 2. Load cases (raw, left corner; design = raw × factor; full vectors in W: `MR003_uprights_r2_loads_wheelframe.csv`)
Theory:
- Upright + hub + wheel is one free body. The tyre force acts at the contact patch, one loaded radius below the travelled wheel centre.
- The upper legs and the tie rod / toe link are two-force members. The LBJ takes a full 3D force, because the pushrod sits on the lower wishbone.
- Statics is solved at the travelled pose. It reproduces variant144 to within 5 N (`check_v144b.py`).
- The bearings are a DB pair of 25° ACD bearings. The radial loads act at the pressure centres, offset (d+D)/4·tan 25° outboard of each bearing: effective spread 70.0 F / 92.0 R.
- In braking, the caliper reaction is taken at the pad centre (r 108 [A3], disc plane dy 35, clock 150° F / 60° R).
- Traction acts at the wheel centre; the shaft takes the torque.

Cases:
- Suite cases [S r0 × M/310.58, variant144 front].
- Brief cases [C, no aero, ideal μ split, the inner wheel clipped at lift-off]:
  - BRK19B: 1.9 g braking + 1 g bump;
  - LAT20: 2.0 g lateral, outer wheel; LLTD 0.492 from the r0 lateral rows;
  - CMB45: friction ellipse at 45° (1.9 / 2.0 g);
  - BUMP3: 3 g;
  - TRACR: 1.23 g traction.
- POTHOLE [A]: 3 g vertical + 1 g rearward, with the brake on.
- STEER_ARM [S SUS_007]: tie-rod design load 1.63 kN.
- Kerb = the suite CURB (3 g + 2 g inboard) × 1.15.

Front
| Case | basis | factor | travel | tyre Fx / Fy / Fz (N, raw) | UBJ | LBJ | TRO | caliper | brg out / in radial | axial | s0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| LAT_L | B | 1.5 | -5.7 | -0 / 414 / 417 | 437 | 1137 | 184 | 0 | 1838 / 1442 | 434 | 7.60 |
| LAT_R | B | 1.5 | 33.5 | -0 / -1839 / 1852 | 916 | 3646 | 606 | 0 | 5097 / 7074 | 1702 | 2.00 |
| BRK | B | 1.5 | 36.8 | 2848 / -0 / 1973 | 3804 | 6679 | 1100 | 6727 | 781 / 3422 | 195 | 4.10 |
| TRAC | B | 1.5 | -9.3 | 0 / 0 / 286 | 91 | 316 | 16 | 0 | 234 / 51 | 14 | 59.80 |
| CMB_L | B | 1.5 | 16.2 | 1422 / 562 / 1220 | 2183 | 3769 | 390 | 3354 | 2523 / 3324 | 645 | 4.20 |
| CMB_R | B | 1.5 | 43.9 | 2605 / -1030 / 2234 | 3369 | 6482 | 1342 | 6208 | 2665 / 3069 | 795 | 4.60 |
| BUMP_FL | B | 1.1 | 34.2 | -0 / 0 / 1879 | 574 | 2145 | 128 | 0 | 1540 / 334 | 134 | 9.10 |
| CURB_FL | B | 1.1 | 34.2 | -0 / -1253 / 1879 | 511 | 2686 | 371 | 0 | 2966 / 4930 | 1115 | 2.80 |
| POTHOLE | A | 1.1 | 25.0 | 653 / 0 / 1959 | 1266 | 2769 | 174 | 1543 | 1384 / 664 | 137 | 10.10 |
| STEER_ARM | A | 1.5 | 0.0 | 0 / 0 / 653 | 677 | 806 | 1126 | 0 | 1148 / 1022 | 34 | 12.20 |
| BRK19B | A | 1.5 | 25.0 | 2396 / 0 / 1914 | 3282 | 5744 | 982 | 5663 | 776 / 2861 | 152 | 4.90 |
| LAT20 | A | 1.5 | 25.0 | 0 / -2612 / 1306 | 1613 | 5180 | 942 | 0 | 8336 / 9813 | 2520 | 1.40 |
| CMB45 | A | 1.5 | 25.0 | 2197 / -2313 / 1635 | 2837 | 6834 | 1818 | 5251 | 7748 / 7234 | 2176 | 1.80 |
| BUMP3 | A | 1.1 | 30.0 | 0 / 0 / 1959 | 600 | 2230 | 131 | 0 | 1606 / 349 | 135 | 8.70 |
| UNIT_FY | B | 1.0 | 0.0 | 0 / -1000 / 0 | 758 | 2139 | 387 | 0 | 3613 / 3666 | 999 | 3.80 |

Rear
| Case | basis | factor | travel | tyre Fx / Fy / Fz (N, raw) | UBJ | LBJ | TRO | caliper | brg out / in radial | axial | s0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| LAT_L | B | 1.5 | -0.2 | 0 / 1027 / 990 | 1668 | 2480 | 553 | 0 | 3704 / 2742 | 1054 | 4.60 |
| LAT_R | B | 1.5 | 34.7 | 0 / -2563 / 2471 | 2385 | 4438 | 838 | 0 | 4840 / 7441 | 2431 | 2.30 |
| BRK | B | 1.5 | -2.5 | 1388 / -0 / 892 | 2006 | 3551 | 303 | 3287 | 2042 / 1707 | 23 | 8.30 |
| TRAC | B | 1.5 | 11.3 | -2007 / -0 / 1477 | 1329 | 1827 | 1244 | 0 | 2194 / 298 | 52 | 7.80 |
| CMB_L | B | 1.5 | -9.1 | 530 / 685 / 614 | 1353 | 2212 | 238 | 1254 | 2028 / 2414 | 698 | 7.00 |
| CMB_R | B | 1.5 | 15.6 | 1433 / -1854 / 1661 | 2910 | 4716 | 1031 | 3395 | 5459 / 4088 | 1788 | 3.10 |
| BUMP_RL | B | 1.1 | 47.1 | -0 / -0 / 2995 | 1503 | 3698 | 171 | 0 | 2632 / 357 | 185 | 6.50 |
| CURB_RL | B | 1.1 | 47.1 | 0 / -1997 / 2995 | 1717 | 4015 | 543 | 0 | 2814 / 5927 | 1808 | 2.90 |
| POTHOLE | B | 1.1 | 25.0 | 967 / 0 / 2900 | 2400 | 4712 | 35 | 2288 | 2066 / 1048 | 132 | 8.20 |
| BRK19B | B | 1.5 | 25.0 | 663 / 0 / 1316 | 1332 | 2509 | 67 | 1570 | 1037 / 770 | 60 | 16.40 |
| LAT20 | B | 1.5 | 25.0 | 0 / -3626 / 1813 | 3797 | 6015 | 1362 | 0 | 8347 / 10321 | 3540 | 1.60 |
| CMB45 | B | 1.5 | 25.0 | 1424 / -1499 / 1060 | 2604 | 4155 | 867 | 3373 | 5010 / 3120 | 1448 | 3.40 |
| BUMP3 | B | 1.1 | 30.0 | 0 / 0 / 2900 | 1478 | 3541 | 180 | 0 | 2551 / 346 | 141 | 6.70 |
| TRACR | B | 1.5 | 10.0 | -1935 / 0 / 1367 | 1255 | 1720 | 1196 | 0 | 2086 / 283 | 47 | 8.20 |
| UNIT_FY | B | 1.0 | 0.0 | 0 / -1000 / 0 | 1223 | 1753 | 468 | 0 | 2758 / 2785 | 1000 | 6.10 |


## 3. Interfaces (W frame; car frame = rotate +γ about X through WC)
| Item | Front | Rear | Source |
|---|---|---|---|
| Bearings | 2 × SKF 71813 ACD/P4A DB, seats dy 0–10 / 35–45, bore Ø85 (10–25 µm interference), land Ø80 | 2 × 71816 ACD/P4A DB, seats 5–15 / 55–65, Ø100, land Ø95 | [S r1 1.2] |
| Housing | r 47, dy 0–45, ring r 62 to dy 56 | r 55, dy 5–65, ring r 68 | [C] |
| LBJ | COM-M10 clevis, gap 31.5, ears 6, bolt M10 10.9, car-vertical (r1 ears mapped to W) + outboard clevis back + rear web | same | [S r1 1.3] |
| UBJ | separate bracket (7075, 0.086 kg) on the shim plane; 2 × M8 10.9 into steel inserts; ears 6, gap 21.5, M8 car-vertical | same (0.085 kg) | [S r1 1.3] |
| TRO / toe link | integral clevis at r1d TRO, gap 18, ears 5, M8 10.9 (AM-M8T) | toe-link clevis at RTLO | [S SUS_007 / r1 1.4] |
| Caliper | GP200 lugs Ø18 × 12 at dy 72–84, Ø8.4 holes on 60.90 mm, clock 150° | clock 60° | [S r1 1.5] |
| Sensor / brake line | M12×1 boss on top, dy 52 / M6 boss | M12×1 at 330° / M6 | [S r1 1.6] |

## 4. 3D FE (scikit-fem P2 tetrahedra, gmsh mesh, raw loads)
- **Validation** on a 200 × 10 × 20 cantilever:
  - tip deflection 2.795 mm against 2.812 mm from Euler–Bernoulli + Timoshenko (−0.6 %);
  - bending stress near the root 116 MPa against 112–120 MPa from theory;
  - the free-free 3-2-1 run with balanced loads matches (2.809 mm).
- **Boundary conditions.** Strength set:
  - the bearing seats and land are fixed, i.e. a rigid hub (the r1 spec 3.3 convention);
  - the links are applied as statically equivalent tractions on the clevis holes and the UBJ pad (UBJ moment included), plus the caliper reaction on the lugs.

  Peaks within 3 mm of the fixed seats are an artefact of the rigid fixture and are excluded; the bore is checked by hand in section 5.
- **Mesh:** h 2.5–8 mm (P2), about 25 k tetrahedra and 140 k dof per part. The mesh is coarse because of the session limits, so the peaks are indicative. Re-run at h 1.5 before release.
- **FoS** is quoted on raw loads, Sy / σvM; the target is ≥ 1.5. "p99.99" is the stress exceeded in 0.01 % of the volume, which filters single-element singularities at sharp re-entrant edges. The CAD has no fillets yet.

Front: worst not run
| Case | factor | basis | σvM away from seats, max (MPa) | p99.99 (MPa) | FoS max (raw) | FoS p99.99 | hot spot (W, rel. WC: x, -dy, z) |
|---|---|---|---|---|---|---|---|

Rear: worst not run
| Case | factor | basis | σvM away from seats, max (MPa) | p99.99 (MPa) | FoS max (raw) | FoS p99.99 | hot spot (W, rel. WC: x, -dy, z) |
|---|---|---|---|---|---|---|---|


**Compliance** (joints fixed, unit 1 kN lateral at the contact patch, upright only):
- front camber nan °/kN, toe nan °/kN;
- rear camber nan °/kN, toe nan °/kN.

Targets [A r1 4.2]: ≤ 0.03 °/kN camber, ≤ 0.02 °/kN rear toe.

**Fatigue note.**
- The upright sees a non-rotating spectrum: left/right cornering reversal, and BRK ↔ TRAC at the rear.
- Goodman check against Se 200 MPa (about 2.3e6 cycles) [S Chalmers via r0 4.1] and Su 530: n = 1 / (σa/Se + σm/Su). With σa = σm = σ(LAT_R)/2 the required n ≥ 1.5 holds while σ(LAT_R) ≤ 154 MPa.
- Inspect with dye penetrant every 500 km at the ear roots, lug roots and seats (team decision, r0).

## 5. Hand checks [C, calcs.py → calcs.json]
- **Clevis lugs** (EN 1993-1-8 form, design loads, fy 450): F LBJ, bearing 0.12 / tear-out 0.11 / net 0.08; R LBJ 0.11 / 0.10; TRO ≤ 0.05.
- **Bolt bending** (loose stack, M = F/2 (t/2 + g + b/4)):
  - F M10 LBJ 647 MPa = 0.69 of 10.9 (case CMB45);
  - R M10 570 MPa = 0.61.

  Class 10.9 with hardened clamped spacers.
- **Bearing seat fit:** 25 µm diametral gives p 1.4 MPa and hoop 14 MPa (F). At +60 K the bore opens 61 µm, more than the interference. Keep the retaining compound and the central land (r1).
- **Bearings, static and life:**
  - worst s0: F 1.43 (LAT20), R 1.65 (LAT20);
  - suite lateral peak: s0 F 1.98, R 2.28;
  - L10 with 100 % of the distance at LAT_R: F 9300 km, R 10252 km.

  The X / Y factors are SKF values from memory [A, verify].

## 6. Rules table
| Rule | Requirement | How met | Result |
|---|---|---|---|
| T 2.6.4 | ≥ 5 mm radial, non-rotating part to rim, static, any steer / ride height | Upright and bracket clipped to r 153.5 about the bore. The rim turns with the hub, so the gap does not change with steer or travel. GP200 r max 146.5 | upright / bracket 5.5 mm (nominal), GP200 12.5 mm ✓ |
| T 2.6.4 (links) | same, for the tie rod / pushrod with the camber-tilted rim | r1d sweep at zero camber: tie rod 10.3, pushrod 6.2 mm. Not yet re-run with the 3.03° rim tilt (t264.py written) | OPEN |
| T 10.1.2 / 10.1.3 | critical fasteners steel ≥ 8.8, hex / SHCS | all joint, caliper and bracket bolts are 10.9 hex or SHCS | ✓ |
| T 10.2.1 / 10.2.2 | positive locking | prevailing-torque all-metal nuts (caliper: no nylon near the disc); bracket bolts safety-wired; tab-washer hub nut | ✓ |
| T 10.2.4 | 2 threads past lock nuts | drawing note | ✓ (drawing) |
| T 10.2.5 | sphericals in double shear | LBJ, UBJ and TRO all in clevises | ✓ |

## 7. Mass
- Upright: F 1.367 kg, R 1.523 kg.
- Bracket + 2 mm shim: F 0.116, R 0.115 kg.
- Against the r1 targets [A] of 0.65 / 0.70 kg: **+0.72 / +0.82 kg per corner**.
- Against the placeholder (MR003A_SUS_001, 1.796 kg for 4 uprights + hubs = 0.449 per corner): uprights + hubs + brackets are F 2.23 and R 2.59 kg per corner, so the car delta is **+7.84 kg** (4 corners).
- The placeholder mass was not a design value.
- No pocketing has been done yet: the FE margins in the low-stress webs fund that (open item U1).

## 8. Open items
- U1. FE-driven pocketing to the 0.65 / 0.70 kg target. Fillets R ≥ 3.5 at every re-entrant edge. Re-mesh at h 1.5 and re-run every case.
- U2. If any case is below FoS 1.5 (see section 4), the planned fix is to thicken / fillet the hot spot named there, then re-run.
- U3. T 2.6.4 for the links with the 3.03° rim tilt (t264.py). If the tie rod falls below 5 mm, tell main (do not move the TRO).
- U4. Bearing s0 1.4–1.6 in the no-aero 2.0 g case (LAT20, inner wheel lifted). This is above SKF's s0 ≥ 1 for normal duty [A] but below 2. Lead to accept, or drop LAT20 to the suite 1.8 g basis.
- U5. Mass basis A/B to be resolved by d3 (the coordinator's note).
- U6. The sensor trigger (hub-nut teeth at r 39.5, sensor tip at r 42) and the brake-line bosses are as in r1 (part TBD).

## 9. Files (C:\MR003_CAD\uprights_r2\ and cloud outputs)
- `MR003A_UPR_002_UPR_{FL,FR,RL,RR}[_rh].step`: uprights in the car frame; the `_rh` copy is mirrored XZ for SolidWorks.
- `MR003A_UPR_002_UBJBRK_*`, `MR003A_UPR_002_SHIM2_*`: brackets and shims.
- `MR003A_UPR_002_CornerAssy_FL|RL[_rh].step`: upright, hub, bracket, shim, GP200, disc, bearings, nut, rim, tyre, all cambered. The Keizer centre stand-in sits on the hub face, X = 20.
- PNGs `MR003A_UPR_002_*views.png`; loads CSVs; `calcs.json`; FE JSON / logs; scripts in `scripts/`.
