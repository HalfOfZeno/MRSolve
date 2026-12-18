# MR003-SUS-ARB-NOTE-r01a: anti-roll bars, front and rear (22 Nov 2026)

**Status**
- **Front: PROVISIONAL.** Minimum swept clearance 0.14 mm, below the 5 mm target.
- **Rear: meets the 5 mm target.** Minimum 5.96 mm. Released as r01a (letter suffix) because the blade stress is still open (see §3).
- No suspension hardpoints were moved.

**Conventions**
- Car frame: X rearward, Y left, Z up, mm. `_SW` = mirror('XZ'), so Y_sw = −Y_car.
- Tags: [S] sourced, [C] computed, [A] assumed. Rules: FS 2027 v1.0.

## 1. Architecture (both axles)
- **Bar:** U-bar, a transverse 4130 torsion tube along Y, running in two pillow blocks (7075 with polymer bushings) on frame tubes or tabs.
- **Arms:** blade-adjustable arms, spring-steel blades in 7075 hubs.
  - Blade rotation is indexed in 15° steps.
  - Each blade has a rotating tip clevis on a stub, so the link pin direction is the same at every blade angle [A].
- **Drop links:** adjustable, with HXAM-4T rod ends at both ends [S Pegasus 3064-4: 1/4 in bore, 23° maximum misalignment, 10,789 lb static].
  - Link body: 4130 1/2 × 0.058 in tube with jam nuts.
  - Both ends in double shear (T 10.2.5).
- **Pickup:** a third pickup on each rocker, a double-shear lug (new rocker revisions).
- **Rod-end pins:** set at ride to the rotation axis projected onto the plane normal to the link. Static misalignment is therefore 0; swing misalignment is limited to ≤ 18° [A: 5° margin on the 23° rating].
- **Rates theory:**
  - Wheel-referred roll stiffness K = k_eff·Gt², where Gt = d(bar twist)/d(roll), taken from the actual rocker kinematics (kin2: MR 0.888 / 1.016 reproduced).
  - 1/k_eff = L/(GJ) + 2·La/(3E)·(cos²α/I₁ + sin²α/I₂). The second term is the blade compliance in skew bending; α = 0 is flat.
  - No falling rate (Smith): the roll tangent-rate ratio stays ≥ 1.000 to 2° of roll, and the ARB motion ratio does not fall into bump.

| | Front | Rear |
|---|---|---|
| Rocker pickup Pk0 (L) | (−254.3, 236.6, 335.4) | (1742.7, 345.1, 292.5) |
| Arm tip A0 (L) | (−307.4, 161.6, 418.6) | (1822.4, 328.4, 361.8) |
| Bar axis (X, Z) / half-span | (−233.0, 446.3) / 161.6 | (1847.1, 300.8) / 328.4 |
| Link c–c / arm La | 123.9 / 79.4 | 107.0 / 65.8 |
| Gt (twist per roll) | 6.10 | 9.21 |
| Min transmission, rocker / arm (travel −25…+32.7) | 49.4° / 51.1° (≥ 40 ✓) | 45.6° / 61.9° ✓ |
| Max rod-end misalignment, rocker / arm | 5.0° / 2.5° | 7.4° / 3.1° |
| Roll tangent-rate ratio, minimum | 1.000 (not falling) | 1.000 |
| Bar | 4130 7/8 × 0.058 in, active length 299 | 4130 3/4 × 0.095 in, active length 633 |
| Blade (spring steel 51CrV4 Q&T) | 25 × 3 | 30 × 2.5 |

## 2. Rate table: wheel-referred, rigid tyre [C]
The hub index stops at the first position that reaches ≥ 1.5× the scorer optimum.

| Blade angle | Front N·m/deg (× of 262) | Rear N·m/deg (× of 500) |
|---|---|---|
| 0 (flat) | 128 (0.49) | 226 (0.45) |
| 15 | 136 (0.52) | 240 (0.48) |
| 30 | 166 (0.63) | 287 (0.57) |
| 45 | 235 (0.90) | 393 (0.79) |
| 60 | 405 (1.54) | 625 (1.25) |
| 75 | — | **1097 (2.19)**: the rear reaches ≥ 750 here |

- G is taken as 75.8 GPa [S MMPDS]. On Shigley's 79.3 GPa the rates are up to about 4.6 % higher.
- **The lap-sim ARB box must be widened in the d3 re-score.** The rear optimum sits on the 0–500 bound; the hardware now reaches about 1100.

## 3. Loads and stress
**Roll moment basis**
- Sprung mass 259.1 kg, sprung CG 334.4 mm [S brief d2: 315.71 kg / CG 320.3; unsprung 14.15 kg per corner].
- Kinematic roll centres F 46.8 / R 51.8 mm [C].
- Arm from the roll axis to the sprung CG: h' = 284.5 mm.
- M = 1085 N·m at 1.5 g; 1330 N·m at the FE lap-sim peak of 1.84 g [C from the pickup Fy sum].
- Worst share: this bar at its stiffest index, the other bar at its softest.

| | Front | Rear | Allowable |
|---|---|---|---|
| Bar shear, 1.5 g / 1.84 g / 1.84 g × 1.5 | 39.7 / 48.6 / 72.9 MPa | 55.0 / 67.3 / 101 MPa | 298 MPa (0.577 Fty, 4130 N [S MMPDS]); fatigue 70 MPa [C: Shigley Se in torsion ≈ 141 MPa ÷ assumed Kf 2 for the welded end] ✓ |
| Blade bending (worst index), 1.5 g / 1.84 g / × 1.5 | 597 / 732 / 1097 MPa | 660 / 809 / 1213 MPa | Fty 1200 [S EN 10089 Q&T]; fatigue ≈ 420 MPa [C Shigley] → **FAILS fatigue; front passes static at × 1.5 by about 9 %, rear exceeds Fty by about 1 %** |
| Link force, maximum (factored) | 1.12 kN | 2.03 kN | HXAM-4T 48 kN static; link Euler about 100+ kN ✓ |

**Blade fix (open item 1)**
- The stress peaks at intermediate blade angles, where the off-axis moment loads the thin direction.
- Options:
  - (a) Limit the index to 0° and the high-stiffness end, and use two blade thicknesses for the soft range.
  - (b) Use a multi-hole lever arm instead of a rotating blade. The rate goes as 1/La², which keeps the stress in the strong axis.
  - (c) Raise Gt (a larger rocker pickup radius) to lower the bar torque.
- (b) is the recommended r01b change. It needs one more layout pass.

**Rocker pivot bearings**, with ARB at the stiffest index (systems r1 method, s0 = C0r / factored load):

| Bearing | Without ARB | With ARB |
|---|---|---|
| Front HK1516 (×2) | s0 2.85 / 7.40 | 2.91 / 6.69 ✓ |
| Rear HK2516 | s0 1.96 | 2.35 ✓ |
| Rear HK1512 | s0 2.76 | 2.09 ✓ (target ≥ 2) |

## 4. Swept clearance
- **Method:** wheel travel −25…+32.7 mm at 13 poses. Each side moves independently, so every roll and heave combination is covered.
- **Obstacles:**
  - Static: frame r6.3g6 (from the skeleton), tabs r6.3f, wishbones, bodywork Config A, feet (5F / 95M / tall), pedals, brake lines, steering r1d (rack centred), FW mount F1 r3, IA/AIP B (r6.3g6), engine, plenum r1, exhaust/intake H2a capsules, drivetrain, diff + carrier, carrier plates, swan neck S1 r2k.
  - Moving (swept): rocker, damper, pushrod.
- **Target:** 5 mm [A, by analogy to T 2.6.4]. No FS rule covers ARB parts.
- **T 5.9.1:** both bars are outside the leg zone, which starts 100 mm behind the pedals, so no shield is needed.

**Front, below 5 mm (PROVISIONAL):**

| Pair | Gap | Pose | Fix |
|---|---|---|---|
| Drop link ↔ front rocker r2 (own pushrod / damper arm) | 0.14 | +18 | Relocate the pickup lug by about 8 mm axially (sx), or reroute the link past the r1 pushrod clevis |
| Drop link ↔ pushrod | 0.26 | +32.7 | Same move as above |
| Rocker-side clevis ↔ pushrod rod end | 0.28 | +3.9 | Same move; or thin the clevis prong (5 → 4 mm) |
| Blade ↔ frame tube | 2.08 | −25 | Shorten the blade by 5 mm (La 79 → 74) or rotate the arm by 5° |
| Hub / bar ↔ frame tube | 2.7–2.8 | — | Move the bar axis 5 mm in Z, or notch the hub |
| Tip clevis ↔ frame | 2.84 | +32.7 | Same move as the blade |
| Lug ↔ frame tabs (FBCP ear) | 4.3 | −5.8 | Chamfer the lug by 1 mm |

- These suggest one local re-solve:
  - pickup about 8–10 mm along the rocker axis, and the bar about 5 mm up;
  - **or, as an option for the lead:** move the front damper chassis eye (FDCP) about 10 mm forward, which frees the link path.
- Hardpoints are not moved here.

**Rear:** no pair is below 5 mm. Closest pairs:
- link ↔ rocker 5.96
- rocker clevis ↔ pushrod 6.78
- lug ↔ tabs 6.91
- arm clevis ↔ rocker 10.4

## 5. Mass [C, from CAD volumes; steel 7.85, 7075 2.81]
- **Front ARB assembly:** 1.21 kg. Bar 0.26, end plugs 0.14, pillow blocks 0.16, rod ends 0.24.
- **Rear ARB assembly:** 1.56 kg (bar 0.67).
- **Rockers:** each front rocker r2 is 261 → 321 g (+60 g); each rear rocker r3 is 264 → 361 g (+97 g).
- The pillow-block brackets to the frame are not modelled. The bearing centre is within reach of a frame tube or tab (search penalty > 45 mm).

## 6. Files (C:\MR003_CAD\susp_r2\arb\)
- `MR003-SUS-ARBF-CAD-r01a.step` / `_SW.step`
- `MR003-SUS-ARBR-CAD-r01a.step` / `_SW.step`
- `MR003-SUS-ROCKF-CAD-r02a.step` / `_SW.step` (r1 + ARB lug)
- `MR003-SUS-ROCKR-CAD-r03a.step` / `_SW.step` (r2 + ARB lug)
- `MR003-SUS-ARB-RATES-r01a.csv`, `MR003-SUS-ARB-results-r01a.json`, `cad_mass.json`
- `MR003-SUS-ARB-layout-r01a.png`, `MR003-SUS-ARB-rates-r01a.png`
- Scripts: `/home/claude/susp/arb/v2` (search3.py, issue.py, cad_issue.py, post.py).

## 7. Open items
1. Blade fatigue / static (§3): go to multi-hole lever arms in r01b.
2. Front clearance re-solve (§4).
3. Mass basis: the brief (315.71 kg / CG 320.3) and MR003_d2_car.mat (320.76 kg / 306.7 / front 38.55 %) disagree.
4. The tabs are still r6.3f (not regenerated for r6.3g6).
5. Steering checked at rack centre only.
6. Pillow-block brackets and the hub torque interface (welded plug vs spline) are to be detailed.
7. SolidWorks FE of the rocker lugs.
8. Widen the lap-sim ARB box in d3.

## 8. Steering full-lock check (r1d, rack ±27 mm × travel −25…+32.7)
Front ARB r01a to tie rods, including the HXAM-5T inner rod ends: minimum **107.6 mm** at rack +27, dz −23.6 ✓. The rack housing and column are static and were covered in the r01a sweep (no pair under 12 mm). File: `MR003-SUS-ARB-steer-check-r01a.json`.
