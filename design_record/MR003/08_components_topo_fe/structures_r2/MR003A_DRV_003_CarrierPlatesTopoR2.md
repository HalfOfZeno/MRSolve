# MR003A_DRV_003 Diff carrier plates CP-L / CP-R r2 (2-D SIMP topology, lines-and-arcs outline)
22 Nov 2026. Frame r6.3e. Car frame: X rearward from the front axle, Y left, Z up, mm. Weld basis 305 assumed; T 3.2.4 180 MPa open (no welds on these parts).

## Result
| | r1 release (MR003A_FRM_001) | **r2** |
|---|---|---|
| Mass per plate, 8 mm 7075-T651 (2.81 g/cm3) | 0.636 kg | **0.427 kg** (−0.209 kg, −33 %; −0.418 kg per car) |
| Min FoS on raw loads (Sy 503 MPa) | ≫ 1.5 (vm far 89.5 MPa at L04 design) | **1.52** (L15 overrun bound), 1.61 (L09 bump RL) |
| Min plate/strut buckling SF on raw loads | 26.5 | **5.2** (L04 traction + chain) |
| Fillet radius | – | all corners R 6.0 (min arc on the outline = 6.000) |
| Minimum member | – | 12 mm (M3–M6), 14 mm (M1, M2) |

The same outline is used for both plates (as r1). The 0.528 kg CP-L traction-only topology from 21 Nov is replaced. That study did not include lateral, bump or overrun; r2 covers all 30 cases and comes out 0.10 kg lighter.

## Loads [S unless tagged]
- Engine boss forces EC / EL come from the r6.3e FINAL frame FE (`mhb/final/r6p3e_engine_end_forces.csv`, job e062), 14 cases per side. Design = raw × 1.50 for the g-g-v cases and × 1.15 for the 3 g bump and 3 g + 2 g curb-strike cases.
- Chain pull is 7564 N, split L +8909 N / R −1345 N between the two bearings (statics on the chain plane Y 115.8). It acts on the Ø100 bore along the upper (tight) strand in case 4, max traction (engine_diff_mounts.md s3/s5).
- Overrun is case 15: max braking plus the same bearing load on the **lower** strand. [A] This is a bound: the rear-tyre braking force is smaller than the traction force, so the overrun pull is smaller than the traction pull.
- Supports are pins at the frame-tab bolts FH / FL (Ø8.4). Loads go in as cosine bearing pressure on the hole walls.

## Method (theory)
1. **SIMP** (Bendsøe), 88-line Q4 form (Andreassen 2011), plane stress, t 8 mm.
   - Density filter rmin 6 mm sets the 12 mm member scale. Heaviside projection uses β 1→32.
   - Objective is the sum of the 30 compliances (L + R), each normalized by its uniform-design value. OC update.
   - Non-design rings at the bores and holes use the r1 lug radii (EC 20, EL 17, FH/FL 16, B 66). Design space is the r1 CP-L topology body.
   - Volume fractions 0.15 and 0.20 were run. **vf 0.15 was interpreted**: vf 0.20 only adds a Warren web on M2 that the FE does not need.
2. **Interpretation**: six straight members between node centres plus the rings.
   - M1 EC–FH, M2 FH–(bore ring)–EL, M3 FH–B, M4 EL–B, M5 EL–(bore ring)–FL, M6 B–FL.
   - M2 and M5 run through a waypoint so that their edge is tangent to the R 66 ring. The SIMP members hug the ring, and this avoids a waterjet sliver.
   - Every outer corner is filleted R 6 with BRepFilletAPI_MakeFillet2d. Pockets keep R 6 corners; one too small to hold R 6 is filled.
   - The FE mesh is cut from this same B-rep, so FE = STEP.
3. **Sizing / verification**: P2 plane-stress FE (scikit-fem, gmsh, h 1.0 at the holes / 2.5 far) for all 30 cases.
   - FoS = Sy × factor / σvm(design), taken outside D/2 + 4 mm of each hole (the bearing-contact peak sits inside that band). The peak FoS came out equal to the far FoS: the governing stress is in the members.
   - Linear plate buckling uses Morley Kirchhoff elements with the geometric stiffness from the in-plane stress, w = 0 at the EC / EL / FH / FL bolts. SF = λ × factor.
   - Sizing logic: M1 is a cantilever from EC to the FH pin. Bending governs it (σ ∝ 1/w²) in the bump cases L09 / R10, so it needs 14 mm (FoS 1.61; 12 mm gives ≈ 1.2). M2 carries the overrun bore load, so it needs 14 mm (FoS 1.52). M3–M6 have ≤ 110 MPa outside case 15, so they sit at the 12 mm minimum.
   - Buckling stays ≥ 5.2 because every member is short against its 8 mm thickness.

## Files (cloud `/mnt/user-data/outputs/MR003_structures_r2/`, laptop `C:\MR003_CAD\structures_r2\`)
- `MR003A_DRV_003_CarrierPlatesTopoR2.step` (car frame: CP-L Y 75.9..83.9, CP-R Y −126.0..−118.0, X/Z envelope identical to r1) and `_rh.step` (mirror XZ).
- `MR003A_DRV_003_CarrierPlatesTopoR2_outline.csv`: 46 LINE / ARC edges (u = X, v = Z). Holes: EC / EL Ø14, FH / FL Ø8.4, B Ø100, CL1 / CL2 Ø6.6 at the r1 centres.
- `MR003A_DRV_003_CarrierPlatesTopoR2.png`: SIMP field + outline, r1 vs r2, FoS maps for L15 / L09.

## Notes / open
- e/D at the engine lugs is inherited from r1: EC 20/14 = 1.43, EL 17/14 = 1.21. T 10.1.4 (≥ 1.5) applies only to primary-structure joints, and the CPs are not primary structure (T 1.1.12), so this is not a rule item. The FE includes the lug net sections.
- [A] Overrun case 15 governs M2 at FoS 1.52. If the lead accepts a lower overrun bound (for example the braking-limited chain force), M2 can go to 12 mm (about −8 g).
- Mesh check: h 3.0 / 1.2 vs 2.5 / 1.0 gives L09 σvm 360.7 vs 359 MPa and buckling SF 5.47 vs 5.47 (converged).
- No r1 FRM_001 interface changes: same hole centres, ring radii, thickness and Y planes. The SolidWorks native rebuild is scheduled separately; the outline CSV is its input.

## All cases (r2, raw-load FoS / buckling SF)
| Case | Load case | x | FoS raw (far) | Buckling SF raw |
|---|---|---|---|---|
| L01 | Max lateral (lap sim peak, left turn) | 1.50 | 3.71 | 13.2 |
| L02 | Max lateral (lap sim peak, right turn) | 1.50 | 8.19 | 7.6 |
| L03 | Max braking (lap sim peak) | 1.50 | 9.61 | 45.1 |
| L04 | Max traction (lap sim peak) + chain pull on the bore | 1.50 | 2.32 | 5.2 |
| L05 | Combined braking + lateral (friction ellipse, 45 deg) | 1.50 | 3.83 | 14.4 |
| L06 | Combined braking + lateral (friction ellipse, 45 deg) (right t | 1.50 | 12.48 | 18.8 |
| L07 | Bump 3.0 g vertical (one wheel) - FL | 1.15 | 17.14 | 23.7 |
| L08 | Bump 3.0 g vertical (one wheel) - FR | 1.15 | 5.82 | 20.1 |
| L09 | Bump 3.0 g vertical (one wheel) - RL | 1.15 | 1.61 | 5.5 |
| L10 | Bump 3.0 g vertical (one wheel) - RR | 1.15 | 2.87 | 7.9 |
| L11 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 43.40 | 31.8 |
| L12 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 8.23 | 29.3 |
| L13 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 2.77 | 9.3 |
| L14 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 19.15 | 28.6 |
| L15 | Max braking + overrun chain pull (lower strand) on the bore [A | 1.50 | 1.52 | 10.3 |
| R01 | Max lateral (lap sim peak, left turn) | 1.50 | 6.82 | 6.8 |
| R02 | Max lateral (lap sim peak, right turn) | 1.50 | 5.10 | 22.8 |
| R03 | Max braking (lap sim peak) | 1.50 | 30.79 | 2447.8 |
| R04 | Max traction (lap sim peak) + chain pull on the bore | 1.50 | 14.22 | 81.6 |
| R05 | Combined braking + lateral (friction ellipse, 45 deg) | 1.50 | 8.45 | 12.2 |
| R06 | Combined braking + lateral (friction ellipse, 45 deg) (right t | 1.50 | 6.51 | 32.4 |
| R07 | Bump 3.0 g vertical (one wheel) - FL | 1.15 | 7.61 | 27.4 |
| R08 | Bump 3.0 g vertical (one wheel) - FR | 1.15 | 10.57 | 19.0 |
| R09 | Bump 3.0 g vertical (one wheel) - RL | 1.15 | 2.16 | 7.1 |
| R10 | Bump 3.0 g vertical (one wheel) - RR | 1.15 | 1.67 | 5.8 |
| R11 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 13.01 | 48.3 |
| R12 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 24.90 | 23.5 |
| R13 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 6.44 | 22.4 |
| R14 | Curb strike 3.0 g vertical + 2.0 g lateral inboard (one wheel) | 1.15 | 3.20 | 10.5 |
| R15 | Max braking + overrun chain pull (lower strand) on the bore [A | 1.50 | 30.06 | 65.7 |