# MR003A_AER_005 Rear-wing swan neck S1 r2 (ISSUED: variant r2k)
22 Nov 2026. Frame r6.3e. Car frame: X rearward, Y left, Z up, mm.

## Interface (r6.3e) [S skeleton]
- r6.3e has no PT node: the PM-PT post was removed in r6.3c. The neck bolts to the clevis tabs on top of PM_L/R (1721.75, ±255, 348.80).
- Clevis: 2 × 2.5 mm 4130 tabs, bolts RWC1/RWC2 M8 8.8 at (1702 / 1742, ±255, 401), unchanged.
- Host tubes at PM: PB-PM 31.75 × 1.245, CU-PM 25.4 × 1.245, PM-DHa 25.4 × 1.245.
- Rules: T 8.1.1 says the mounting is not an aero device, so the T 8.2 envelope does not apply to it. T 8.3.1 (200 N, ≤ 10 mm) and T 8.3.2 (50 N, ≤ 25 mm) do apply.

## Loads [S s1_loads.py]
- 31.73 m/s, RW ClA 2.228, CdA 0.515: per neck L 687 N, D 159 N at the CP (1775.1, 902.5).
- Inertia: 3 g bump, 2.45 g braking, 1.98 g lateral, 3 g + 2 g curb, on the 3.52 kg wing.
- These bound the aeroMountLoads frame load (RW 1229 N at 30 m/s; rev B peak 1258 N).

## Findings
1. **The r1 neck (issued) fails.** Face wrinkling FoS 0.41 and compression 0.58 at the sharp re-entrant corners of the hook (wing LE notch, X 1477, Z 756 / 826).
2. **Topology pockets (vf 0.35) are a bad trade.** −0.18 kg/neck but kx 197 → 25 N/mm, fore-aft mode 53 → 19 Hz, and FoS 1.1 (r2j).
3. **The hook column cannot widen forward by more than 5 mm.** The frame tube CT_L-CU_L (25.4, Y 255 plane) runs 15 mm in front of the r1 hook; a +22 mm widening (r2i) clashes by 7 mm.

## Variants (per neck; min FoS over W1–W5; faces QI CFRP; core [A] Rohacell 71 / 110 IG-F)
| Var | Geometry | Faces / core | Mass kg | FoS t / c / wrinkle / buckling(crimp) | kx / kz / klat N/mm | modes lat / vert / f-a Hz | T 8.3.1 / 8.3.2 mm | CT-CU clr mm |
|---|---|---|---|---|---|---|---|---|
| r1 | r1 outline | 1.5 / 71 | 0.473 | 2.77 / 0.58 / 0.41 / 0.37 | 194 / 158 / 75 | 33 / 48 / 53 | 0.63 / 0.67 | 15.0 |
| r2i | +22 column, R40/R12 | 1.5 / 110 | 0.542 | 2.90 / 1.51 / 1.53 / 1.54 | 197 / 194 / 76 | 33 / 53 / 53 | 0.51 / 0.66 | **−7.0 clash** |
| r2j | r2i + pockets | 1.5 / 110 | 0.363 | 1.8 / 1.1 / 1.11 / 1.09 | 25 / 144 / 23 | 18 / 46 / 19 | 0.69 / 2.19 | −7.0 |
| **r2k** | **+5 column, R40/R12** | **2.0 / 110** | **0.650** | **3.64 / 1.86 / 1.89 / 1.53** | 259 / 226 / 106 | **39** / 57 / 61 | 0.44 / 0.47 | **10.0** |
| r2l | +5 column | 2.5 / 110 | 0.770 | 4.56 / 2.33 / 2.37 / 1.62 | 323 / 283 / 138 | 45 / 64 / 68 | 0.35 / 0.36 | 10.0 |

**Issued: r2k.** None of r2e–r2h passes (min FoS 1.0–1.1: the face-compression peak at the sharp notch corner, the outer-edge kink, and Rohacell 110 with 1.5 mm faces). r2i passes but clashes with CT-CU. r2k is the only variant that passes FoS ≥ 1.5 including wrinkling and is clash-free. It meets FoS ≥ 1.5 and T 8.3 by a wide margin, with first mode about 39 Hz lateral (lumped wing mass on two necks). It is +0.18 kg/neck over r1, and r1 does not pass.

Method:
- Membrane FE of the two faces (P2).
- Face allowables [A]: tension 400 MPa, compression 350 MPa.
- Wrinkling 0.5·(Ef·Ec·Gc)^(1/3) (Allen).
- Plate buckling with sandwich D, w = 0 over the clevis overlap, plus a shear-crimping correction λ/(1 + λ·N/S).
- Pin-bushing zone r < 10 mm excluded: potted Al bushings [A].

## Files
- `MR003A_AER_005_SwanNeckS1r2.step` / `_rh.step` = **r2k** geometry (blade 23 mm; the r1 clevis tabs, bolts, foot block and M6 bolts are kept).
- `MR003A_AER_005_SwanNeckS1r2.png` = r2k (SIMP field, r1 vs r2 outline, W2 FoS map).
- `*_r2i_SUPERSEDED_*` = r2i, kept only for the record (clashes with CT-CU).
- `S1_fe_runs.zip` = all variant JSON / console files.

## Open
- Verify the r2k clearance to the wing LE (fillets at X < 1484; LE 1490.9) and to CT-CU (10 mm) in 3D.
- Lead: accept +0.18 kg/neck, or try local UD caps on the hook only (faces 1.5 elsewhere), or add a stay from the neck to the CT-CU tube.
