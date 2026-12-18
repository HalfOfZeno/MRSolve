# MR003A_FRM_008 Bulkhead −6 mm: r6.3g6 ISSUED, with AIP B (the −4 mm r6.3g is kept for reference)
22 Nov 2026. Lead decisions: option 1 (lower the front bulkhead) with AIP B (1.5 mm steel welded on the full perimeter); **−6.0 mm (r6.3g6) chosen**. Car frame: X rearward from the front axle, Y left, Z up, ground 0, mm. Weld basis 305 assumed; T 3.2.4 180 MPa open.

**Issued: r6.3g6** (`C:\MR003_CAD\MR003_frame_r6p3g6_skeleton.csv`). T 3.17.2 margin is 3.43 mm at the nominal IA angle and **2.22 mm** with the 22.1° tolerance, which meets the ≥ 2 mm target. −4 mm would leave only 0.22 mm and is kept for reference only.

## 1 Skeleton diff (r6.3e → r6.3g / r6.3g6)
Only Z changes. The bulkhead stays 399.95 × 350.00 outside (pure translation). FW pads FWW1/FWW2 do not move.

| Point | r6.3e Z | r6.3g Z | r6.3g6 Z |
|---|---|---|---|
| BB_L | 174.0000 | 170.0000 | 168.0000 |
| BB_R | 174.0000 | 170.0000 | 168.0000 |
| BT_L | 492.2500 | 488.2500 | 486.2500 |
| BT_R | 492.2500 | 488.2500 | 486.2500 |
| FWA_L | 151.7500 | 147.7500 | 145.7500 |
| FWS_L | 151.7500 | 147.7500 | 145.7500 |
| FWA_R | 151.7500 | 147.7500 | 145.7500 |
| FWS_R | 151.7500 | 147.7500 | 145.7500 |

| Member | Role | Tube | L r6.3e → r6.3g → r6.3g6 (mm) | direction change r6.3g / g6 (°) |
|---|---|---|---|---|
| BB_L-BT_L | bulkhead | 31.75 × 1.245 | 318.25 → 318.25 → 318.25 | 0.000 / 0.000 |
| BB_R-BT_R | bulkhead | 31.75 × 1.245 | 318.25 → 318.25 → 318.25 | 0.000 / 0.000 |
| BB_L-BB_R | bulkhead | 31.75 × 1.245 | 368.20 → 368.20 → 368.20 | 0.000 / 0.000 |
| BT_L-BT_R | bulkhead | 31.75 × 1.245 | 368.20 → 368.20 → 368.20 | 0.000 / 0.000 |
| BT_L-FB_L | bracing | 31.75 × 1.245 | 743.14 → 744.21 → 744.76 | 0.297 / 0.445 |
| BT_R-FB_R | bracing | 31.75 × 1.245 | 743.14 → 744.21 → 744.76 | 0.297 / 0.445 |
| BB_L-PL_L | FBHS | 25.4 × 1.245 | 364.34 → 364.41 → 364.45 | 0.629 / 0.943 |
| BB_R-PL_R | FBHS | 25.4 × 1.245 | 364.34 → 364.41 → 364.45 | 0.629 / 0.943 |
| BT_L-F8_L | FBHS | 25.4 × 1.245 | 720.27 → 719.69 → 719.41 | 0.315 / 0.473 |
| BT_R-F8_R | FBHS | 25.4 × 1.245 | 720.27 → 719.69 → 719.41 | 0.315 / 0.473 |
| BT_L-PL_L | FBHS | 25.4 × 1.245 | 481.28 → 478.67 → 477.38 | 0.362 / 0.545 |
| BT_R-PL_R | FBHS | 25.4 × 1.245 | 481.28 → 478.67 → 477.38 | 0.362 / 0.545 |
| BT_L-BX | stiffness | 19.05 × 0.889 | 271.74 → 270.61 → 270.06 | 0.810 / 1.218 |
| BT_R-BX | stiffness | 19.05 × 0.889 | 271.74 → 270.61 → 270.06 | 0.810 / 1.218 |

There are no bulkhead diagonal or corner nodes in r6.3e: BB/BT are the four corners.

## 2 Independent beam FE (MR003A_FRM_007 code on the new skeletons)
Same MRSolve BCs and the 14 e062 cases. The MRSolve reference nodes at BB/BT are shifted by −DZ for the position map (patched copy `MR003A_FRM_008_BeamFE_r6p3g.py`, flag `--dz-bulkhead`); 136/136 members matched. [A] The FW load is applied at BB with the r6.3e arms; the moment-arm change of 4–6 mm × 1670 N ≈ 7–10 N·m is negligible.

| | r6.3e (FRM_007) | r6.3g (−4) | r6.3g6 (−6) |
|---|---|---|---|
| K torsion engine in / out (N·m/deg, MRSolve material, EB) | 925.6 / 839.8 | 923.7 / 838.0 | 922.7 / 837.1 |
| K with bolted MH braces (MB-CT ball-jointed) in / out | 873.8 / 799.0 | 872.0 / 797.3 | 871.1 / 796.4 |
| Worst static U_tip (F1_R-FL1_R, combined braking + lateral) | 0.9591 | 0.9587 | 0.9584 |
| FAIL members / hot node ends | 0 / 17 | 0 / 17 | 0 / 17 |
| Worst tube buckling U (F1_L-F1_R) | 0.2385 | 0.2376 | 0.2371 |

Bulkhead-region members, U_tip r6.3e / g / g6 (all < 0.54; BT-BX rises most as it gets shorter):

| Member | U_tip | U_buck |
|---|---|---|
| BB_L-BT_L | 0.161 / 0.157 / 0.156 | 0.000 / 0.000 / 0.000 |
| BB_R-BT_R | 0.159 / 0.155 / 0.154 | 0.000 / 0.000 / 0.000 |
| BB_L-BB_R | 0.217 / 0.217 / 0.217 | 0.000 / 0.000 / 0.000 |
| BT_L-BT_R | 0.245 / 0.245 / 0.245 | 0.000 / 0.000 / 0.000 |
| BT_L-FB_L | 0.368 / 0.369 / 0.370 | 0.036 / 0.036 / 0.036 |
| BT_R-FB_R | 0.359 / 0.360 / 0.361 | 0.037 / 0.037 / 0.037 |
| BB_L-PL_L | 0.525 / 0.526 / 0.527 | 0.004 / 0.005 / 0.005 |
| BB_R-PL_R | 0.532 / 0.533 / 0.534 | 0.004 / 0.004 / 0.004 |
| BT_L-F8_L | 0.469 / 0.471 / 0.472 | 0.100 / 0.100 / 0.100 |
| BT_R-F8_R | 0.484 / 0.486 / 0.487 | 0.095 / 0.095 / 0.095 |
| BT_L-PL_L | 0.257 / 0.262 / 0.264 | 0.052 / 0.052 / 0.052 |
| BT_R-PL_R | 0.257 / 0.262 / 0.264 | 0.051 / 0.051 / 0.051 |
| BT_L-BX | 0.508 / 0.526 / 0.535 | 0.098 / 0.096 / 0.095 |
| BT_R-BX | 0.513 / 0.530 / 0.539 | 0.098 / 0.096 / 0.095 |

## 3 Rule re-check
| Rule | Check | r6.3g (−4) | r6.3g6 (−6) | Status |
|---|---|---|---|---|
| T 3.14.1 | upper FBHS BT-F8 ≤ 50 below the bulkhead top surface | 15.9 (node at the tube centre) | 15.9 | PASS (unchanged) |
| T 3.14.1 | upper FBHS at the FH ≤ 50 below the USIS; "> 100 above USIS" clause | F8 is the USIS node (F8-M8): 0 mm, clause N/A | same | PASS |
| T 3.14.1 | lower member at the bulkhead base to the FH base; diagonal node-to-node | BB-PL-F1; BT-PL + PL-F8 | same | PASS |
| T 3.17.7 b4 | ≤ 400 W and ≤ 350 H, otherwise a diagonal is needed | 399.95 × 350.00 (jig 349 +0/−1; hold the width too) | same | PASS |
| T 3.17.2 | 100×200×200 box ≤ 350 at true static (front +10), AIP B | top 348.57; with 22.1° tol 349.78 → margin 1.43 / **0.22** | top 346.57; tol 347.78 → margin 3.43 / **2.22** | g: PASS, below the 2 mm target; g6: PASS ≥ 2 |
| T 2.2.1 | static clearance ≥ 30 (bulkhead / IA bottom) | CAD 154.1, true static 167.8 (front +10 at X −568: +13.7); full front packer travel (25 mm at the wheel → about 34 at the bulkhead) still about 133 | CAD 152.1, true static 165.8, dynamic about 131 | PASS (the FW at 80 true static stays the low point, unchanged) |
| T 4.2.3 / T 1.1 bulkhead | feet inside the primary structure; bulkhead + AIP cover the feet in front view | bottom edge 4 mm lower → more cover; BB-PL change at the pedal face ≈ 0 | 6 mm lower | PASS (improves) |
| T 3.19.4 | 95 kN + mount failure ≤ 120 kN; nothing in the AIP front view | 4 × M4 8.8 single shear 16.9 kN → 111.9 kN; F1 arm r3 top 151.0 = AIP bottom − 3.125; FW max Z inside the AIP slab 126.8 (true B-rep section; the 153.0 in IA_001 was a bounding-box value) | arm top 149.0, gap 3.125; FW 126.8 | PASS |
| T 3.20.2 | aero chassis attachment rearward of the AIP | tab X −582..−505, first bolt X −576; AIP B rear face −583.47 | same | PASS |
| Weld / tab angles (≥ 30° included) | smallest pairs at BB / BT | BB 88.8°; BT: BT-FB / BT-F8 **24.86°** (r6.3e 24.88°), BT-F8 / BT-PL 32.28° | BB 88.5°; BT 24.85° / 32.26° | Pre-existing: BT-FB vs BT-F8 is < 30° in r6.3e too (+0.02° change). Flag for the weld sequence or a fishmouth gusset; not caused by the move |

## 4 F1 arm r3 + tab (FW r4 stays at true static 80)
- **Arm r3**: the r2 arm with the FW seat unchanged (zero gap on the r4 main). The top is lowered DZ over the full length to 151.0 (g) / 149.0 (g6), which keeps it 3.125 mm under the lowered AIP bottom.
- **Rear block**: X −565.5..−505, 24 mm deep, behind the FW main TE.
- **Mass**: arm 224.9 g (r2 215.7 g); tab 44.8 g (r2 18.1 g). About +36 g per side.
- **Finding, fixed in r3**: the r2 arm-to-tab M4 pair was overloaded by the FW cantilever moment.
  - r2: 835 N per arm (FW 1670 N on BB [S skeleton META]) × 114.8 mm lever = 95.8 N·m on bolts 17.5 mm apart. That gives 5.47 kN couple + 0.42 kN direct = 5.89 kN on one M4, against 4.21 kN single-shear ultimate (0.6 × 800 × 8.78): FoS 0.71.
  - r3: bolts at X −576 / −516 (60 mm), Z 147.75 (g) / 145.75 (g6). M = 835 × 0.129 = 107.7 N·m, giving 1.80 + 0.42 = 2.21 kN per bolt: **FoS 1.90 ultimate / 1.52 yield** (0.6 × 640 × 8.78 = 3.37 kN).
  - T 3.19.4 is unchanged: same 4 × M4 fuse, 111.9 kN. FWS stays slotted ±3 mm in X.
- **Tab r3**: 4 mm 4130 at Y 182.1–186.1, X −582..−505. Its top is contoured to BB and BB-PL with 1.9 mm saddle overlap. e/D = 6.0 / 4.3 = 1.40 at the end bolts (aero tab, not primary structure; T 10.1.4 not applicable).
- Clash vs FW r4 (r6.3g6, B-rep): the front part of the arm is the r2 seat, 0.0 mm³ overlap. The new rear block overlapped the main TE by 1.12 mm³, so it is now cut by the main (zero-gap seat, as the r2 fill). Tab-to-FW gap 2.13 mm. [C]

## 5 IA + AIP B on r6.3g / r6.3g6
- AIP B: 1.5 mm steel, 399.95 × 350.00, Z 154.125–504.125 (g) / 152.125–502.125 (g6), welded on the full perimeter. 1.648 kg; no bolts.
- The IA FSAE-IA-12 sits with its bottom flush with the AIP bottom. Bond it with a ≥ 24 MPa epoxy (TDS still OPEN).

## Files (cloud `/mnt/user-data/outputs/MR003_structures_r2/FRM_008/`, laptop `C:\MR003_CAD\structures_r2\FRM_008\`)
- **Issued** `C:\MR003_CAD\MR003_frame_r6p3g6_skeleton.csv` (−6). Reference copy `C:\MR003_CAD\MR003_frame_r6p3g_skeleton.csv` (−4). r6.3e is untouched.
- `MR003A_FRM_008_FWMountF1r3_r6p3g.step` / `_rh`, `MR003A_FRM_008_FWMountF1r3_r6p3g6.step` / `_rh`.
- `MR003A_FRM_008_IA_AIPB_r6p3g.step` / `_rh`, `MR003A_FRM_008_IA_AIPB_r6p3g6.step` / `_rh`.
- `MR003A_FRM_008_BulkheadMinus6.png` (both variants side by side); FE outputs `fe_r6p3g/`, `fe_r6p3g6/` (members CSV, results JSON, figure); scripts.

## Open
- SolidWorks frame rebuild from r6.3g6: coordinator swap batch.
- BT-FB / BT-F8 included angle 24.9° (pre-existing): settle the weld sequence or a fishmouth gusset with the welder.
- IA adhesive TDS ≥ 24 MPa (T 3.17.7).
