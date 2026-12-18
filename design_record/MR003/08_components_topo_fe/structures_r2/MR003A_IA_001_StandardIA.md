# MR003A_IA_001 Standard impact attenuator + AIP on the r6.3e front bulkhead
22 Nov 2026. FS Rules 2027 v1.0. Car frame: X rearward from the front axle, Y left, Z up, origin on the ground, mm. Weld basis 305 assumed; T 3.2.4 180 MPa open.

## Standard IA geometry (sources)
- **Drawing FSAE-IA-12 rev A** (SAE International, 2011): https://fsaeonline.com/content/FSAE_Spec_IA_TYPE_12.PDF [S]
  - Material: "Impax 700 Foam".
  - Rear face 14.0 × 12.0 in, length 10.0 in, tolerances +0.2 / −0 in. Taper angles 21.8° and 16.7°.
  - Drawing note: no modifications to the attenuator geometry apart from the drawn radii. Mounting holes are for reference only; attachment is the team's choice.
- **FSAE design spec sheet** (NAU 2024 copy): https://sce.nau.edu/capstone/projects/ME/2024/F23toSp24_Formula24/files/FSAESpecSheet.pdf. It lists the "Standard Foam Impact Attenuator" at 356 × 305 × 254 mm. [S]
- Modelled frustum:
  - Rear face 355.6 W × 304.8 H, length 254.0.
  - Front face 203.2 × 101.6 [C]: W = 14.0 − 2·10·tan 16.7° = 8.0 in, H = 12.0 − 2·10·tan 21.8° = 4.0 in.
  - IA bottom flush with the AIP bottom (lowest legal position). Foam volume 15.08 L.
  - Mass ≈ 0.6–0.7 kg [A: weigh the part on arrival].
- This is the foam IA, so the T 3.17.7 pre-crushed clause (honeycomb only) does not apply.

## Bulkhead (r6.3e skeleton) [S]
- BB/BT at X −567.60, Y ±184.10, Z 174.00 / 492.25, tube 31.75 × 1.245.
- Outside dims 399.95 W × 350.00 H; front face X −583.47. The welding jig holds the height at 349 +0/−1.
- No diagonal is fitted. That is legal only while the bulkhead is ≤ 400 wide and ≤ 350 high (T 3.17.7, bullet 4).

## Options built
| | **A: IA_001 (bolted)** | **B: IA_002 (welded)** |
|---|---|---|
| AIP | 4.0 mm 6061-T6, 399.95 × 350.00 (= bulkhead outside dims, T 3.17.3) | 1.5 mm steel, 399.95 × 350.00, welded on its full perimeter to the steel bulkhead |
| Fasteners | 8 × M8 8.8 ISO 4762 × 50 + ISO 7042 nuts + 4130 sleeves 12 × 1.5 welded in the tubes [A]. Pattern: BT at Y ±60 / ±150; side tubes at Y ±187.0, Z 240 / 400. BB is under the IA foot, so no bolts there | none |
| Mass (AIP + hardware) | 1.507 + 0.099 + 0.281 = **1.887 kg** | **1.648 kg** (−0.24 kg) |
| T 3.17.2 box top, CAD attitude | 336.5 | 337.5 (the AIP is 2.5 mm thinner, so the IA sits further rearward) |

- r2 change to A: the side bolts move from Y ±189 to ±187.0.
  - At ±189, e/D = 10.98 / 8.4 = 1.31, which fails T 10.1.4 (≥ 1.5). The AIP is primary structure under T 1.1.12.
  - At ±187.0, e/D = 1.54. The ISO 4762 head (dk 13) clears the IA side by 2.7 mm nominal, but only 0.16 mm at the +0.2 in IA tolerance. Measure the IA before drilling.
- If the jig also holds the width at 399 +0/−1, then e/D ≥ 1.5 and IA clearance are incompatible for A. That makes B the robust choice.

## Rule table
| Rule | Requirement | Value | Status |
|---|---|---|---|
| T 3.17.1 | IA assembly = IA + AIP | IA + AIP (A or B) | PASS |
| T 3.17.2 | forward of the front bulkhead | IA rear face on the AIP at X −587.5 (A) / −585.0 (B) | PASS |
| T 3.17.2 | ≥ 100 H × 200 W for 200 mm forward of the bulkhead | section at 200 mm: 238.0 × 148.0 (A), 236.5 × 146.0 (B) | PASS |
| T 3.17.2 | no part of the 100 × 200 × 200 volume > 350 above ground, any ready-to-race configuration | lowest box top 336.5 at CAD attitude. **At the car (d1) true static, front +10 mm** [S master handoff: front static +10; FW true static = CAD + 15.6]: pitch about the rear axle (WB 1550) lifts the box front by 15.05, giving **351.6 (A) / 352.6 (B)**. With the drawing angle tolerance (22.1°): 352.8 / 353.8 | **FAIL by 1.6 / 2.6 mm**: lead decision below |
| T 3.17.2 | cannot penetrate the bulkhead; mounted directly to the AIP; not bodywork; closed front | solid foam bonded to the AIP; AIP covers the full bulkhead | PASS |
| T 3.17.2 | not wider or higher than the AIP | 355.6 (+5.1 tol) ≤ 399.95; 304.8 (+5.1) ≤ 350.0 | PASS |
| T 3.17.3 | 1.5 mm steel or 4.0 mm Al; bolted = bulkhead outside size; not past the outside edges | A 4.0 Al at 399.95 × 350.00; B 1.5 steel welded at full size (more than the tube centreline) | PASS |
| T 3.17.5 | IA-to-AIP by ≥ 4 M8 8.8, or adhesive carrying 60 kN | bonded over 108 400 mm²: 60 kN needs only 0.55 MPa. Foam strength governs; bond to the face, not to the radii | PASS |
| T 3.17.6 | load path for off-axis impacts; segmented foam bonded | single-piece IA bonded over the full rear face; AIP bolted on 3 sides (A) or welded all round (B) | PASS |
| T 3.17.7 b1 | 1.5 mm steel welded full perimeter **or** 4 mm Al with ≥ 8 M8 8.8 | A: 8 × M8 8.8; B: welded | PASS |
| T 3.17.7 b2 | adhesive shear ≥ 24 MPa | specify a structural epoxy with TDS overlap shear ≥ 24 MPa, e.g. 3M DP460 (~31 MPa on Al) [A: confirm on the TDS for the AIP substrate]; abrade + solvent-clean the AIP; record the batch for the IAD | OPEN (purchase / spec) |
| T 3.17.7 b3 | T 3.19.4 met | see the T 3.19.4 row | PASS |
| T 3.17.7 b4 | diagonal if > 400 W and/or > 350 H | 399.95 W / 350.00 H (jig 349 +0/−1) → no diagonal. **0.05 mm width margin**: hold the width in the jig too | PASS (marginal width) |
| T 3.17.7 b5 | honeycomb must be pre-crushed | foam IA | N/A |
| T 3.18.1 | IAD report | standard IA: no test data; submit geometry, AIP, adhesive, T 3.19.4 calc | OPEN (paperwork) |
| T 3.19.4 | aero/sensors ahead of the bulkhead: 95 kN + mounting failure load ≤ 120 kN | FW r4 on F1 r2 arms. Weakest link = 4 × M4 8.8 arm-to-BB-tab bolts in single shear: 0.6·Rm·As = 0.6 × 800 × 8.78 = 4.21 kN each (EN 1993-1-8 αv 0.6, ISO 898-1) → 16.9 kN → **111.9 kN** (116.9 kN at Rm 1040 [A]). The M5 wing bolts (4 × 6.8 kN) are stronger and in series | PASS |
| T 3.19.4 | physical test if non-crushables are in the AIP front view | F1 arm top Z 155.0, FW Z max 153.0 < AIP bottom 158.1 → not in front view (3.1 mm) | PASS |
| T 3.20.2 | aero chassis attachment rearward of the AIP | F1 tab X −577.5..−542.5, behind the AIP rear face X −583.5 | PASS |
| T 10.1.4 | e/D ≥ 1.5 (primary-structure bolted joints) | A side 1.54, top 1.89; B no bolts | PASS (A after the r2 move) |
| T 10.2 | positive locking | ISO 7042 all-metal prevailing-torque nuts | PASS |
| Clearance | FW / F1 to the IA | F1 r2 min gap 8.9 mm, FW r4 30.0 mm | OK |

## Lead decision: T 3.17.2 350 mm
1. **Lower the front bulkhead in r6.3f** (BB/BT and the FBHS ends) by **3 mm for A / 4 mm for B**. This covers the 22.1° angle tolerance at front +10. The F1 tab moves down with BB, so the arm top stays 3.1 mm under the AIP. F1 arm r3 re-seats the FW at its current height, which keeps FW true static at 80 (T 2.1.4 ≥ 75).
2. **Cap the front static ride height at +8 mm** (nominal limit +8.95 for A / +8.29 for B; +8.1 / +7.5 with angle tolerance). There is no hardware change, but it costs about 2 mm of front floor/skid dynamic clearance and needs an MRSolve e133 re-check plus an aero-map shift.
3. Physical IA test: not justified.

**Recommendation:** option 1 with AIP B. B is 0.24 kg lighter, adds no holes in the bulkhead tubes and has no e/D or IA-edge conflicts. Also fix the front ride-height adjuster range so that +10 is the maximum ready-to-race setting.

## Files
- `MR003A_IA_001_StandardIA.step` / `_rh.step`: option A (foam, AIP, sleeves, bolts).
- `MR003A_IA_002_StandardIA_WeldedSteelAIP.step` / `_rh.step`: option B.
- `MR003A_IA_001_StandardIA.png`: side and front views, required volume and 350 line, bolts, F1/FW.
- Scripts in `scripts/ia_build_r2.py` and `ia_png_r2.py`; numbers in `ia_r2.json`.
