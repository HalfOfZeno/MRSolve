# MR003A_RULES_004 — Close-out audit (FS 2027 v1.0)

22 Nov 2026. Midnight Racing MR003. Car frame: X rearward from the front axle, Y left, Z up, mm; `_rh` = SolidWorks copy (Y_sw = −Y_car). Tags [S] / [C] / [A]. Weld basis 305 assumed; T 3.2.4 180 MPa open. Scores quoted on model B (capped / uncapped / FSG): 572.07 / 600.40 / 409.19 (e147).
Base: compliance r3b audit (`MR003_compliance_r3/MR003_rules_audit_r3b.*`, 84 rows) plus the close-out items in this workstream. Full table: `MR003A_RULES_004_CloseoutAudit.csv` (33 rows: **19 CLOSED, 13 OPEN, 1 reference**).

## 1. Swap-batch STEPs from this workstream
| STEP (car + `_rh`) | Replaces / adds |
|---|---|
| `MR003A_IE_007_ExhaustH2a` (12 bodies) | `MR003A_IE_007_ExhaustH2` / H1 in the assembly |
| `MR003A_IE_007_IntakeExhaustH2a` (22 bodies) | reference full IE (plenum stays `MR003A_IE_008_PlenumR1`) |
| `MR003A_IE_003_MufflerStrapsTailHanger` (14 bodies) | new |
| `MR003A_COL_005_RadiatorsConfigA5mm` (43 bodies; neck + isolators fixed, frame corners and duct lips still to trim in SolidWorks, R1b) | `MR003A_COL_002_RadiatorsConfigA` |
| `MR003A_FUEL_001_TankConcept` | tank r3 as issued (no change; `MR003A_FUE_004`) |
Other workstreams' STEPs for the same batch: steering r1d (`MR003_susp_r2/steering_r1d/MR003_steering_r1d_rh.step`, replaces STR_004 r1c), frame r6.3g6 (FRM_008).

## 2. Radiator / sidepod skin (R1, R2)
Clash set (release `MR003A_COL_002` vs `MR003A_BOD_002`, rh frame): solid 117 **RAD_FILLER_CAP_L** 1029 mm³ (the left filler neck, Ø52 × 36, top Z_rh 420.2 at the skin top; not a hose outlet), 123 **DUCT_EXIT_L** 31 mm³ (aft-top-outboard lip, X 855–870), 124 **RAD_FRAME_L** 45 mm³ (upper-outboard corner), 130 **RAD_ISOLATORS_L_3** 3 mm³, and the line contact DUCT_EXIT / POD_EXIT_STEP (0.03 mm³). **The right pod has the same four clashes** (DUCT_EXIT_R, RAD_FRAME_R, RAD_ISOLATORS_R_3 vs POD_SKIN_FORE_R). No hose crosses a skin, so no hose pass-through is needed; if the team ever keeps a radiator cap instead of the swirl pot, cut a Ø62 hole (neck OD + 2 × 5) with a rubber grommet.
Fix, radiator side only (no bodywork geometry change): **RAD_FILLER_CAP_L** top trimmed to Z_rh 413.5 (was 420.2): sealed plug boss (gap 5.04 mm); **RAD_ISOLATORS_L_3** moved 8 mm inboard along the frame top tube (Y_rh +8) (gap 5.61 mm); **RAD_ISOLATORS_R_3** moved 8 mm inboard along the frame top tube (Y_rh -8), mirror of L (gap 5.61 mm).
**R1b stays OPEN:** the frame corners and duct exit lips cannot be trimmed here. OCCT Booleans fail on the BSPLINE duct and welded-frame solids (cut returned a larger or invalid solid), and a rigid duct move would need 17.2 mm. Trim them in SolidWorks to the skin's inner face offset by 5 mm, and seal the duct lip with 5 mm closed-cell EPDM.
R2: delete the bodywork placeholder EXHAUST_SIDE_COVER_R and its four mounts on import (it closes the guard's vent path), and drop the 43 radiator copies inside BOD_002.

## 3. CV 1.3.3 / 1.3.4 and the T 10.2.2 finding (B1, B2)
T 10.2.2 accepts: safety wiring, cotter pins, nylon lock nuts (only where ≤ 80 °C), prevailing-torque lock nuts (DIN 980, ISO 7042, jet / K-nuts), locking plates, tab washers; "any locking mechanism based on pre-tensioning or an adhesive is not considered a positive locking mechanism" [S rules text]. **Nord-Lock wedge washers work by preload, so they are not accepted.**
- **Head flange → cylinder head (blind tapped holes): M6 8.8 ISO 4017 drilled-head bolts, safety-wired in pairs.** Tab washers are the alternative.
- **Runner foot → flange (10 × M5 8.8 with compression limiters): through-bolts with DIN 980 / ISO 7042 all-metal nuts, ≥ 2 full threads projecting (T 10.2.4).** Nylon nuts are excluded at the head (> 80 °C).
- Stays (CV 1.3.4): NR bobbins in shear take engine motion and chassis torsion; 33 N per stay at 3 g + 2 g × 1.15, 6061 bracket FoS ≈ 5 [C]. **OPEN:** head bolt pattern (measure the stock PC37 insulators, then drill the flange).

## 4. Muffler straps and tail hanger (S1, S2) — `MR003A_IE_003`
- Strap A: 4130 3 mm tab on DHb–PM_R at Y −140 (Z 408.5), wire-mesh isolator Ø25 × 15 M6, 304 3 × 25 bracket (arm 45 mm), 304 1.5 × 25 band at Y −158 with an M6 pinch lug.
- Strap B: the same at Y −175 (Z 390.4), band at Y −193. The can CG (Y −151.5, plus the tail share) sits between the bands.
- Tail hanger: horizontal tab on CT_R–CU_R at Z 481 (above the guard, top Z 470.8), isolator Y −283, bracket down to a band on the tail at X 1420 (aft of the C2 bend), through 30 × 6 slots in the reflector and guard.
- Loads [C, frame design-case basis 3 g + 2 g × 1.15]: about 40 N per strap; bracket ≤ 46 MPa against 304 at 400 °C ≈ 120 MPa [A, handbook class value] (FoS ≈ 2.6).
- Sweep result: swept -30 / +32.7 mm wheel travel, rear-left mirrored (ie/sweep_straps.py): hot band to rocker r2 44.5, to damper 46.3, bracket to rocker r2 32.5 mm; tail hanger band to upper wishbone 49.6 mm; static: isolators 4.5 mm (straps) / 2.8 mm (hanger) to their host tube, 34.4 / 44.7 mm to the can, hanger isolator 25.4 mm outside the guard. Total mass 0.561 kg.

## 5. Main-hoop brace angle (M1)
nominal 30.50 deg (side view 31.45); sensitivity CT X +0.148 deg/mm, CT Z +0.087, MB X -0.148, hoop lean 0.97 deg/deg. Worst case: r3b spec CT X -1/+0 -> 29.89 deg (FAILS); CT X -0/+2 -> 30.04 deg (PASS).
**Jig spec (closes T 3.11.3):** CT_L/R X 1386.6 **+2 / −0** (never forward), Y/Z ±1; MB ±0.5; MH legs plumb within 0.25° (4.8 mm over 1096 mm). Inspect the built included angle ≥ 30.0° with a digital protractor. Removable braces: M10 10.9 per end (T 3.16.4 ✓), locked with DIN 980 all-metal nuts.

## 6. Front rocker r1 FE (FR1)
Method: 1 mm hex voxels (93 922 elements, 7075-T651, E 71.7 GPa), bearing seats fixed (HK1516 × 2, flush in the 55 mm hub [A]), M8 pin loads as half-cylinder bearing pressure on both clevis cheeks. Loads: `r6p3e_pickup_loads_by_case.csv` (e062, 14 cases) [S], ×1.0019 to the (d2) mass, re-balanced on the F05C geometry. The damper force acts along the F05C damper axis; the pushrod force comes from the moment balance about the pivot and is **5.09 kN unfactored**, against 4.40 kN from the CSV sum, so the conservative value is used.
Result: ggv case 5R (x1.5): pushrod 7642 N design, vM p99.5 177 MPa, peak away from contacts 394 MPa, max defl 0.75 mm; rare case 11L (x1.15): pushrod 4755 N, p99.5 110 MPa. FoS on Sy 440 (p99.5): 2.49 at design load, 3.73 unfactored. The single-voxel peak 394 MPa sits at the hub face next to the rigid bearing seat (local w 28, r 21): a BC / stair-step artefact (FoS 1.12 factored, 1.68 unfactored even taken at face value). Fatigue: unfactored bulk 118 MPa vs about 159 MPa for 7075-T6 at 5e8 cycles [S Shigley class value, as rear rocker r2]: pass.
Bearings: worst radial 5877 N → s0 = 2.45 on C0r 14.4 kN [S]; axial ≤ 418 N to thrust washers. Status **CLOSED**. Re-check when the ARB rocker r2 lands (ARB is OPEN, no workable layout).

## 7. Parts not in the SolidWorks assembly (A1) — `C:\MR003_CAD\MR003A_release\`
| Release | Source STEP |
|---|---|
| `MR003A_BOD_002_BodyworkConfigA.step` | `bodywork\r1\MR003_bodywork_r1_A_rh.step` (apply R2 on import) |
| `MR003A_BRK_003_BrakeLinesMCBias69.step` | `systems\r2\MR003_brake_lines_r2_rh.step` |
| `MR003A_ELE_004_LVElectricalLowHarness.step` | `systems\r3\MR003_LV_electrical_r3_rh.step` |
| `MR003A_ENG_002_CBR600RRPC37NoStockIntake.step` (use this one) | `MR003_Engine_rh.step` (ENG_001, stock intake in) |
| `MR003A_PED_003_PedalBoxConcept.step` | `systems\r2\MR003_pedal_box_r2_rh.step` (placeholder; measure the team box) |

## 8. Steering r1d skeleton diff (ST1)
`MR003A_RULES_004_SkeletonDiff_SteeringR1d.csv`: REPLACE / ADD rows with old and new coordinates. TRO (−86.819, ±553.334, 345.328); rack r1c (+3.2512 X / +1.0742 Z) so RS/RK/TRI/clamps/pinion follow; column U1–U3 and wheel r1c; stops ±27 (PARAM RACK_STOP_MM); TRI tab load 1226 → 1560 N (arm 83.1 → 65.3). It does not touch the r6.3g6 bulkhead rows.

## 9. OPEN items (each needs a measurement, a purchase, or a lead / official decision)
- **R1b Radiator frame upper-outboard corners + duct exit lips (L and R) vs pod skin** (bodywork fit, 5 mm rule (team)): frame corner 45 mm3, duct lip 31 mm3 overlap each side, unchanged in COL_005: OCCT Booleans fail on these BSPLINE / welded-frame solids and a rigid duct move would need 17.2 mm. Next: SolidWorks (after approval): in the native SLDPRTs offset the pod skin inner face 5 mm and trim the frame corner (chamfer) and the duct exit lip to it; fit a 5 mm EPDM seal at the lip
- **B1b Head flange bolt hole pattern** (CV 1.3.3): not in the data (stock PC37 insulator pattern). Next: Measure the stock insulator pattern (template), drill the 6061 flange, re-check e/D and the 7.5 mm flange-to-cam-cover gap
- **H1 SolidWorks computer-use approval** (-): lead action. Next: Lead re-approves SOLIDWORKS 2025 for computer use; everything SolidWorks waits on it
- **H2 FW r4 pick (fw.M vs fw.L)** (T 8 / T 2.1.4): lead decision. Next: Lead picks after the r4 validation report
- **H3 Measurements: NARRco rack, team pedal box, PC37 coolant ports, Lifeline QR drawing, clutch cable** (T 2.8.3, T 3.20, T 6.1.10): physical measurement. Next: Measure per the seat-buck / rack sheets
- **H4 Rules questions to officials (T 4.2.3, T 3.8.7, tube fairings, bolted 7075 carrier plates as triangulation, LVMS height, T 2.8.9, T 5.4.4, T 4.7.3)** (-): official ruling. Next: Send the list to the FS rules desk
- **H5 Lap + anti-sub anchorage (FAIL in r3b)** (T 4.5.3 / T 4.5.4): fix designed (2 mm 4130 sleeve 250 mm at FL1, +0.42 kg/side, compliance_r3); parked by the lead. Next: Lead un-parks and approves the sleeve
- **H6 Weld allowable basis** (T 3.2.4): weld basis 305 assumed; T 3.2.4 180 MPa open; 21 members > 1 on 180 (FRM_007). Next: Lead / official decision on the basis
- **H7 Tube wall / mill certificates** (T 3.2.1 / T 3.2.2): purchase documents. Next: Get mill certs; measure 30 x 2.0 and 31.75 x 1.245 walls
- **H8 Noise** (CV 3.2.1): muffler internals + sound test. Next: Design internals after OpenWAM; sound test
- **H9 OpenWAM tail length / 4-2-1 vs 4-1** (handoff 5A.7): needs cam lift curves + port data. Next: Team measures cam lift (dial + degree wheel)
- **H11 ARB** (-): no workable layout yet, no CAD (ARB workstream). Next: ARB workstream; front rocker FE re-check when it lands
- **H21 Mentor deck, dashboard import, post-freeze refactor, git commit** (-): need MATLAB runs / lead. Next: after the swap batch; commit only with the lead

## 10. Files
`MR003A_RULES_004_CloseoutAudit.md/.csv`, `MR003A_RULES_004_SkeletonDiff_SteeringR1d.csv`, `MR003A_IE_003_MufflerStrapsTailHanger(.step/_rh)`, `MR003A_IE_007_*H2a*`, `MR003A_COL_005_*` (if issued), `scripts_closeout.zip` (all close-out scripts: ie/, rad2/, frk/, strap/, steer/, mhb/, rules/).
