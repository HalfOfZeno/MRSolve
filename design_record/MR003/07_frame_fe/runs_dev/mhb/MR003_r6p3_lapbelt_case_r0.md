# MR003 r6.3 - lap belt case and fix (r0, 20 Nov 2026)

Follow-up to `MR003_r6p3_check_and_removable_braces_r0.md` section A.4. Jobs c000-c003 in `runs\_dev\mhb\mrq`; shadow `mhbStrengthX.m` (= mhbStrength + extra nodal load cases). MATLAB queue stopped.

## 1. Loads and method
The loads are in the rules, not only in the SES (FS Rules 2027 v1.0, T 4.5 Driver's Harness Attachment):
- T 4.5.3: "It must be proven that the attachments for shoulder and lap belts can support a load of 13 kN and the attachment points of the anti-submarine belts can support a load of 6.5 kN."
- T 4.5.4: "If the lap belts and anti-submarine belts are attached less than 100 mm apart, these must support a total load of 19.5 kN."
- T 4.5.2: brackets with two 8 mm grade 8.8 fasteners. T 4.5.5: physical test only if the tabs are not steel of at least 1.6 mm; "worst case for the range of the angles".
- T 5.3.1: the mounting structure must meet T 3.2 (Table 2 harness attachment: wall 1.2, A 119 mm2, I 8509 mm4). T 5.4.4: lap belt 45 to 65 deg to the horizontal in side view for an upright position (T 5.1.3: seat back 30 deg or less from vertical); T 5.4.5: 60 to 80 deg reclined. T 5.6.1: anti-submarine belts vertical to 20 deg rearward from the groin, about 100 mm apart, or at or near the lap belt anchorages.
- The rules give no load direction beyond the belt angles and no boundary condition. NOT VERIFIED: what the FS SES sheet asks for a steel tube frame (the SES in the project is the FSAE one). T 4.5.3 says "attachments": read narrowly it covers tab, bolt and weld only; here the tube structure behind the tab is checked as well.
Method: belt forces as an extra load case of the suite's own strength chain, **inertia relief** as the 14 cases (car free, support residual 1e-13), the 75 kg driver taken out of the inertia masses because the belts are the driver's load (with the driver left in, the numbers are 8 to 12 % lower). 13 kN per lap belt at FL1 / FL1_ at 58.5 deg (FL1 to the Percy hip 721.18 / 211.37) and at the limits 45 and 65 deg; worst of the three quoted. 19.5 kN = x 1.5 (linear). Utilisation = von Mises / 305 MPa, no safety factor, at the node and at the tip of an 80 mm gusset; buckling with K 0.8, SF 1.

## 2. Result for r6.3 as drafted
Still fails: lower SIS rail F1-FL1-FL2-M1 at **5.65 x yield at the node (4.30 with gussets)** for 13 kN, rail moment 1300 to 1400 N m against a plastic moment of 353 N m. (Held-bulkhead figure was 6.4.) The cross tube FL1-FL1_ is at 0.16: the tube is fine, the node under it is not supported.

## 3. Belt angles (T 5.4.4), hip point (721.18, 211.37)
Seat back (hip to shoulder) 29.0 deg from vertical: upright by 1.0 deg. Anchor window on the lower rail (z 82.7): x 781.2 to 849.8.

| anchor | x | angle | T 5.4.4 (45 to 65) |
|---|---|---|---|
| FL1 (drafted) | 800 | 58.5 deg | ok |
| FL2 (cross tube moved there) | 960 | 28.3 deg | fails |
| M1 (main hoop base, triangulated) | 1218.1 | 14.5 deg | fails |
| XN (new crossing node) | 917.2, z 167.7 | 12.6 deg | fails |
| F1 | 144.7 | forward of the hip | fails |

No existing triangulated node lies in the window, and FL2 is an unsupported rail point like FL1. The anchorage has to stay at FL1 and FL1 has to be supported. If the seat back ends up over 30 deg the position is "reclined" and FL1 (58.5) falls outside 60 to 80: window x 743.9 to 795.5.

## 4. Candidates (new members 31.75 x 1.245, the only stocked size besides 30 x 2.0 that meets the harness class; no existing node moves)

| candidate | added tube, kg | K in / out, N m/deg | 14 cases: FAIL / gusset members / hot ends / worst U_STATIC | 13 kN: node / gusset | 19.5 kN: node / gusset / buckling |
|---|---|---|---|---|---|
| C0 r6.3 as drafted | 0 | 983.1 / 822.7 | 0 / 22 / 26 / 0.875 | 5.65 / 4.30 | 8.5 / 6.5 / 0.17 |
| C5 strut FL1-XN to the SIS diagonal | 0.27 | 1000.3 / 835.5 | 0 / 21 / 25 / 0.852 | 3.76 / 3.03 | 5.6 / 4.5 |
| C4 vertical strut FL1 to F8-M1 and to the upper side tube F8-M8 at x 800 | 0.57 | 1016.6 / 845.1 | 0 / 19 / 23 / 0.846 | 2.35 / 1.43 | 3.5 / 2.1 |
| C1 FL1-XN-M8 (rear diagonal, node XN on F8-M1) | 0.97 | 1034.8 / 856.4 | 0 / 20 / 24 / 0.850 | 1.24 / 0.79 | 1.86 / 1.19 |
| C2 FL1-F8 (forward diagonal) | 1.36 | 1018.4 / 848.2 | 0 / 20 / 24 / 0.849 | 1.65 / 1.17 | 2.5 / 1.8 |
| C6 FL1-F8 + FL1-XN | 1.63 | 1037.2 / 861.4 | 0 / 20 / 24 / 0.848 | 1.25 / 0.88 | 1.88 / 1.32 / 0.33 |
| C8 = C3 without the cross tube FL1-FL1_ | 1.84 | 1136.9 / 911.2 | 0 / 21 / 27 / 0.904 | 1.00 / 0.64 | 1.50 / 0.96 / 0.19 |
| **C3 FL1-XN-M8 + FL1-F8** | **2.33** | **1178.2 / 941.2** | 0 / 19 / 23 / 0.847 | 0.94 / 0.59 | **1.41 / 0.88 / 0.19** |

Why one member is not enough: a strut to the middle of another tube (C4, C5) only shares the bending between tubes; one diagonal (C1, C2) holds FL1 but leaves secondary bending near yield at 13 kN and over it at 19.5 kN. Two diagonals make FL1 a truss node; the remaining worst ends are in the rear cage (CL-PB 1.41 at the node, 0.88 at the gusset it already has), loaded by the engine's inertia.

## 5. Recommendation: C3
Add both sides: FL1-XN (145 mm), XN-M8 (373 mm), FL1-F8 (725 mm), with a new node XN = (917.198, +-273.497, 167.721) where FL1-M8 crosses the SIS diagonal F8-M1 (F8-M1 becomes F8-XN + XN-M1). All in the side plane of the frame (no member crossing warnings in bfeBuild).
- Lap belts and anti-submarine belts both at the FL1 nodes (T 5.6.1 second set-up); the 19.5 kN of T 4.5.4 is then the design load: worst 0.88 of yield with the gussets r6.3 already has; new members 0.68 to 0.69 at the node, buckling 0.19. One end goes over 1.0 at the node without being a 14-case hot end: CU-PM at PM 1.02 (0.69 at a gusset tip; 310 MPa, under the 365 MPa ultimate).
- 14 cases: 0 FAIL; hot ends 26 -> 23 (F1-FL1 at F1, F1_-FL1_ at F1_ and M1_-CL_ at CL_ drop out); worst U_STATIC 0.847 (PL-PX); worst U_BUCKLING 0.244 (F1-F1_).
- K 983.1 -> 1178.2 engine in, 822.7 -> 941.2 engine out.
- Mass: tubes 30.10 -> 32.43 kg; gussets 23 x 0.080 = 1.84 kg; total about 34.27 kg (r6.3 as drafted 32.18, r6.2 31.48).
- If 13 kN only had to be shown (anti-submarine belts anchored 100 mm or more away on their own supported structure), C1 with gussets on FL1-XN would do at +0.97 kg; no such anchorage exists on this frame.
- C8 saves 0.49 kg by deleting the cross tube but ends at 0.96 with 27 hot ends: not worth it.
C3 hot ends, 14 cases (end util): F7-F8@F8 1.096; F7_-F8_@F8_ 1.102; PL-PU@PL 2.173, @PU 2.690; PL_-PU_@PL_ 2.175, @PU_ 2.695; M1-CL@CL 1.018; CL-CU@CL 1.090; CL_-CU_@CL_ 1.084; CL-PB@CL 1.283, @PB 1.226; CL_-PB_@CL_ 1.292, @PB_ 1.221; PB-PM@PM 1.268; PB_-PM_@PM_ 1.200; DLb-PB_@PB_ 1.383; DHb-PM_@PM_ 1.149; BT-BX@BX 1.073; BT_-BX@BX 1.080; BX-PU_@PU_ 1.005; BX-PU@PU 1.004; PL-PX@PX 1.143; PL_-PX@PX 1.136.

## 6. Files
- `MR003_r6p3_lapbelt_fix_rows_to_add.csv`: the 2 POINT and 10 MEMBER rows (and the 2 rows to delete).
- `MR003_frame_r6p3_lapbeltC3_skeleton_U.csv`: the r6.3 skeleton with those rows in place and U_STATIC / U_BUCKLING filled for all 91 MEMBER rows and both HOOP rows (hoop = worst piece). Four rows keep their r6.2 value because they are plate / link stand-ins: M8_R-EA, M8_L-EB, ME_R-EA, ME_L-EB. META and GUSSET rows are not updated.
- `r6p3_C3_fe_members.csv`: FE table (148 elements) with the 19.5 kN belt columns.

## 7. Not done / open
- Shoulder belts (13 kN each on the r6.2 bar M3-M3_) with inertia relief: not re-run; held-bulkhead figure 4.6 x yield stands as information.
- Tabs, bolts and welds of the belt brackets at FL1 (T 4.5.2).
- Cockpit template and seat clearance of FL1-F8 and FL1-XN-M8: they lie in the side plane with F8-M1; not checked against the seat or the driver's hips.
- Removable-brace numbers (K -0.3 %) were computed on r6.3 as drafted, not on C3.
- Seat back angle margin of 1.0 deg to "reclined".
