# MR003 r6.3 structural check and removable main hoop braces - r0 (paused 20 Nov 2026, 02:4x Dubai)

Rules: Formula Student Rules 2027 v1.0 (FS). Frame FE: MRSolve beam FE, shadow copies in `runs\_dev\mhb\` (mhbStrength / mhbFrameFE / mhbTorsion / mhbRelease), own MATLAB queue `runs\_dev\mhb\mrq` (jobs b000-b006, outputs in `mrq\out`). Regression of the shadow code on r6.2: utilisations identical to the stored r6.2 result, K 777.23 / 653.67 N m/deg (job a005).
Allowables as r6.2: 305 MPa / 1.5 recurring, / 1.15 rare; welded ends by gusset credit (80 x 1.6 gusset); buckling SF 2, K 0.8. 14 load cases (6 lap-sim, 4 bump 3 g, 4 curb 3 g + 2 g).
Status: Task A solved; Task B solved in FE and sized by hand; sections marked NOT DONE carry the next step.

## A. r6.3 check

r6.3 = r6.2 with (1) FB_L / FB_R at (144.7189, +-108.068, 689.946) on the R150 bend of the front hoop (coordinator update; FB centre 29.1 mm below the hoop top surface, brace BT-FB 743.1 mm, was 734.8), (2) FL1-FL1_ 31.75 x 1.245, (3) HR-HR_ 25.4 x 1.245 at z 916 (main hoop leg split at HR).
Two idealisations of the front hoop top were run. Model B (bend as 6 chords on the R150 arc) is the reference; model A (chords F8-FB-FT, as the skeleton nodes) is the cross-check.

### A.1 Result

| | r6.2 | r6.3 model B (reference) | r6.3 model A | FB at +-136.641 / 672.5 (comparison only, model B) |
|---|---|---|---|---|
| K, engine in, N m/deg | 777.2 | **983.1** (+26.5 %) | 988.9 | 903.7 |
| K, engine out, N m/deg | 653.7 | **822.7** (+25.9 %) | 827.4 | 757.9 |
| members FAIL | 0 | **0** | 0 | 0 |
| members needing gussets / hot ends | 20 / 28 | 22 / 26 | 22 / 26 | 22 / 26 |
| worst U_STATIC (tubes) | 0.902 | 0.875 (F1_-FL1_) | 0.873 | 0.866 |
| worst U_BUCKLING | 0.245 | 0.248 (F1-F1_) | 0.248 | 0.248 |

Where the K gain comes from (model B): FB move 777 -> about 943 (r6.2 topology with FB at z 690: 943.5, job a008); FL1-FL1_ +36 (947.0 without it); HR-HR_ +3.8 (979.3 without it). The r6.2 figure of 777 belonged to a brace that landed on a hoop corner that does not exist; K is sensitive to where the brace meets the bend (866 at z 672.5, 983 at z 689.9 for the same members), so the as-built brace position must be held.

Verdict changes against r6.2 (both models agree):
- F1-FL1: ok -> gusset (end util at F1 0.989 -> 1.021; U_STATIC 0.875 -> 0.853).
- M1_-CL_: ok -> gusset (end util at CL_ 0.995 -> 1.004; U_STATIC 0.535 -> 0.541).
- Hot ends that disappear: F7-F8 at F7 and F7_-F8_ at F7_ (end util at F8 falls 1.130 -> 1.068 / 1.144 -> 1.076, still hot at F8), PL-PX at PL and PL_-PX at PL_.
- No member changes to FAIL. Net hot ends 28 -> 26.
r6.3 hot ends (end util): F7-F8@F8 1.068; F7_-F8_@F8_ 1.076; F1-FL1@F1 1.021; F1_-FL1_@F1_ 1.050; PL-PU@PL 2.162, @PU 2.669; PL_-PU_@PL_ 2.164, @PU_ 2.674; M1-CL@CL 1.022; M1_-CL_@CL_ 1.004; CL-CU@CL 1.096; CL_-CU_@CL_ 1.091; CL-PB@CL 1.292, @PB 1.247; CL_-PB_@CL_ 1.302, @PB_ 1.238; PB-PM@PM 1.267; PB_-PM_@PM_ 1.200; DLb-PB_@PB_ 1.391; DHb-PM_@PM_ 1.140; BT-BX@BX 1.081; BT_-BX@BX 1.088; BX-PU_@PU_ 1.002; BX-PU@PU 1.001; PL-PX@PX 1.147; PL_-PX@PX 1.137.

### A.2 U_STATIC / U_BUCKLING, changed and new members (model B, 14 cases)

U_STATIC = gusset-credited utilisation (the skeleton column); end util = at the node without gusset.

| member | tube | end util | U_STATIC | U_BUCKLING | r6.2 U_STATIC / U_BUCKLING | governing case |
|---|---|---|---|---|---|---|
| BT-FB | B | 0.458 | 0.381 | 0.038 | 0.404 / 0.016 | max lateral |
| BT_-FB_ | B | 0.461 | 0.381 | 0.039 | 0.414 / 0.017 | max lateral |
| F8-FB (hoop, worst of 4 arc pieces) | H | 0.551 L / 0.559 R | 0.364 L / 0.371 R | 0.001 | 0.405 / 0.413 | brake + lateral |
| FB-FT (hoop, worst of 3 arc pieces) | H | 0.558 / 0.557 | 0.510 / 0.508 | 0.000 | 0.361 / 0.365 | brake + lateral |
| FT-FT_ | H | 0.280 | 0.199 | 0.000 | 0.174 | brake + lateral |
| BT-BT_ | B | 0.427 | 0.305 | 0.000 | 0.371 | brake + lateral |
| BT-F8 / BT_-F8_ | C | 0.340 / 0.355 | 0.329 / 0.342 | 0.097 / 0.090 | 0.373 / 0.391; 0.077 / 0.070 | brake + lateral |
| BT-PL / BT_-PL_ | C | 0.358 / 0.359 | 0.264 / 0.265 | 0.044 / 0.043 | 0.263 / 0.264 | brake + lateral |
| BT-BX / BT_-BX | N | 1.081 / 1.088 | 0.739 / 0.744 (gusset) | 0.102 | 0.792 / 0.797 | brake + lateral |
| BB-BT / BB_-BT_ | B | 0.221 / 0.222 | 0.124 / 0.125 | 0.000 | 0.125 / 0.126 | brake + lateral |
| F7-F8 / F7_-F8_ | H | 1.068 / 1.076 | 0.389 / 0.395 (gusset) | 0.000 | 0.447 / 0.456 | brake + lateral |
| F8-M8 / F8_-M8_ | B | 0.505 / 0.515 | 0.445 / 0.448 | 0.101 / 0.099 | 0.601 / 0.620; 0.104 / 0.110 | brake + lateral |
| F8-M1 / F8_-M1_ | B | 0.450 / 0.458 | 0.417 / 0.424 | 0.116 / 0.101 | 0.513 / 0.532 | max lateral |
| PL-F8 / PL_-F8_ | C | 0.561 / 0.555 | 0.503 / 0.503 | 0.037 / 0.038 | 0.576 / 0.582 | max braking |
| F1-FL1 / F1_-FL1_ | B | 1.021 / 1.050 | 0.853 / 0.875 (gusset) | 0.085 / 0.085 | 0.875 / 0.902; 0.191 / 0.188 | brake + lateral |
| FL1-FL2 / FL1_-FL2_ | B | 0.424 / 0.448 | 0.339 / 0.337 | 0.028 / 0.028 | 0.350 / 0.351; 0.175 / 0.171 | brake + lateral |
| FL2-M1 / FL2_-M1_ | B | - | 0.267 / 0.286 | 0.027 / 0.026 | 0.401 / 0.425; 0.162 / 0.159 | - |
| **FL1-FL1_ (new)** | B | 0.844 | **0.601** | 0.002 | new | brake + lateral; M 149.8 N m |
| **HR-HR_ (new)** | C | 0.161 | **0.109** | 0.002 | new | max lateral; M 20.7 N m |
| M3-HR / M3_-HR_ (hoop leg, new split) | H | 0.163 / 0.165 | 0.119 / 0.122 | 0.001 | (M3-MB 0.123 / 0.126) | max braking |
| HR-MB / HR_-MB_ | H | 0.110 / 0.103 | 0.071 / 0.071 | 0.001 | (M3-MB 0.123 / 0.126) | max braking |
| MB-CT / MB_-CT_ | B | 0.163 / 0.166 | 0.105 / 0.110 | 0.002 | 0.112 / 0.117 | max braking |
| CT-M8 / CT_-M8_ | C | 0.153 / 0.139 | 0.137 / 0.124 | 0.014 | 0.175 / 0.161 | brake + lateral |
| M8-CU / M8_-CU_ | C | - | 0.453 / 0.408 | - | 0.515 / 0.467 | - |
| F7-HX / F7_-HX | N | 0.615 / 0.599 | 0.494 / 0.483 | 0.037 / 0.036 | 0.604 / 0.588 | brake + lateral |

All members, both models: `runs\_dev\mhb\r6p3_FB108_members_modelA.csv` and `...modelB.csv` on the laptop (member, tube, L, end util, U_STATIC, status, hot ends, U_BUCKLING, Nmax, Mmax, cases, r6.2 values). The comparison run with FB at +-136.641 is `r6p3_members_model*.csv`.
NOT DONE: copy of these CSVs to the cloud folder and writing the U columns into the r6.3 skeleton CSV. Next step: read `r6p3_FB108_members_modelB.csv`; for hoop rows take the worst arc piece.

### A.3 Mass

Added tube: FL1-FL1_ 523.1 mm x 0.936 kg/m = 0.490 kg; HR-HR_ 482.3 mm x 0.742 kg/m = 0.358 kg; BT-FB +8.3 mm each = 0.016 kg. Tubes 29.24 -> **30.10 kg**. Gussets by the r6.2 count (0.080 kg per hot end): 26 ends = 2.08 kg (was 2.24). Total 31.48 -> **32.18 kg**. (The FE tube total moves by a different amount because the hoop chords change length; the real hoop tube is unchanged.)

### A.4 Extra cases: driver restraint and head restraint (job b005)

Rule loads. FS T 4.5.3: "It must be proven that the attachments for shoulder and lap belts can support a load of 13 kN and the attachment points of the anti-submarine belts can support a load of 6.5 kN." T 4.5.4: lap and anti-submarine belts attached less than 100 mm apart "must support a total load of 19.5 kN". T 5.7.3: "The head restraint and its mounting must withstand a force of 890 N applied in the rearward direction at any point on its surface." Tube sizes: T 3.2.1 Table 2 (harness attachment: wall 1.2, A 119 mm2, I 8509 mm4; 31.75 x 1.245 has 119.3 / 13 898: passes; shoulder harness bar class = hoop class).
Method: linear beam FE of model B, loads at nodes, elastic von Mises against 305 MPa without a safety factor. ASSUMPTIONS: frame held at the four front bulkhead corners; lap belt along FL1 -> Percy hip (58.5 deg above horizontal, inside the 45 to 65 deg of T 5.4.4); shoulder belt along bar -> Percy shoulder (5.4 deg, inside T 5.5.5); shoulder mounts at y +-102.5 (T 5.5.4: 180 to 230 mm apart); anti-submarine points at y +-50 (T 5.6.1, about 100 mm apart); head restraint pad 150 x 150 centred on the tube.

| case | worst members | sigma vM, MPa | sigma / 305 | note |
|---|---|---|---|---|
| H5 head restraint 890 N at the tube centre | HR-HR_ | 134 | 0.44 | M 72.3 N m; moves 2.3 mm |
| H6 890 N, 75 mm above the tube (pad edge) | HR-HR_ | 143 | 0.47 | torque 33.4 N m per side |
| H7 890 N at the pad corner (y +75, z +75) | HR-HR_ | 201 | 0.66 | main hoop leg 70 MPa, MB-CT 62 MPa |
| H1 lap belts 13 kN each at FL1 / FL1_ | FL2-M1, FL1-FL2, F1-FL1 (lower SIS rail) | 1943 / 1825 / 1765 | **6.4 / 6.0 / 5.8** | rail M 1453 to 1558 N m (Mp of 31.75 x 1.245 = 353 N m at 305 MPa); FL1 moves 42 mm; FL1-FL1_ itself 33 MPa |
| H2 19.5 kN each at FL1 / FL1_ (T 4.5.4) | same | x 1.5 | **9.6 / 9.0 / 8.7** | |
| H3 anti-submarine 6.5 kN each at y +-50 on FL1-FL1_ | FL1-FL1_ | 1205 | **3.95** | M 1053 N m, Mp 353 N m |
| H4 shoulder belts 13 kN each on M3-M3_ | M3-M3_, M8-M3 | 1412 / 1393 | **4.6** | M 1619 N m, Mp of 30 x 2 = 479 N m. Bar unchanged from r6.2 |

Reading:
- **Head restraint tube HR-HR_ 25.4 x 1.245 passes** T 5.7.3 at any point of the pad (worst 201 MPa, 0.66 of 305; under the 180 MPa welded value except at the pad corner load point, which is at mid-span, not at a weld).
- **FLAG: the lap belt node FL1 is a mid-span point of the lower side-impact rail F1-M1 (1073 mm, no member leaves FL1 upward).** The new lateral tube meets T 3.2.1 by size and is lightly stressed, but the rail it loads does not carry the 13 kN of T 4.5.3 in this FE by a factor of about 6 (elastic). The vertical part of the belt load (11.1 kN per side) can only bend the rail.
- **FLAG: anti-submarine belts on the middle of FL1-FL1_ do not work** (3.95 x yield in bending). The T 5.6.1 second set-up (anchorage at or near the lap belt anchorages) puts them at the rail nodes; with x 800 against Percy hip x 721 the first set-up (vertical to 20 deg rearward from the groin) is not met by this tube anyway.
- The shoulder bar result is information on the r6.2 design: a straight bar of hoop-class tube is what T 3.2.1 / T 5.5.1 require; the beam check at 13 kN per belt fails elastically (4.6). NOT VERIFIED here: what the FS SES sheet asks for the bar (T 5.5.3); the SES file in the project is the FSAE one.
- Candidate supports for FL1 (job b006, same assumptions, new members 31.75 x 1.245, no node moves): (a) FL1-M8 with a node where it crosses F8-M1 at (917.2, 273.5, 167.7): +0.97 kg, worst 669 MPa (2.19), K 1034.8 / 856.4; (b) FL1-F8: +1.36 kg, FL1-F8 327 MPa (1.07), K 1018.4 / 848.2; (c) both: +2.33 kg, 289 MPa (0.95) in the new member, K 1178 / 941. In (b) and (c) the worst members become the front bulkhead support (BB-PL 475 MPa, BT-F8 448 MPa), which is the bulkhead restraint assumption talking.
NOT DONE: the restraint cases with inertia relief (car free, as the 14 cases) instead of the held bulkhead, and a closed support for FL1. Next step: add `opts.extra` load cases to `mhbStrength` after `frameLoadCasesFE` (nodes FL1 / FL1_, 13 kN along [-0.5224 0 0.8527]) and re-run (a) to (c).

### A.5 Notes on the model
- The main hoop top is idealised the same way the front hoop was: FE node MT (y 150, z 1306.6) is about 65 mm outside the real R150 bend (control corner y 143.24; the leg is straight up to z 1193.1, 14.6 mm above MB). Nothing attaches there, so only the stiffness idealisation is affected. Not corrected in r6.3.
- Three FE warnings (engine stand-in members crossing) are the r6.2 ones.

## B. Removable (bolted) main hoop braces

### B.1 Members
Braces: MB_L-CT_L and MB_R-CT_R, 31.75 x 1.245, 332.6 mm, from the hoop leg node MB (1218.09, +-175.26, 1178.9) to CT (1386.59, +-255.0, 903.42). Included angle to the hoop leg 30.50 deg (T 3.11.3 needs at least 30: 0.5 deg margin, unchanged); MB is 142.7 mm below the hoop top surface (limit 160). Supports (T 3.11.5): CT-M8, CT-CU, M8-CU, M1-CL, CL-CU, M1-CU (25.4 x 1.245). Welded-brace forces in the 14 cases: axial -343 to +326 N factored, end moments about 30 N m; the braces hold 0.5 % of the torsion strain energy, 92 % of it in bending.

### B.2 Rules (FS 2027 v1.0)
- T 3.16.1: "If two parts of the primary structure are bolted together, each attachment point between the two parts must be able to carry a load of 30 kN in any direction."
- T 3.16.3: minimum two 8 mm grade 8.8 critical fasteners per attachment point and 2 mm steel backing plates.
- T 3.16.4: "For the attachment of front hoop bracing, main hoop bracing and main hoop bracing support to the primary structure the use of one 10 mm metric grade 8.8 bolt is sufficient, if the bolt is on the centerline of the tube, see Figure 10."
- T 10.1.2 / T 10.1.3: steel, grade 8.8 or better, hexagon bolt (ISO 4014 / 4017) or socket head cap screw. T 10.1.4: edge distance e/D of 1.5 or greater. T 10.1.5: not lower than the rollover protection envelope.
- T 10.2.1 / T 10.2.2 / T 10.2.4: positive locking (safety wire, cotter pin, nylon lock nut only below 80 degC, prevailing torque lock nut DIN 980 / ISO 7042, locking plate, tab washer); two full threads through the nut.
- T 3.11.4 braces straight; T 3.8.5 plates welded to a roll hoop at least 2 mm steel; T 3.2.3 holes in primary structure go into the SES; T 3.9.1 main hoop uncut.
- 30 kN is taken against ULTIMATE strength (T 3.2.4: 365 MPa parent, 300 MPa welded). Reason: the rule-minimum brace tube (A 119 mm2) reaches the welded yield of 180 MPa at 21.5 kN and the welded ultimate at 35.8 kN, so the rule cannot mean yield. The 14 service cases keep the frame's own factors.

### B.3 Joint concept
What the rule books describe: FSAE 2027 F.5.12.2 allows only a Double Lug Joint or a Sleeved Butt Joint for mechanically attached roll hoop bracing (lugs at least 4.5 mm steel, 25 mm wide, capped; 10 mm grade 9.8 bolt; close-fit holes; sleeve 75 mm, 2.0 mm wall, 6 mm bolts). FS Figure 10 shows the single 10 mm bolt on the tube centre line. NOT VERIFIED: what individual FS teams build (one web search returned rule documents only).
Chosen: **double-lug (fork and tongue) joint at both ends of each brace, one M10 on the brace centre line, on welded stubs.**
- Rejected, sleeved butt joint: two sleeves of 75 mm have to park on the removable piece; the 333 mm brace has no room after the copes.
- Rejected, lug welded straight onto the hoop wall (largest opening): a plate on the 30 x 2 hoop wall carries 7.2 kN normal to the wall (EN 1993-1-8 Table 7.3, fy0 180 MPa, the suite's tab host check); 30 kN along the brace has a 15.2 kN normal component. A stub tube of the hoop's diameter carries 36.1 kN (Table 7.2, Y joint chord face, beta 1): util 0.83.

### B.4 Sizing (left side; right is the mirror)
Geometry: brace axis u = (0.50658, 0.23973, -0.82819). Bolt centres JU = MB + 90 mm = (1263.678, 196.836, 1104.363), JL = CT - 65 mm = (1353.660, 239.418, 957.255); pin to pin 177.6 mm. **Both bolt axes parallel, n1 = (-0.06135, 0.96816, 0.24272)** (normal to the plane of hoop leg and brace), so the link is a flat part with two parallel forks. Points and planes: `MR003_r6p3_removable_brace_joint_points.csv` (40 rows, both sides).
Parts per side: upper stub 30 x 2.0, 67 mm on the centre line from MB, coped to the hoop; lower stub 30 x 2.0, 42 mm from CT, coped to the node as the r6.2 brace; tongue 8 mm plate in a diametral slot of each stub, eye R21 (width 42), hole 10 H9; link = 30 x 2.0 tube 131.6 mm with a fork of two 5 mm plates at each end (inner gap 8.3, eye R21, slotted 22 mm into the tube); 2 x M10 x 1.5 x 45 ISO 4014 **grade 10.9**, shank through both shear planes, washers, all-metal prevailing torque nut ISO 7042, two threads through. Plates S355 proposed (as the suite tabs); checks use the T 3.2.4 values.

| check at 30 kN | capacity | util | basis |
|---|---|---|---|
| bolt shear, two planes, shank | 60.3 kN (8.8), 75.4 kN (10.9) | 0.50 / 0.40 | EN 1993-1-8 Table 3.4 (suite tabCheck) |
| bolt bending, arm 4.65 mm (t fork / 2 + t tongue / 4 + gap) | 710 MPa | 1.11 of 8.8 yield, 0.79 of 10.9 yield | arm formula from memory (lug analysis practice): ASSUMPTION; strength classes ISO 898-1 |
| bearing, tongue 8 mm / fork 2 x 5 mm | 36.6 / 45.8 kN | 0.82 / 0.66 | 1.5 t d fy, fy 305 |
| tear-out, e 21 mm, hole 10.5 | 42.7 / 53.4 kN | 0.70 / 0.56 | EN 1993-1-8 Table 3.9 form used by the suite; e/D 2.1 (T 10.1.4 needs 1.5) |
| net section, width 42 | 59.8 kN | 0.50 | same |
| link and stub tube 30 x 2.0 at a weld | 52.8 kN | 0.57 | A 175.9 mm2 x 300 MPa (31.75 x 1.245 would be 0.84) |
| upper tongue in the stub slot, 2 x 59 + 2 x 9 mm of fillet, throat 0.7 x 2.0 | 33.0 kN | 0.91 | 300 / sqrt(3) = 173 MPa; wall shear 0.64 |
| lower tongue, 4 x 32 mm | 31.0 kN | 0.97 | same; wall shear 0.68 |
| fork plates in the link, 8 x 22 mm | 42.7 kN | 0.70 | same |
| hoop wall under the stub (Y joint) | 36.1 kN | 0.83 | EN 1993-1-8 Table 7.2, fy0 180, kp 1 |
| link Euler buckling, pin to pin | 1080 kN | 0.03 | |

Service loads at the pins (parallel-axis hinge model W3, factored): axial +229 / -268 N, along the bolt 166 N, moment carried by the lug pair 28 N m, torque about the brace 7 N m: under 1 % of the rule load. The rule load governs every dimension.
Open points of the sizing:
- The two tongue slot welds are at 0.91 and 0.97 with the throat taken as 0.7 x wall. Welding the upper tongue to the hoop crown inside the stub (about 2 x 50 mm) or 5 mm more slot closes this. NOT DONE: weld group check with the eccentricity of the unequal slot lengths at the upper stub. Next step: line-weld group, polar moment, load on the brace axis.
- "Any direction" in T 3.16.1: shown for any direction in the lug plane and for the tubes along the brace axis (a one-bolt brace is a two-force member, which T 3.16.4 permits). 30 kN along the bolt axis or across the brace at the pin is not carried by any thin-wall tube joint. Needs a rules question.
- NOT DONE: gusset / hot-end check of the stub welds for the service cases (end util of MB-JU 0.110, JL-CT 0.104: no gusset needed).

### B.5 Effect on the frame (r6.3 model B, job b004)

| variant | K engine in | K engine out | FAIL / gusset members / hot ends | worst U_STATIC |
|---|---|---|---|---|
| W0 welded 31.75 x 1.245 | 983.1 | 822.7 | 0 / 22 / 26 | 0.875 |
| W1 stubs + link 30 x 2.0, joints rigid | 984.2 | 824.1 | 0 / 22 / 26 | 0.876 |
| W2 one bolt per end, axes n1 above, horizontal below | 976.5 (-0.67 %) | 814.6 (-0.98 %) | 0 / 22 / 26 | 0.875 |
| **W3 one bolt per end, both axes n1 (chosen)** | **980.6 (-0.25 %)** | **820.0 (-0.33 %)** | 0 / 22 / 26 | 0.875 |
| W4 ball joints (lower bound) | 943.3 (-4.0 %) | 773.2 (-6.0 %) | 0 / 22 / 26 | 0.870 |
| W5 braces out (workshop state only) | 931.3 (-5.3 %) | 751.5 (-8.7 %) | 0 / 22 / 26 | 0.872 |

W3: no verdict or hot-end change; largest U_STATIC changes M3-HR 0.119 -> 0.135, M3_-HR_ 0.122 -> 0.139, MB-MT 0.085 -> 0.080; link JU-JL U_STATIC 0.060, U_BUCKLING 0.001; stubs 0.089 to 0.095. Even with the braces out no member fails the 14 cases (M8-M3 end util 0.43 -> 0.66); the rules still require them fitted to run.
Fix for the K loss: none needed (2.5 / 2.7 N m/deg). If wanted, the cheapest step found is CU-PM 25.4 -> 31.75 x 1.245: +0.131 kg gives W3 992.8 / 845.5 (+195 N m/deg per kg engine out). Others tried: CT-CU +40, HR-HR_ +27, M1-CU +26, CT-M8 +23 N m/deg per kg.
The FE counts 7 near-zero modes instead of 6 for the split models; job a007 showed this is the eigenvalue threshold (ratio 1e-9), not a mechanism.

### B.6 Mass added
Per side: tongues 0.184 + 0.145 kg, two forks 0.436 kg, two bolt sets 0.130 kg, tubes +0.020 kg (30 x 2.0 stubs and link 0.332 kg against the 0.312 kg brace) = 0.92 kg. **Both sides +1.83 kg with rectangular plate blanks (ESTIMATE); about 1.5 kg once the plates are profiled.** Not in the 32.18 kg above.

### B.7 Access
NOT DONE in this pass. The earlier agent's engine path study is in `/home/claude/mhb/access/` (clearance field `clear.npz`, `diag2.py`); its numbers were not re-run or checked and are not quoted. Next step: run `diag2.py`, read the bottleneck with braces in / out and the list of members that still block a full engine pull.
What is known from the geometry: with the link out the clear gap along the brace line between the two tongue noses is 177.6 - 2 x 21 = 135.6 mm per side; the stubs (67 and 42 mm) and tongues stay on the frame.

## C. Decisions needed
1. Lap belt anchorage: FL1 is unsupported mid-rail (A.4). Add a support member (a / b / c or another) or move the anchorage; and anti-submarine belts to the lap belt nodes.
2. Accept the stub-type double-lug joint (135.6 mm clear opening, about +1.5 to 1.8 kg, K -0.3 %) or ask for a larger opening, which needs a reinforced hoop-wall lug and evidence beyond hand calculation.
3. Bolt grade 10.9 (8.8 is the rule minimum and passes shear; the bending estimate is the reason).
4. Rules question on "30 kN in any direction" for a one-bolt brace.
5. Whether the skeleton keeps FB at z 689.946: K depends on it (866 at z 672.5 against 983).
