# MR003 r6.3b light study - r0 (PAUSED 20 Nov 2026, 08:55 laptop time; MATLAB queue stopped)

Jobs d000, d001 in `runs\_dev\mhb\mrq` (outputs in `mrq\out`); helper `runs\_dev\mhb\mhbEval.m`; results `runs\_dev\mhb\mhb_r6p3b_light1.mat` (Mb, E0, E1, Emin, resR, grp, cand, flo, ref).
Every number is a full solve: 14 cases with gusset credit (305 MPa / 1.5 recurring / 1.15 rare), Euler buckling SF 2 K 0.8, torsion test with and without the engine. Mass on the r6.2 basis (29.238 kg tubes + change of the non-hoop tubes; 0.080 kg per hot end). Front hoop bend modelled as 6 chords.

## 1. r6.3b base (DONE)
r6.3b = r6.2 + FB at (144.7189, +-108.068, 689.946) + HR_L-HR_R 25.4 x 1.245 + PU-RK, RK-RK_ at 25.4 x 1.245; no FL1 cross tube, no lap-belt diagonals.

| | r6.2 (re-solved) | r6.3b |
|---|---|---|
| tubes, kg | 29.238 | 29.789 |
| hot ends / gussets, kg | 28 / 2.24 | 25 on 19 members / 2.00 |
| total, kg | 31.478 | **31.789** |
| K engine in / out, N m/deg | 777.2 / 653.7 | **947.1 / 794.2** |
| FAIL / buckling over 1 | 0 / 0 | 0 / 0 |
| worst U_STATIC / U_BUCKLING | 0.902 / 0.245 | 0.923 (F1_-FL1_) / 0.245 |

Hot ends r6.3b (end util): F7-F8@F7 1.015, @F8 1.153; F7_-F8_@F7_ 1.031, @F8_ 1.166; F1-FL1@F1 1.011; F1_-FL1_@F1_ 1.041; PL-PU@PL 2.149, @PU 2.702; PL_-PU_@PL_ 2.150, @PU_ 2.710; M1-CL@CL 1.009; CL-CU@CL 1.095; CL_-CU_@CL_ 1.089; CL-PB@CL 1.296, @PB 1.265; CL_-PB_@CL_ 1.303, @PB_ 1.241; PB-PM@PM 1.264; PB_-PM_@PM_ 1.197; DLb-PB_@PB_ 1.394; DHb-PM_@PM_ 1.143; BT-BX@BX 1.049; BT_-BX@BX 1.057; PL-PX@PX 1.144; PL_-PX@PX 1.132.
Top U_STATIC: F1_-FL1_ 0.923, F1-FL1 0.896, PL-PX 0.848, PL_-PX 0.841, PL_-F1_ 0.735, BT_-BX 0.729.

## 2. Stiffness floor and re-sizing (PARTLY DONE)
Floor: **K >= 749 N m/deg, engine in.** Source: `runs\_dev\frame2\subset_search_job.m` line 3 ("Hard floor K >= 749 (member logic r1 section 5)"); the same 749 is the zero of the points objective in `r6_search2_job.m`: pts = 8.8e-3 (min(K, 1000) - 749) + 5.3e-3 max(K - 1000, 0) - 1.27 (tube + gusset kg). The r6.2 sizer itself (`r6Size2`, jobs c045 / c047) has no stiffness term: it only upsizes members that fail strength.
Re-sizing from the class floors with `r6Size2` (N for non-primary / stiffness / strength members, C where the note says "C floor: surface envelope T 1.1.18"; rack tubes, diff posts, HR fixed): tubes 29.108 kg but 45 hot ends, **total 32.708 kg (+0.92 kg)**, K 901.5 / 762.6, 0 FAIL. Changes: PB-PM, PM-PT, PB-DLa, BX-PU B -> C; DLa-DLb, DLb-PB_, PM-DHa, DHa-DHb, DHb-PM_ C -> N. Lighter tubes, heavier frame: each step down is paid for in gussets.
One size step down at a time from r6.3b (no member fails unless stated; change of total kg / K): PB-PM B->C +0.245 / -4.2; PM-PT B->C +0.014 / 0.0; PB-DLa B->C +0.038 / -5.4; DLa-DLb C->N +0.178 / -3.3; DLb-PB_ C->N +0.021 / -9.1; PM-DHa C->N +0.010 / -8.4; DHa-DHb C->N +0.098 / -3.2; DHb-PM_ C->N +0.026 / -7.7; BX-PU B->C +0.367 / -1.2; PX-F1_ C->N +0.298 / -7.8; PL-PX C->N -0.343 but 2 members FAIL.
Result so far: **no size in r6.3b is held by stiffness.** The floor of 749 (and 777, 850) is not active: r6.3b sits at 947 and every lighter-tube variant found is heavier in total.
NOT DONE: the subset search (all combinations of removable groups, each re-sized, K against 749 / 777 / 850) and the mass against K curve. Next step: in a fresh queue session run d000 lines 1-2 (paths, r62, Ms), load `mhb_r6p3b_light1.mat`, enumerate subsets of {PL-F7, RK-RK_ (if the rack can clamp elsewhere), F1-F1_, F7-HX + HX-F1_, DHa-DHb} with `mhbEval(Mx, IN, carN, LC5, so0, true, ref)`; tabulate total kg and K; mark the lightest at each floor.

## 3. One-by-one removal (DONE; from r6.3b; "after" = after r6Size2 re-sizing)

| removed | tube kg | total kg | K in / out | result |
|---|---|---|---|---|
| floor X PL-PX + PX-F1_ | -0.788 | -0.948 | 681.5 / 570.8 | 14 FAIL (BB-PL 2.70, PL-F1 2.16); after: 6 FAIL, +1.97 kg |
| FH base lateral F1-F1_ | -0.155 | +0.485 | 945.4 / 792.8 | HX-F1_ at 1.00, +8 hot ends; after: +0.145 kg |
| FH-plane X F7-HX + HX-F1_ | -0.324 | +0.156 | 935.2 / 784.3 | F1-F1_ FAIL 1.28, buckling 0.45; after: +0.129 kg |
| top X BT-BX + BX-PU | - | - | - | not possible: BX hosts the front damper eye |
| FLRAI tie PL-F7 | -0.278 | +0.042 | 941.6 / 789.7 | 0 FAIL, +4 hot ends |
| FUFAI post PL-PU | -0.121 | -0.121 | 571.7 / 510.0 | 4 FAIL (BT-BX 7.4); after: 3 FAIL |
| rack rail PU-RK | - | - | - | not possible: frame becomes a mechanism in the solve |
| rack lateral RK-RK_ | -0.290 | +0.030 | 946.9 / 794.0 | 0 FAIL, +4 hot ends (and it carries the rack) |
| upper cage rail CU-PM | -0.500 | -0.100 | 894.4 / 693.3 | CL-PB FAIL 1.11; after: +0.168 kg, K 914.7 / 749.6 |
| lower cage rail CL-PB | -0.410 | -0.170 | 873.8 / 645.5 | CU-PM FAIL 1.22; after: +0.281 kg |
| rear post PB-PM | -0.359 | -0.919 | 914.1 / 791.9 | 12 FAIL; after: +1.61 kg with 31.75 x 2.1 tubes (not stocked) |
| wing post PM-PT | - | - | - | not possible: PT carries the rear wing mount |
| diff low PB-DLa | -0.202 | -0.042 | 898.1 / 736.8 | 6 FAIL (PM-DHa 3.03) |
| diff low DLa-DLb | -0.133 | +0.667 | 934.2 / 749.5 | 3 FAIL |
| diff low DLb-PB_ | -0.127 | -0.127 | 919.7 / 740.0 | 6 FAIL (DHb-PM_ 3.30) |
| diff high PM-DHa | -0.151 | +0.009 | 915.2 / 763.8 | 4 FAIL |
| diff high DHa-DHb | -0.133 | +0.427 | 936.7 / 768.4 | 0 FAIL, +7 hot ends |
| diff high DHb-PM_ | -0.116 | -0.116 | 920.6 / 754.5 | 5 FAIL |
| diff post DLa-DHa | -0.330 | -0.010 | 919.4 / 782.9 | 0 FAIL, +4 hot ends (kept by decision: plate tabs weld to it) |
| diff post DLb-DHb | -0.330 | -0.330 | 925.7 / 782.5 | 0 FAIL (kept by decision) |
| head restraint HR-HR_ | -0.358 | -0.358 | 943.3 / 790.5 | 0 FAIL (needed for T 5.7) |

Reading: no non-mandatory member can come out for a net saving without a strength failure, except the two members kept for their function (diff post DLb-DHb, HR-HR_). Members that look like "stiffness" members (floor X, FH-plane X, FH base lateral) are strength members: without them neighbours fail or need more gusset mass than was saved.

## 4. Other levers (NOT DONE except where a number is given)
- Wing posts PM-PT B -> C: +0.014 kg in total (the gusset count rises); no saving. Removal needs another wing mount: not studied.
- Gusset count: NOT DONE. Candidate with the best prospect: PL-PU (19.05 x 0.889, four hot ends at 2.15 to 2.71 = 0.32 kg of gussets; one or two size steps cost 0.10 / 0.16 kg of tube). Next step: for each hot member try each larger stocked size with `mhbEval(..., false, ref)` and accept when total kg falls; repeat until no gain.
- Continuous tubes (no mass, DFMA), from the node coordinates: F1-FL1-FL2-M1 is one straight tube now that FL1 / FL2 carry no member; BT-BX-PU_ and its mirror are straight through BX (one of the two continuous; today the halves are N and B); PL-PX-F1_ and F7-HX-F1_ likewise. NOT DONE: check by the suite's collinearity test and a cut list.

## 5. Recommendation (PROVISIONAL)
On what is solved, **r6.3 light = r6.3b unchanged**: 29.79 kg tubes + 2.00 kg gussets = 31.79 kg, K 947 / 794. No member list CSV was written because no row differs from r6.3b yet. NOT DONE: U_STATIC / U_BUCKLING table of every r6.3b member as a CSV. Next step: `Q = E0.Q` from the .mat, write gtable + `E0.buck` as in job c003, map to skeleton names with `/home/claude/mhb/calc/skel.py` (drop the XN / FL1 rows).
Points: the search objective in the suite prices mass at 1.27 points per kg and stiffness at 0.0088 points per N m/deg up to K 1000 (uncapped; coordinator's current figure 1.5 to 1.7 points per kg). The capped FS Alpe Adria score is at its cap, so neither changes the capped score. A gusset trade of the size hoped for (0.1 to 0.3 kg) is worth about 0.2 to 0.5 uncapped points.
