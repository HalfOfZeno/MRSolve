# MR003 r6.3b: tabs, engine mounts, front actuation, light-weighting - r0 (20 Nov 2026)

One MATLAB queue instance (runs\_dev\mhb\mrq, jobs e001-e019; started 10:27, stopped by e019). Base frame r6.3b as decided (`mhb_r6p3b_light1.mat`, Mb / E0): tubes 29.789 kg + gussets 2.00 kg = 31.789 kg, K 947.1 / 794.2 N m/deg engine in / out, 0 FAIL. FE as before: 14 cases, 305 MPa with 1.5 recurring / 1.15 rare, Euler buckling SF 2 with K 0.8, gusset credit, inertia relief, engine rigid on six bosses. No tracked file edited (shadow scripts in runs\_dev\mhb\), nothing deleted, no commits.

## Task 1 - tabs, option 2 (runs\_dev\cadpack\tabs_r6p3b\, full write-up in its tabs.md)

**Answer: all 16 wishbone tabs stay in the r6.3 orientation; 5 of the 8 pickup types need a wrap-around doubler.** Reason: the r6.2 orientation puts the rod-end bore on the pivot axis while the shank runs along the leg, a STATIC tilt of 16-46 deg (FLFAI 28.7, FLRAI 26.3, FUFAI 29.5, FURAI 27.3, RLFAI 16.4, RLRAI 38.6, RUFAI 25.7, RURAI 45.5). Misalignment spacers on the MM-5 give 14 deg, so the r6.2 orientation never passes the rod end. Its wall would pass at FLRAI (0.84) and RLFAI (0.42) only if a high-misalignment rod end or a spherical bearing in the wishbone takes the static angle.

| pickup | r6.3 wall | r6.2 wall | choice | final wall |
|---|---|---|---|---|
| FLFAI | 3.36 | 1.27 | r6.3 + 1.5 mm doubler on PL-F1, BT-PL | 0.86 |
| FLRAI | 1.02 | 0.84 | r6.3 + 1.0 mm doubler on the front hoop | 0.59 |
| FUFAI | 2.98 | 2.00 | r6.3 + 1.5 mm doubler on PL-PU, PU-RK | 0.81 |
| FURAI / RUFAI / RURAI | 0.76 / 0.73 / 0.93 | - | r6.3, plain | same |
| RLFAI | 1.03 | 0.42 | r6.3 + 1.0 mm doubler on CL-PB | 0.47 |
| RLRAI | 1.43 | 1.21 | r6.3 + 1.0 mm doubler on CL-PB | 0.96 |

Doubler credit is an ASSUMPTION: a fully welded saddle (t0 + td). The conservative bound (sum of squares + bare tube under the doubler) passes only RLFAI. So the doubler joints need a local shell FE or a test piece before release. Mass: plates 2.17 kg + doublers 0.57 kg (STEP volumes), i.e. +0.57 kg against tabs_r6p3. The lighter tube-size alternatives do not exist (PL node at 31.75 x 2.108 +2.58 kg for 1.23; CL-PB at 31.75 x 2.108 +0.44 kg passes RLRAI).
STEP `MR003_Tabs_r6p3b.step`: one product, 52 plates + 18 sleeves, every plate on its host or doubler (gap 0.00). The FUFAI / front rocker ear clash shrinks to 314 mm3 (was 638) and RURAI / rear ear stays 242 / 189 mm3. Both are **flagged, not resolved**: the ears are indicative and need a bracket anyway (wall 1.54 / 3.71). Proposed: one bracket per corner that carries the rocker ears and is also the FUFAI (PU) / RURAI (PM) upper plate.
Copies: /mnt/user-data/outputs/MR003_tabs_r6p3b/ and the laptop macro folder `..._claude_view\MR003_SW_macros\` (STEP, report, generator, tabs.md; CSVs in `\tabs_r6p3b\`).

## Task 2 - engine mounts ("balanced? will it hold?")

Force from the engine on the frame at each boss, r6.3b, raw suite load (N; X rear, Y left, Z up; design = x1.5 cases 1-6, x1.15 cases 7-14). This uses the model the lead named, **front bosses as pins** (job e006; the rigid-joint table of the light-study FE is in e005.txt). Columns: EA front right, EB front left, EC rear upper left, ED rear upper right, ELa rear lower left, ELb rear lower right.

| # | case | EA | EB | EC | ED | ELa | ELb |
|---|---|---|---|---|---|---|---|
| 1 | max lat L | -125 -1007 -772 (1275) | -190 283 -144 (370) | 793 -247 -343 (898) | -258 -95 114 (298) | -1968 -227 -777 (2128) | 1422 -529 436 (1579) |
| 2 | max lat R | -53 -196 -116 (234) | -23 884 -798 (1191) | -133 172 74 (230) | 570 78 -217 (615) | 1288 177 353 (1347) | -1998 697 -751 (2246) |
| 3 | braking | -924 1743 -333 (2000) | -816 -1880 -392 (2086) | 343 -111 -121 (381) | -39 89 68 (119) | -1364 -102 -258 (1392) | -713 234 -133 (762) |
| 4 | traction + chain | 453 -2153 597 (2280) | 544 2235 506 (2356) | 1630 -176 -736 (1797) | 243 -165 -121 (318) | **8379 -163 -1059 (8447)** | -2252 432 -654 (2384) |
| 5 | comb. L | -926 284 -598 (1138) | -294 -1447 -283 (1503) | 792 -228 -332 (889) | -364 24 198 (415) | -2108 -231 -634 (2213) | 310 -195 391 (536) |
| 6 | comb. R | -266 1424 -231 (1467) | -773 -468 -661 (1119) | -51 50 54 (89) | 434 65 -148 (463) | -217 79 267 (353) | -1705 602 -522 (1882) |
| 7 | bump FL | -91 -186 59 (216) | -166 209 -732 (780) | -362 -14 173 (402) | 437 -100 -201 (491) | 526 -13 72 (532) | -423 115 -304 (533) |
| 8 | bump FR | -161 -208 -770 (814) | -92 190 119 (242) | 526 -13 -240 (578) | -482 158 232 (558) | -503 -3 -364 (621) | 636 -133 46 (651) |
| 9 | bump RL | -166 -277 -1067 (1114) | -283 413 141 (520) | 2462 -74 -1132 (2711) | -2255 636 1068 (2575) | -2518 -49 -476 (2563) | 2762 -660 -663 (2916) |
| 10 | bump RR | -312 -431 -39 (533) | -209 297 -1222 (1275) | -1929 13 901 (2129) | 2473 -578 -1147 (2786) | 2553 14 -454 (2593) | -2566 693 -243 (2669) |
| 11-14 | curb FL / FR / RL / RR | max 1280 | max 1268 | max 1564 | max 1575 | max 973 | max 970 |

Design envelope (governing case): EA 3420 N (traction), EB 3533 (traction), EC 3117 (bump RL), ED 3205 (bump RR), ELa **12671** (traction), ELb 3577 (traction). Strut / stub / leg axial (raw): M8_-EA -2629/+1986, ME_-EA -1737/+466, M8-EB -2769/+2296, ME-EB -2110/+564, DHa-EC -2710/+2126, DHb-ED -2786/+2571, DLa-ELa -6118/+1193, DHa-ELa -4623/+2004, DLb-ELb -2318/+1454, DHb-ELb -1326/+1995.
**Balance:** max / mean of the six envelopes 2.58. ELa carries most: it reacts the 7.6 kN chain pull, as designed (the loop closes engine -> EL lug -> carrier plate -> diff bearing). Without the traction case the six envelopes are 3.0-3.4 kN (max / mean 1.06): even. Per case max / mean 1.34-2.88.
**Checks** (design loads; rear M10 10.9 Fi 36.1 kN; front M10 8.8 Fi 27.5 kN; layout of engine_diff_mounts.md):
- Front single bolts EA / EB: shear 1653 / 1526 N against slip 4131 (margins 2.5 / 2.7). Bolt shear 0.05, tab bearing 0.07. Pull on the bolt at most 2.8 kN (braking) against 27.5 kN preload. FT tab bending: the stubs now carry 2.6-2.8 kN raw (r6.1: 1.9-2.0), so the 10 mm tabs (0.85 / 0.96 in r6.1) lose their margin. Estimate 0.8-1.1: **make FT-R / FT-L 12 mm**, then re-check.
- Rear, upper bolt (EC + ED, total 3.1 kN): EC no-gap 11.6, ED no-gap 0.94 rare / 3.2 recurring, edge rocking 2.8, slip margin 1.7.
- Rear, lower bolt (ELa + ELb, total 9.6 kN): ELa slip 0.43, so the fitted shank is needed (it is in the design). Shank shear 161 MPa, util 0.45. Lug bearing 0.34. No-gap 0.84 at design load (1.25 raw). ELb (53.3 mm spacer) no-gap 0.72 / 0.77 at design (1.05 raw), edge rocking 2.3.
- Honda boss and thread limits, and the allowed torques: **unknown** (not sourced). Every rear margin assumes the 72 N m clamp is allowed.
**Rigid engine?** Reasonable. With the crankcase stiffness cut to about 1/9 and 1/30, K drops 947 -> 942 / 930, boss forces change by at most 10 %, and frame utilisation goes 0.923 -> 0.931. What matters is the JOINT model. With rigid front joints the FE sends 118 / 108 N m raw (177 / 163 design) across one M10 on an 11.6-14 mm face (no-gap 96-110 N m). That is not credible, so use pins: K 890, worst 0.921, 0 FAIL; CL-PB, DLa-DLb and DHa-DHb gain 0.17-0.25 utilisation. **Engine out: K 794** (-16 % vs rigid engine-in, -11 % vs pinned).
**Conclusion:** the rear carries the engine evenly except for the chain pull, which goes deliberately into the left lower fitted bolt. The mounts hold at the FE loads with slip margins >= 1.5 everywhere except the fitted ELa bolt (shear 0.45). The engine is held, with these changes:
- (1) Size the frame with the front bosses pinned (K 890, no fails).
- (2) FT tabs 12 mm.
- (3) The right lower 53.3 mm spacer is the softest joint: it opens on one edge at design loads (0.72). Raise its face to D32, or use a fitted shank, or move CP-R inboard.
- (4) Get the Honda boss data and torques before release.

## Task 3 - front actuation (pushrod re-solve, pullrod option, rocker force transfer)

**Not re-solved; NOT DONE.** Why, and what it needs:
1. **Rocker bracket (wall 1.54).** This is not a geometry flag. Every host tube forward of the X -99.7 stop plane is at most 1.245 wall: BX-PU, PU-RK (now 25.4 x 1.245), PL-PU, BT-BX, BT-PL, BB-PL. A plain ear fails on all of them, so moving the pivot cannot remove the flag. Fixes, estimated from the 1.54 by the t0^2 / t0 scaling (not re-run): a 1.0 mm doubler on BX-PU under the ears gives about 0.5-0.85, or BX-PU at 31.75 x 2.108 gives about 0.55-0.9 (+0.75 kg). Rear RBCP 3.71 needs a bracket onto node PM (doubler 1.5 mm about 0.8 for plastification, punching not cleared).
2. **Damper bracket on the BX gusset face.** The damper host window is node BX (40 mm bracket). Moving the eye off the gusset leg needs another host node (PU or BT) added to `hm.hosts.damper`, or the gusset made into the bracket (one part, recommended).
3. **FUFAI plate x rocker ear clash (314 mm3).** No existing row covers ear-to-tab-plate. It needs a new row in a shadow `evaluateActuationR` (FUFAI plate volume as a keep-out for the axle and ears, or row (e) raised from 28 to about 45 mm), then a re-solve. Seed about 35 s plus the solve about 5 min: fits in one instance, no pool. Not run because the rows below are also needed first.
4. **Lead's rocker metrics** (tangent angle <= 15 deg, rods within 5 deg of the rocker plane, lever ratio near 1 : 1, pivot force per unit wheel load). None is a solver row today. The solver has `transmission angle >= 40 deg` (tangent <= 50), rod-end misalignment <= 14 deg, levers 30-100 mm, and no pivot-load cap. Each needs a row or an objective in a shadow `evaluateActuationR` (about 425 lines). I found no textbook source for the 15 deg in the project material I could reach: it is the lead's target, not a cited limit. Before values: the coordinator's numbers (front levers 37.0 / 77.4, tangents 28.9 / 20.9, out of plane 2.3 / 6.2, pivot 1.1-3.1 x damper; rear 41.2 / 84.6, 31.2 / 32.2, 11.6 / 3.2, 1.5-2.9 x). The solver report gives front motion ratio 0.900, progression 1.05, pivot load ratio 1.24; rear 0.968, 1.05, 3.06. After: none.
5. **Footwell keep-out**: /home/claude/cockpit/MR003_footwell_keepout.csv did not exist during this session (checked twice). It can enter as a point-cloud entry of `realFrame.ie` (cloud = true, clr 2), with no code change. The X-bar question (BT-BX-PU in the footwell) is therefore not answered.
6. **Pullrod (B).** `evaluateActuationR` already knows a pullrod (line 22: `c.pushrod.arm = 'upper'`, rod clearance to the other arm). But `rankedActuationVariables` (opt/ranked, 64 lines) bounds the rod point only round the LOWER ball joint (`bj = c.lower.bj`, z band -10 / +60). A shadow copy (runs\_dev\pullrod\) must take `c.upper.bj` with a z band of about -60 / +10 when the arm is 'upper', and `hp.pushrod.attachedTo = 'upper'` must reach `c.pushrod.arm` (not confirmed in hpToCorner). It also needs a low actuation box (`actuationBoxFront_mm` / `actuationPointZ`) on the floor / bulkhead bay nodes (BB, PL, PX). Hand check, upper-arm loads with the spring load and the clearance to feet / pedal box: NOT DONE.

Recommendation: keep the pushrod (A) for now. Remove flag 1 with a BX-PU doubler, make flag 2 one part (bracket = gusset), and make flag 3 one bracket at PU (also the FUFAI upper plate). A re-solve pays off only once the footwell keep-out exists and the lead's rocker rows are agreed, because they decide pushrod vs pullrod. Rear: 11.6 deg pushrod out of plane is inside the 14 deg rod-end limit. A rear re-solve is worth doing only together with the RBCP bracket (wall 3.71), same rows.

## Task 4 - deeper light-weighting (mhbLight2.m, job e012; mhb_r6p3b_light2.mat)

**Buckling factor (coordinator's question).** `runs\_dev\frame2\bfeStrength.m`:
- line 69: `SFb = 2.0; Kb = 0.8;`
- line 73: `Q.butil = max(-R.tension, 0) * SFb ./ Pcr;`, with `R.tension` the UNFACTORED member force.
- The 1.5 / 1.15 factors sit only in the stress allowable (line 70: `allow = Sy ./ (SFr + (SFd - SFr) * isD)`).

So buckling is SF 2 on the unfactored load (1.33 on the factored one). It is not stacked to 3, which is already what the review proposes. Worst U_BUCKLING is 0.245: buckling sets no member.

**Revised load set** (review r0; not adopted as the design):
- cases 1-2 and 5-6 at the speed where v^2 / ay = 30 m: 21.99 m/s, ay 16.11 m/s2 (was 17.64 at 30 m/s); combined ax -15.29 / ay 11.39;
- curb as 1.0-to-yield, by scaling its corner loads by 1/1.15 (APPROXIMATION: the buckling demand of that case also drops 13 %);
- braking, traction, bump and the 1.5 unchanged.

| | current loads | revised loads |
|---|---|---|
| r6.3b sizes | 31.789 kg (29.789 + 2.00, 25 hot ends), K 947 / 794, worst 0.923 | 31.149 kg (17 hot ends), worst 0.848 |
| re-sized from the class floors (r6Size2) | 32.708 kg (light study) | 31.908 kg, K 902 / 763 |
| + gusset trade | **31.336 kg** (17 hot), K 966 / 827 | **30.696 kg** (9 hot), K 966 / 827 |
| + subset, lightest | 31.057 kg (- PL-F7, RK-RK_, FH X), K 956 | 30.288 kg (- PL-F7, RK-RK_), K 960 |
| 180 MPa everywhere (comparison) | 38.79 kg, 64 hot ends, still 2 FAIL after r6Size2 | 36.46 kg, 2 FAIL |

- **Gusset trade** (accepted steps, the same under both sets): CL-CU 25.4 -> 31.75 x 1.245 (-0.192 kg, 3 hot ends gone), CL-PB 25.4 -> 31.75 x 1.245 (-0.212 kg, K +14), DHb-PM_ 25.4 -> 31.75 x 1.245 (-0.049 kg). Net -0.453 kg and K +19. Other hot members (PL-PU, PB-PM, BT-BX, PL-PX, F1-FL1, F7-F8 hoop) gained nothing from one or two stock steps.
- **Subset search** (32 sets per load set, each re-sized, from the gusset-traded frame): mass against K is flat, 955-968 N m/deg for every legal set. Sets with F1-F1_ and FH X together fail (4 members). The K floor (749 / 777 / 850 / 900) is never active. The lightest sets remove RK-RK_, which carries the rack clamp, and PL-F7, which FLRAI's plates land on. So the usable result is the gusset trade alone, or with FH X and PL-F7 out (-0.149 kg, current loads, if the FLRAI tab is re-checked).
- **Rear wing posts PM-PT**: B -> C is +0.014 kg (more gussets). Removal needs another wing mount: not studied. No saving.
- **Continuous rails (DFMA, 0.00 deg collinear)**:
  - F1-FL1-FL2-M1 is one tube per side, so 2 butt joints per side disappear;
  - PL_L-PX-F1_R and PL_R-PX-F1_L: one of the two can be continuous through PX;
  - F7-HX-F1_ (both 19.05): one continuous through HX;
  - BT-BX-PU_ is straight but 19.05 against 31.75, so it is continuous only at a mass cost.
  - No mass change.
- **Recommendation:** r6.3b + gusset trade = **31.34 kg, K 966 / 827** (current loads). It changes the CL-PB / CL-CU host tubes of RLFAI / RLRAI / RUFAI, so re-run the tabs if adopted. Under the revised loads the same frame is 30.70 kg.

## Extra - aero rev B score (job e020 = /home/claude/aero2/revB/score_revB_job.m + a same-session rev A row; 404 s, no pool)
No map files were copied: the job builds the rev B maps itself (a2Map on the rev A FW90 M/M map with the PP parameters); every input it reads was already on the laptop. The map check values match the Python values in the job header (RB 5.9676 / 1.7236 / 0.4528 static).

| | FS Alpe Adria capped | uncapped | FSG stretch |
|---|---|---|---|
| rev A FW90 M/M (same session) | 574.96 | 604.686 | 412.627 |
| rev B RB | 575.00 | 605.761 (+1.08) | 413.502 (+0.88) |
| rev B RBraise | 575.00 | 607.462 (+2.78) | 414.871 (+2.24) |

Static ClA / CdA / CoP: RB 5.968 / 1.724 / 0.453; RBraise 6.050 / 1.754 / 0.443. Capped score at its cap for both.

## New / changed files
- runs\_dev\mhb\: mhbTabs63b.m, mhbTabsVar.m, mhbTabs63b_final.m, mhbLight2.m, mhb_e005_engine_mounts.mat, mhb_e006_engine_pinned.mat, mhb_r6p3b_light2.mat, this report.
- runs\_dev\cadpack\tabs_r6p3b\: tabs.csv, tabs_plates.csv, skeleton_TAB_rows_r6p3b.csv, step_input_tabs.csv, tab_design_r6p3b.mat, tab_variants_r6p3b.mat, tabCheck.m, tabFootRay.m (copies), tabs.md, STEP + report.
