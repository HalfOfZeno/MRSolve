# MR003 frame mass study (18 Nov 2026)

Question: why can we not reach 25-28 kg when other teams quote low or mid twenties?

## 1. Verdict

- **25-28 kg all-in is not reachable with this layout.** The lowest fully compliant total found is **30.0 kg** (28.36 kg tube + 21 gusset pairs, K 826, needs the lowered bulkhead) or **30.4 kg** with the bulkhead as drawn (K 872). The best candidate on points is **30.79 kg** (29.27 kg tube + 19 gusset pairs, K 1101.5).
- **The honest baseline is 32.4 kg, not 31.4 kg.** The stress credit needs a PAIR of gusset plates per hot end (section 2.2); the 31.4 kg headline counted one plate.
- **A realistic target is about 31 kg all-in, about 29.3 kg quoted the way other teams quote (bare tubes).** That is 1.6 kg off the true baseline for +2.0 points, at unchanged stiffness.
- **A bare-tube figure of 27.6-28.0 kg is possible** (removal front, section 4) but carries 40 hot ends = 3.2 kg of gusset pairs, so it is a worse car than the 29.3 kg-tube candidate.
- Sourced figures for BUILT 4-cylinder steel frames are 28-34 kg (section 6). The sourced low-twenties figures are 2003-04 frames, unbuilt estimates, or bare tubes without tabs. Our 29.3-30.1 kg of bare tube sits inside the like-for-like range.
- The three changes that buy the most (total mass, pair-gusset convention):
  1. Trade gusset pairs for one-rung upsizes on the short rear-cage, diff and engine-mount members, and undo the two-rung jump on the front floor X: **-0.87 kg, K +71, +1.48 pts**.
  2. Hoops and shoulder-harness bar in 30 x 2.0 instead of 31.75 x 2.108 (NEW SIZE): **-0.80 kg tube, -0.40 kg net** (five more hot ends), +0.40 pts.
  3. Remove the PT-CU pair and one diagonal of the bulkhead-bay floor X: **-0.50 kg, K -43, +0.41 pts**.

Conventions: steel 7850 kg/m3; gusset plate 80 mm leg x 1.6 mm = 0.040 kg; pts = 8.8e-3*(min(K,1000)-749) + 5.3e-3*max(K-1000,0) - 1.27*(tube + gusset kg); "pts2" and "total" use 0.080 kg per hot end. K in N.m/deg.

## 2. Verification of the previous agent's numbers

### 2.1 Reproduced
| Check | Previous | Independent re-run | Result |
|---|---|---|---|
| Baseline tube mass, sum of member length x area x 7850 | 30.3985 kg | 30.3985 kg over 35.984 m, 106 members | match |
| Class masses (hoop 7.657, impact 6.140, FBHS 3.460, bracing-support 2.922, bracing 1.999, bulkhead 1.287, non-primary 2.933, stiffness 2.762, strength 0.899, mount 0.341) | same | same to 0.001 kg | match |
| Baseline K, fail, zero modes | 1106.6 / 0 / 6 | 1106.64 / 0 / 6 | match |
| Lever: hoop 30 x 2.0 (suite sizer r6Size2 only, no helper) | tube 29.603, 29 ends, K 1090.8 | 29.603, 29, 1090.8 | match |
| Lever: bulkhead-bay floor X removed (own row deletion + r6Size2) | tube 29.752, 26 ends, K 897.2 | 29.752, 26, 897.2 | match |
| Lever: small tube 12.7 x 0.711, one rung | tube 29.017, 37 ends, K 980.0 | 29.017 (independent mass 29.017), K 980.0; r6Size2 on the sized model: fail 0, same tube kg, but 39 hot ends | match, hot-end count differs by 2 (unresolved; this lever is not used) |

### 2.2 Gusset convention (settled from the source of bfeGussetCredit)
The credit checks the stress at the gusset tip using the RESULTANT of both bending planes (vecnorm of the two end moments, lines 16-21), so it assumes relief in every plane. The function itself counts `Q.nGusset = 2 * sum(hot)` at 0.5 * 80^2 * 1.6 * 7.85e-6 = 0.0402 kg each (line 29) and its header says "two gussets per hot end (two bending planes)". r6Size2 counts one plate. **All masses below use the pair: 0.080 kg per hot end.** Baseline: 25 hot ends = 2.00 kg, total 32.398 kg, pts -38.372.

### 2.3 Corrections to the previous results
1. **C4 / C4u / C5 are not compliant.** They remove PL-F7 on one side only. The pickup test has 8 rows and looks at one side of the car: keeping the left member gives 3 failing rows (as baseline), keeping the right one or removing both gives 4. The removal passes only because the untested side lost the member. PL-F7 stays on both sides.
2. **C4u also fails clearance.** Its CL-CU upsize (25.4 -> 31.75) takes the engine margin at CL-CU from -0.1 to -3.3 mm and at CL_-CU_ from +0.9 to -2.2 mm. Rejected in every candidate below.
3. **The gusset/upsize trade was stopped after two steps.** Run to convergence it is the biggest single lever (section 3).
4. **The small tube (12.7 mm) loses points under the pair convention** (-0.42 kg, K -127, -0.21 pts): it adds 12 hot ends. Not used.
5. **The rear C floor (CU-PM, CL-PB, PB-PM, PM-PT) is rule-derived** (msFinal: surface envelope, T 1.1.18 / CV 1.3.1), so "waive C floor" is not an available lever. It is also moot: with PT-CU removed, strength sizes those rows to C or above anyway (identical results with and without the floor).

### 2.4 Members asked about
- **Rule-class members not required by the rules: none found.** M1-CL, CL-CU and M8-CU each fail the main-hoop-bracing-support view when removed (views 0/0/1). Reclassing M1-CL + CL-CU as non-rule tube N saves 0.24 kg of tube but adds 6 hot ends: +0.24 kg total. FBHS diagonals BT-PL / PL-F8 and the harness bar M3-M3_ were judged required by inspection, not tested.
- **Non-rule members whose removal costs under 0.05 pts** (single removal, stock tubes, one-rung sizing, pair gussets):

| Member | d total kg | dK | d pts | Note |
|---|---|---|---|---|
| PT-CU (both sides) | -0.180 | -3.7 | +0.209 | remove |
| RK-RK_ rack lateral | -0.156 | -15.6 | +0.115 | it hosts the rack clamps; needs another rack mount |
| M8_-EA, M8-EB | -0.010 / -0.015 | -10.6 / -12.6 | -0.044 / -0.047 | engine mount stubs, functional |
| CL-PB | -0.066 | -26.2 | -0.056 | just outside |
| PL-F7, PM-PT | -0.278 / -0.475 | | (+0.33 / +0.58) | NOT allowed: pickup test 4 rows / 10 zero modes |

Removing any other non-rule member adds mass (neighbours upsize or gain gussets) or fails strength, views or the pickup test.

## 3. Lever table (against baseline 30.398 kg tube, 25 ends, 32.398 kg total, K 1106.6, pts -38.372)

| Lever | d tube kg | hot ends | d total kg | dK | d pts | Status |
|---|---|---|---|---|---|---|
| Gusset pairs -> one-rung upsizes, per member, clearance-checked (on stock, PT-CU and one floor diagonal already out) | +0.73 | 34 -> 14 | -0.87 | +71 | +1.48 | used |
| Hoop + harness bar 30 x 2.0 (verified) | -0.795 | 29 | -0.475 | -15.8 | +0.52 | used in (b), NEW SIZE |
| Remove PT-CU pair | -0.419 | 28 | -0.179 | -3.7 | +0.21 | used |
| One diagonal of the bulkhead-bay floor X instead of the X | -0.324 | same | -0.324 | -39 | +0.20 | used |
| Whole bulkhead-bay floor X out (verified) | -0.646 | 26 | -0.566 | -209.4 | -0.75 | only for minimum mass |
| Bulkhead diagonal out (needs bulkhead at 350 mm) | -0.361 | 25 | -0.361 | -153.4 | -0.52 | optional variant |
| Remove RK-F8 (on hoop 30, PT-CU out) | -0.218 | +1 | -0.138 | -108 | -0.53 | only for minimum mass |
| Rack lateral RK-RK_ waived | -0.155 | 25 | -0.155 | -12.6 | +0.13 | needs a rack-mount decision |
| Small tube 12.7 x 0.711 for light members | -1.381 | 37 | -0.421 | -126.6 | -0.21 | rejected |
| One-rung sizing fix alone | -0.319 | 31 | +0.161 | -15.0 | -0.28 | absorbed by the gusset trade |
| No gussets anywhere a rung exists | +1.635 | 0 | -0.365 | +140.5 | (+1.21) | fails the T 1.1.11 views check (2/0/0) |
| Bump 2.5 g instead of 3 g | -0.073 | 26 | +0.007 | -17.5 | -0.10 | nothing |

## 4. Removal front to the K floor (hoop 30 x 2.0, PT-CU removed, before the gusset trade)

| Floor X (BB-BF-F1) | RK-F8 | Diagonal kept: tube / total / K / pts | Bulkhead 350 mm, no diagonal: tube / total / K / pts |
|---|---|---|---|
| X | kept | 28.863 / 31.903 / 1071.8 / -37.93 | 28.499 / 31.539 / 919.2 / -38.56 |
| one diagonal | kept | 28.540 / 31.660 / 1032.5 / -37.83 | 28.176 / 31.296 / 900.1 / -38.42 |
| X | removed | 28.645 / 31.765 / 963.5 / -38.45 | 28.280 / 31.480 / 859.2 / -39.01 |
| one diagonal | removed | 28.321 / 31.521 / 938.8 / -38.36 | 27.957 / 31.157 / 845.4 / -38.72 |
| none | kept | 28.217 / 31.257 / 859.3 / -38.73 | 27.852 / 30.972 / 808.0 / -38.82 |
| none | removed | 27.998 / 31.198 / 819.0 / -39.01 | 27.634 / 30.834 / 776.2 / -38.92 |

The front stops at K 776, 27 above the 749 floor. The only removal left is CL-PB (-0.07 kg, K -26). Everything else is blocked by strength, the views check or the pickup test, not by K. Every step below K 1000 loses points: 100 N.m/deg is worth 0.88 pts = 0.69 kg.

## 5. Candidates (all: fail 0, views 0/0/0, zero modes 6, pickup test 3 rows as baseline, buckling util <= 0.25, clearances identical to the baseline's six shortfalls at CU, suite sizer r6Size2 confirms each as a fixed point)

| Candidate | Tube kg | Hot ends | Gusset kg | **Total kg** | K | pts | d pts vs baseline |
|---|---|---|---|---|---|---|---|
| Baseline r6 | 30.398 | 25 | 2.00 | 32.398 | 1106.6 | -38.372 | 0 |
| (a) stock four sizes, diagonal kept | 30.065 | 14 | 1.12 | **31.185** | 1120.1 | -36.760 | +1.61 |
| (a) stock, bulkhead 350 mm + no diagonal | 29.701 | 15 | 1.20 | **30.901** | 977.8 | -37.230 | +1.14 |
| (b) hoop 30 x 2.0, diagonal kept **(best on points)** | 29.270 | 19 | 1.52 | **30.790** | 1101.5 | -36.357 | +2.02 |
| (b) hoop 30 x 2.0, bulkhead 350 mm + no diagonal | 28.905 | 19 | 1.52 | **30.425** | 959.9 | -36.785 | +1.59 |
| Minimum mass, hoop 30, diagonal kept (no floor X, no RK-F8) | 28.728 | 21 | 1.68 | **30.408** | 871.5 | -37.540 | +0.83 |
| Minimum mass, hoop 30, bulkhead 350 mm + no diagonal | 28.364 | 21 | 1.68 | **30.044** | 826.2 | -37.476 | +0.90 |

The bulkhead variant costs points in every pairing (-0.28 to -0.36 kg, K -142, -0.43 to -0.47 pts): take it only if minimum mass is the goal. It lowers BT by 1.05 mm (overall height 350.00 mm) and is **unchecked against the cockpit templates and the impact attenuator / anti-intrusion plate size**.

### Member and tube changes against the baseline (node names)
Common to all four (a)/(b) candidates:
- Removed: PT-CU and PT_-CU_ (tube N). One diagonal of the bulkhead-bay floor X: (a) keeps BB-BF-F1_, (b) keeps BB_-BF-F1; the choice of direction is worth under 0.1 pts.
- Down one size (the two-rung jump undone): PL-PX, PL_-PX, PX-F1_, PX-F1: 31.75 x 1.245 -> 25.4 x 1.245.
- Up one size instead of gusset pairs: PB-PM, PB_-PM_, PM-PT, PM_-PT_, PB-DLa: 25.4 x 1.245 -> 31.75 x 1.245. DLa-DLb, DLb-PB_, PM-DHa, DHa-DHb, DHb-PM_: 19.05 x 0.889 -> 25.4 x 1.245. Engine mount stubs M8_-EA, M8-EB: 25.4 x 1.245 -> 31.75 x 1.245.
- Kept as is: PL-F7 both sides, RK-F8, RK-RK_, CL-CU at 25.4 (clearance).

(b) only: front hoop F1-F7-F8-FB-FT-FT_, main hoop M1-ME-M8-M3-MB-MT-MT_ and harness bar M3-M3_: 31.75 x 2.108 -> **30 x 2.0 (NEW SIZE)**. The floor is 173 mm2 and 11320 mm4; 30 x 2.0 gives 175.9 mm2 and 17329 mm4.

Bulkhead variant only: BT lowered 1.05 mm, diagonal BB-BT_ removed.

Gusset pairs, (b) diagonal kept, 19 ends: F7-F8 (2), F7_-F8_ (2), PL-PU (2), PL_-PU_ (2), PL-PX (2), PL_-PX (2), CL-PB (1), CL_-PB_ (1), PB-PM (1), PB_-PM_ (1), DLb-PB_ (1), BX-PU_ (1), BX-PU (1). (a) is the same without the four F7-F8 ends and with one end fewer on PL-PX: 14.

Minimum-mass candidates additionally remove the whole floor X (BB-BF, BF-F1 both sides) and RK-F8 / RK_-F8_, and gain one hot end on each BT-BX.

## 6. Benchmarks (published or self-reported steel spaceframes)

| # | Team, year | Mass | What is included | Engine | Rules / steel | Wheelbase, tubes | K | Source |
|---|---|---|---|---|---|---|---|---|
| 1 | Univ. of Southern Queensland, 2005 thesis | 38 kg (previous car 49 kg) | brackets handled separately; budget table says chassis 40 kg | not stated in the text read | FSAE-Australasia 2005; SAE 1020 DOM mild steel | 1650 mm | 485 N.m/deg FEA | https://sear.unisq.edu.au/527/1/AnthonyONEILL-2005.pdf |
| 2 | WPI, 2015 project for 2016 | 64 lb = 29 kg | "bare frame weight" | Yamaha YFZ450 single | Formula SAE; 4130 | 61 in = 1549 mm; 5/8 to 1 in tube | not given | https://digitalwpi.wpi.edu/downloads/sx61dn76r |
| 3 | Univ. of Delaware, 2014 | 75 lb = 34 kg | including engine mounts | not stated | Formula SAE; 4130 | not given | about 1800 ft.lb/deg = 2440 N.m/deg, simplified FEA | https://fsae.com/forums/archive/index.php/t-11777.html |
| 4 | Wollongong, to 2014 | 28 to 34 kg across years | not stated | 600 cc four-cylinder | FSAE-A; typically 4130 | not given | not given | same thread |
| 5 | poster "Dunk Mckay", 2014 | just under 30 kg built; about 25 kg redesign estimate, not built | built figure excludes all tabs | Yamaha R6 four-cylinder | not stated | not given | not given | same thread |
| 6 | poster "Jonny Rochester", 2014 | heading for 32 kg | not stated | not stated | mostly mild steel | not given | not given | same thread |
| 7 | Yeungnam Univ., 2004 | 33 kg | frame only, no brackets | not stated | FSAE 2004; mild steel 25.4 x 2.2 | not given | not given | https://www.fsae.com/forums/archive/index.php/t-3031.html |
| 8 | Penn State, 2004 | 51 lb = 23 kg off the jig; 54 lb projected | projection adds tabs and powder coat | not stated | FSAE 2004 | not given | not given | same thread |
| 9 | Univ. of Saskatchewan, 2004 | 53 lb = 24 kg | "complete" | not stated | FSAE 2004; all 1 in tube | not given | 1300 ft.lb/deg = 1760 N.m/deg | same thread |
| 10 | Univ. of Toronto, 2003 | 33 lb = 15 kg | space frame alone, panels extra | not stated | FSAE 2003 | not given | not tested | https://fsae.com/forums/archive/index.php/t-3115.html |
| 11 | whiteEagle Racing (Warsaw), three cars, paper 2024 | 40 / 37 / 32 kg | not stated | not stated | Formula Student | not given | 1740 / 2652 / 2392 N.m/deg FEA | https://www.matec-conferences.org/articles/matecconf/pdf/2024/03/matecconf_icdmv2023_01004.pdf |
| 12 | Portsmouth UPR-E-04 | 28.5 kg | with brackets | not stated (car name suggests electric) | Formula Student | not given | over 4500 N.m/deg, method not stated | https://sites.google.com/myport.ac.uk/joshwright/examples-of-my-work/formula-student-chassis |
| 13 | Western Washington Univ., 2018 paper | 33.4 to 46.5 kg (model family, from tube length) | bare tubes | stressed engine modelled | Formula SAE; hoops 2.4 mm, side impact 1.65 mm, rest 1.24 / 0.89 mm | not given | 865 to 1310 N.m/deg measured hub to hub on earlier cars | https://peer.asee.org/31162.pdf |

Reading of the table:
- No source gives total tube length or tube length per class, so the geometry comparison in section 7 cannot be made against a named frame. That part is derived from our own lengths and flagged.
- Every sourced figure at or below 25 kg is from 2003-04, or is an estimate for a frame that was not built. In the 2014 thread two posters put "about 25 kg" as the lowest a conventional rules-compliant steel frame goes.
- Built four-cylinder frames with a stated mass: just under 30 kg without tabs (5), 28-34 kg (4). A single-cylinder 4130 frame (2) is 29 kg bare.

## 7. Why we are heavier: like-for-like decomposition

### 7.1 What is counted
| Item | kg |
|---|---|
| Our true all-in figure (tube + gusset pairs) | 32.40 |
| Gusset pairs, 25 hot ends (benchmarks quote bare tubes or "off the jig") | -2.00 |
| Rack lateral RK-RK_ and engine mount stubs M8-EA / M8-EB (mount class) | -0.34 |
| **Bare frame tubes, comparable with rows 2, 5, 7, 8** | **30.06** |

### 7.2 Rules and tube minimums
- FS 2027 Table 2 and Formula SAE F.3.4.1 (2021 text) are the same for hoops (2.0 mm, 173 mm2, 11320 mm4) and for the bulkhead-support class (1.2 mm, 91 mm2, 6695 mm4). The side-impact / bulkhead / bracing class needs 119 mm2 in FS against 114 mm2 in FSAE: 0.39 kg on our 10.07 m.
- The FSAE size table is by size class, not by steel grade, so 4130 does not make rule tubes lighter there either. What 4130 buys is in the non-rule tubes and gussets. For us that pool is the 0.96 kg of strength upsizes plus 2.0 kg of gusset pairs; how much of it 4130 would remove was not modelled (ESTIMATE: part of it, not all).
- Our rule tubes per metre are at or below the usual FSAE picks: 31.75 x 1.245 is 0.936 kg/m against 0.967 kg/m for 1 in x 0.065 in. The exception is the hoop: 1.541 kg/m against 1.368 kg/m for 1 in x 0.095 in, +0.86 kg on 4.97 m.
- **Rule floor for our geometry: 23.64 m of rule tube costs 22.30 kg at the exact FS minimum areas (21.9 kg at FSAE areas), 22.7 kg in purchasable sizes.** We carry 23.47 kg, so 1.17 kg above the floor (0.91 hoops, 0.23 from 25.4 x 1.245 against 91 mm2).

### 7.3 Geometry
- A 25 kg frame at our tube mix (0.845 kg/m) has 29.6 m of tube; 28 kg has 33.1 m; we have 36.0 m (34.1 m in the candidates). ESTIMATE by scaling, not a benchmark.
- With the rule floor at 22.3 kg, a 25 kg bare frame of our rule-tube length leaves 2.7 kg for everything else. We have 7.8 kg there (1.17 oversize + 6.59 non-rule without mounts). **The gap to 25 kg is in non-rule structure, not in rule tubes.**
- Long items of ours: side impact 6.56 m because front hoop to main hoop is 1073 mm. Each 100 mm of cockpit length is about 0.55 kg in the six side-impact members (ESTIMATE). Bulkhead to rear post is 2297 mm on a 1550 mm wheelbase.

### 7.4 Stiffness and strength margins
- K 1107 against 749: the members that exist for stiffness weigh 2.76 kg. The removal front shows that giving up K from 1072 to 819 frees 0.87 kg of tube (1.23 kg to K 776 with the bulkhead variant) and loses about 1 point. The stiffness margin is not where the mass is.
- Strength upsizes 0.96 kg: BX-PU, PL-PX, PX-F1 from 19.05 to 31.75 mm (0.88 kg) and PB-DLa (0.07 kg). They carry bending because the loads enter between nodes. The candidates keep about 0.7 kg of this in the front bay (BX-PU at 31.75, PL-PX / PX-F1 at 25.4).
- Gussets 2.0 kg at 25 ends, same cause.

### 7.5 Engine package
- Rear diff cage (CU-PM, CL-PB, PB-PM, PM-PT, PB-DLa, the four diff laterals DLa/DLb/DHa/DHb): 3.47 m, 2.26 kg in the baseline and about 2.8 kg in the candidates, where it takes most of the upsizes. Plus PT-CU 0.42 kg and the engine mount stubs 0.19 kg.
- A four-cylinder does not explain the gap by itself: benchmark 2 is a single at 29 kg bare.

### 7.6 Who can change what
| Item | kg available | Type |
|---|---|---|
| Gusset pairs traded for upsizes, two-rung jump undone | 0.87 | choice, now |
| Hoop and harness bar tube 30 x 2.0 | 0.40 net (0.80 tube) | choice, now; new size to buy |
| PT-CU pair, one floor diagonal | 0.50 | choice, now |
| Rack lateral | 0.16 | choice, needs a rack-mount decision |
| Bulkhead 350 mm + no diagonal | 0.28 to 0.36 | choice, costs 0.43 to 0.47 pts, template check needed |
| Floor X fully out, RK-F8 out | 0.38 net | choice, costs about 1.2 pts |
| Remaining gusset pairs (19 ends: PL-PU, PL-PX, F7-F8, rear cage) | 1.5 | layout: bring pickup and diff loads onto nodes |
| Rear diff cage | part of 2.8 | layout: diff carried by rule members or the engine |
| Cockpit length 1073 mm | about 0.55 per 100 mm (ESTIMATE) | layout, driver template limited |
| Rule tubes at minimum area | 22.3 (22.7 purchasable) | rule-imposed |
| Unalloyed steel only, 119 mm2 class | 0.39 against FSAE, plus the 4130 effect | rule-imposed |
| Bulkhead diagonal over 350 mm (T 3.17.7), C floor on the rear side frames (T 1.1.18) | 0.36, about 0 | rule-imposed |

## 8. Unverified or open
- FS Rules 2027 v1.0 text could not be opened from the project in this session. Rule numbers and values (T 3.2.1 Table 2, T 3.2.5, T 3.17.7, T 1.1.18) come from the previous agent's reading through a summarising web reader and from the task statement.
- 30 x 2.0: listed as a stock precision tube in E235 by a European supplier (https://moris.eu/en/product/2009148/seamless-tube-precision-30x2-e235-n-l-6-m). Not checked: UAE availability, a grade with at least 305 MPa yield that meets the T 3.2.2 chemistry (E235 is nominally 235 MPa), and wall tolerance on a nominal 2.0 mm against the 2.0 mm minimum. Fallback 28.575 x 2.108 costs about 0.1 pts more (previous agent's table, not re-run).
- Bulkhead lowered 1.05 mm: unchecked against cockpit templates and attenuator / plate dimensions.
- The pickup test evaluates one side only (8 rows). Any future one-sided removal must be mirrored before it is believed.
- The clearance table excludes the mount class, so the M8_-EA / M8-EB upsize to 31.75 mm next to the engine is not clearance-checked. Keeping them at 25.4 with gusset pairs costs 0.11 kg.
- Gusset pairs: a single plate may be enough where one bending plane dominates. Not evaluated; the credit as coded needs the pair.
- The gusset trade is a first-improvement sweep run to convergence, not a global optimum. The removal enumeration covered floor X (3 states) x RK-F8 x bulkhead variant with PT-CU removed; PL-F7, rack lateral, CL-PB and the C floor were tested one at a time.
- Benchmarks 3-10 are forum self-reports. Engine type, inclusion and rule year are missing for several, as marked. The claim that 2003-04 rules mandated fewer members was not checked.
- All "ESTIMATE" items in section 7 are scaling arguments, not model runs.

## 9. Files
- `mass_results.mat`: previous variables plus `CANDN` (six candidates: unsized model M0, sizing options, sized model r.Ms, clearances, sweep log), `clearBase`, `ENUM` (removal enumeration).
- `mass_cand.mat`, `mass_enum.mat`: working copies. Helpers added: `msClear.m`, `msUpsweep.m`. Scripts: `mrq\done\n001-n006.m`, outputs `mrq\out\n001-n006.txt`.
