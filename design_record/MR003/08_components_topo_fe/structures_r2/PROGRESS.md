# MR003 structures r2 - PROGRESS (restart-safe log)
Started 22 Nov 2026 (UTC). Cloud outputs: /mnt/user-data/outputs/MR003_structures_r2/ ; laptop C:\MR003_CAD\structures_r2\
All compute in the cloud container. SolidWorks swap done later by another agent.

| # | Item | State | Files |
|---|---|---|---|
| 1 | Diff carrier plates r2 (2D SIMP topology, all cases) | DONE 12:50Z: 0.427 kg/plate (r1 0.636), FoS 1.52, buckling 5.2 | MR003A_DRV_003_* |
| 2 | Swan neck S1 r2 on r6.3e rear post | DONE: r2k issued, 0.650 kg/neck, min FoS 1.53 (wrinkle 1.89), lateral mode 39 Hz | S1\MR003A_AER_005_* |
| 4 | FRM_008 bulkhead -6 (r6.3g6 ISSUED) + F1 arm r3 + IA/AIP B | DONE: clash fixed (rear block cut by the FW main), T 3.17.2 margin 2.22 with tol | FRM_008\MR003A_FRM_008_BulkheadMinus6.md, C:\MR003_CAD\MR003_frame_r6p3g6_skeleton.csv |
| 3 | Impact attenuator + AIP real geometry | DONE 13:00Z: options A bolted / B welded; T 3.17.2 FAIL 1.6-2.6 mm at true static -> lead decision | MR003A_IA_001_*, MR003A_IA_002_* |

## Log
- 11:40Z inputs staged to cloud (/mnt/user-data/uploads/...). Cloud scripts: /home/claude/str2/ (topo2d.py SIMP 88-line + Heaviside; fe_plate.py P2 plane stress + Morley buckling, validated: strip 245x40x8 pinned 20.8 kN vs Euler 20.1 kN).
- CP r2: loads = r6p3e_engine_end_forces.csv (14 cases, design = raw x 1.5 / 1.15) + chain 8909 N L / -1345 N R on the bore (case 4) + overrun bound (case 15). Topology sweep vf 0.15/0.20/0.25/0.30 (design fraction), shared outline L+R (30 cases), running.
- S1 r2: design space = MR003_RW_S1_topo_body_r1_rh_holes.step, pins RWC1/RWC2 on PM (r6.3e), loads 31.73 m/s RW 687 N + 159 N per side + 3 g bump / braking 2.45 g. Topology vf 0.25/0.35 running.
- IA: standard foam IA FSAE-IA-12 (IMPAXX 700) 14.0 x 12.0 x 10.0 in, front face 8.0 x 4.0 in [C from 21.8/16.7 deg]; AIP 4 mm 6061 bolted 8 x M8. STEP built (cloud outputs). Checks running. FINDING: T 3.17.2 350 mm box top 336.5 at design attitude, ~351.6 with front static +10 -> lead decision.
- 12:25Z RESUMED (new agent). Found: CP topo vf0.15/0.20 done, vf0.25/0.30 killed (not needed); S1 topo vf0.35 done; IA STEP + checks done, md missing.
  The old interp (morphological opening) dropped thin members -> replaced by a lines-and-arcs rebuild: CP = lug rings + 6 straight members (vf0.15 layout, M2/M5 hug the bore ring), fillet2D R6, pockets kept if they hold R6; FE polygon = discretised B-rep (FE = STEP). Scripts /home/claude/str2/r2/.
  CP a0 (old shapely build, 0.489 kg): min FoS_far 1.66 (L09 bump RL, M1 EC-FH bending), buckling SF 5.7 -> sizing M1 >= 14, others to 12 mm min.
  S1 r2: r1 outer B-rep minus filleted pockets from the vf0.35 voids (slivers filled). IA: T 10.1.4 e/D finding on the side bolts (Y 189 -> e/D 1.31), options being written.
- 13:20Z item 4 added by coordinator (lead chose option 1 + AIP B): MR003A_FRM_008_BulkheadMinus4. r6.3g (-4) and r6.3g6 (-6, needed for >= 2 mm T 3.17.2 margin incl. angle tol) skeletons built; beam FE done (K 923.7/838.0 vs 925.6/839.8; worst U 0.9587); F1 arm r3 (bolt spacing 60 mm: r2 M4 pair overloaded by the FW cantilever moment) + IA B STEPs built; clash check running.
- S1: r1 outline itself fails face wrinkling (FoS 0.4) at the hook re-entrant corners; r2 fix = column +22 mm forward, R40/R15 corner fillets, Rohacell 110 core [A]; pockets cost 8x fore-aft stiffness. Variants r2e..r2h in /home/claude/str2/r2/.

## PAUSE 22 Nov ~13:50Z (lead near usage limits). Nothing is running that matters; all results are saved here and in the cloud outputs.
### Numbers so far
- Item 1 CP r2: DONE. 0.427 kg/plate (r1 0.636), FoS 1.52, buckling 5.2.
- Item 3 IA: DONE. Lead chose option 1 + AIP B (welded 1.5 mm steel).
- Item 4, -4 mm vs -6 mm side by side (r6.3e in brackets):
  | | r6.3g (-4) | r6.3g6 (-6) |
  |---|---|---|
  | T 3.17.2 margin, nominal / 22.1 deg tol (target >= 2) | 1.43 / 0.22 | 3.43 / 2.22 |
  | K in / out N.m/deg (925.6 / 839.8) | 923.7 / 838.0 | 922.7 / 837.1 |
  | K with bolted MH braces (873.8 / 799.0) | 872.0 / 797.3 | 871.1 / 796.4 |
  | worst U_tip F1_R-FL1_R (0.9591) | 0.9587 | 0.9584 |
  | FAIL members (0) | 0 | 0 |
  | worst tube buckling F1_L-F1_R (0.2385) | 0.2376 | 0.2371 |
  | F1 arm r3 top / gap to AIP bottom | 151.0 / 3.125 | 149.0 / 3.125 |
  - Rules: T 3.14.1, T 3.17.7 (399.95 x 350.00), T 2.2.1, T 4.2.3, T 3.19.4 (111.9 kN; FW max Z in the AIP slab 126.8), T 3.20.2: all PASS.
  - Pre-existing (not caused by the move): BT-FB / BT-F8 included angle 24.9 deg < 30.
- F1 arm r2 finding: the M4 tab pair is overloaded by the FW cantilever moment (5.9 kN vs 4.2 kN ultimate). Arm r3 spaces the bolts 60 mm apart: 2.21 kN, FoS 1.90 ult / 1.52 yield. T 3.19.4 unchanged.
- S1: r1 fails (wrinkling FoS 0.41). r2i (+22 mm column) clashes with the CT_L-CU_L tube by 7 mm. Candidate **r2k**: +5 mm column, R40/R12 notch fillets, faces 2.0 mm, Rohacell 110: 0.650 kg/neck, FoS c 1.86 / wrinkle 1.89 / buckling 1.53, lateral mode 39 Hz, CT-CU clearance 10 mm. Pocketed r2j fails (FoS 1.1, kx 25 N/mm).
### Exact resume point
1. Re-run frm8/fwint.py (exact arm r3 / tab x FW r4 intersection). If the overlap is > 0, start the rear block at X -564.5.
2. S1: make the r2k PNG (r2/s1_png.py with tag r2k, S1_TF=2.0); 3-D clearance r2k vs wing LE and CT-CU; finalize MR003A_AER_005 md.
3. Copy r6.3g6 (or g) skeleton to C:\MR003_CAD\ root once the lead picks. Both are already in FRM_008\.
4. Final "STRUCTURES DONE" message + STEP list.
### Lead decisions needed
- (a) Bulkhead -4 (0.22 mm tolerance margin) vs -6 (2.22 mm, recommended).
- (b) S1 r2k: accept +0.18 kg/neck over r1 (which fails), or try hook-only UD caps, or add a stay to CT-CU.
- (c) CP overrun bound [A] (M2 14 mm vs 12 mm).
- (d) IA adhesive TDS >= 24 MPa (DP460-class).
- (e) BT-FB / BT-F8 24.9 deg weld access (gusset / weld sequence).
### Env vars for the S1 variants (scripts\r2\s1_geom.py, s1_run2.py)
- r2k = S1_ZCUT=0 S1_CORNER_R=40 S1_UPPER_R=12 S1_WIDEN=5 S1_CORE=110 S1_TF=2.0
- Beam FE: scripts\frm8\MR003A_FRM_008_BeamFE_r6p3g.py --skeleton <csv> --out <dir> --dz-bulkhead <4|6>

## RESUMED + CLOSED 22 Nov (lead: -6 mm). STRUCTURES DONE.
- r6.3g6 issued at C:\MR003_CAD\MR003_frame_r6p3g6_skeleton.csv (r6.3e untouched; r6.3g kept for reference only).
- Arm r3 g6: the rear block overlapped the FW main TE by 1.12 mm3, so it is now cut by the main. Tab-to-FW gap 2.13 mm.
- S1: r2e-r2h all fail (FoS 1.0-1.1). r2k is issued (the only variant that passes and has no clash). The SUPERSEDED r2i files are kept for the record.
- Open decisions: S1 +0.18 kg/neck vs hook-only UD caps or a CT-CU stay; CP overrun bound [A]; IA adhesive TDS; BT-FB/BT-F8 24.9 deg weld access; SolidWorks rebuild from r6.3g6 (swap batch).

## C21 (22 Nov): r6.3g7 = r6.3g6 + steering r1d (RULES_004 ST1, 24 rows) + RR5. DONE, tabs PROVISIONAL.
- Skeleton: C:\MR003_CAD\MR003\02_cad\current\MR003-FRM-FRAME-SKEL-r6.3g7.csv (+ root copy, _diff.csv, 42 rows). r6.3g6 untouched. RS/RK +3.42 mm onto the r1c rack.
- FE: K 922.7 / 837.1, bolted 871.1 / 796.4, worst U 0.9576, 0 FAIL, buckling 0.2369 (e062 loads; steering 1560 N and RR5 loads not in this FE -> MRSolve re-run OPEN).
- Tabs: MR003-TAB-TABS-CAD-r6.3g7(.step/_SW.step), 82 solids, 3.31 kg. r6.3f pack re-landed on the moved tubes (max local shift 1.48 mm, PU-RK doublers) + F1 tab r3 + 4 CP r2 frame tabs (e/D 1.67).
- OPEN: TRI rack-clamp tabs; re-wrap the PU-RK doublers / FBCP E1 saddle; RR5 ear-1 host 1.16 (pre-existing); r6.3f generator not found (full regen); BT 24.9 deg weld angle; MRSolve re-run on r6.3g7.
- FE with RR5/r1d loads (addendum s5 in MR003-FRM-FRAME-SKEL-r6.3g7.md): worst U 0.9363, 0 FAIL, hot 13, buckling 0.2377, K unchanged; PU-RK +0.095, RK-RS +0.064.
- FINDING: the RR5 ear-1 design basis (4477 N/ear, equal split) is not conservative. The load line is 21.4 mm off the bearing mid-point, so ear 1 carries 9257 N design: host 2.40, weld 1.97, root 2.05 (305 basis). Rec: re-centre the bearings on the load line (rearact5 re-solve), then a 3.0 mm doubler. Skeleton/tabs NOT changed pending the lead/RR5 decision.
- r6.3g8 (22 Nov): rocker r03b ears applied, PB-PM 31.75x2.108, FWA/FWS at the F1 r3 stations (-576/-516). Tab pack r6.3g8 (79 solids, 3.54 kg): new ear 1 (t6, foot 50), ear 2 bridge plate (t5), 3.0 mm PB-PM doubler; F1 tab owned by the tab pack (1 per side). Ear check (scaled tabCheck) max 0.95 @305 (weld), host 0.92. FE: K 925.0/837.4, U 0.9407, 0 FAIL, buckling 0.2378. OPEN: ear 2 L 3.4 mm to the rocker arm root (needs a relief), real tabCheck run, FWMNT r03 must drop its F1 tab.
