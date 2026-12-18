# MR003 handoff r2: pause at 22 Nov 2026, ~13:30 UTC

The session was paused because the lead is near his usage limits. Each workstream was told to checkpoint to disk and stop.
The Project is full: writes are refused until the lead frees space. This file is the laptop copy: C:\MR003_CAD\MR003_handoff_r2_22nov.md.
Rules: FS 2027 v1.0. Car frame: X rearward from the front axle, Y left, Z up, mm.

## 1. Done today (results and where they are)

| Item | Result | Location |
|---|---|---|
| Deck | 51 slides: points, MC + tornado, kinematics, mass added. Still quotes model A numbers (572.54 / 604.06 / 412.42); must move to model B in d3 | artifact 245c8641-db6a-4847-a896-6f414649e048 (https://claude.ai/artifact/5VRaHoxprGhoRkwx5dcSSb); working copy /mnt/user-data/outputs/artifacts/245c8641.../project/ |
| Wheels r2 | Hoosier 43167 20.0x7.5-13 on Keizer 13x8. In the SolidWorks assembly as MR003A_SUS_005_WheelsR2HoosierKeizer | C:\MR003_CAD\susp_r2\wheels\ |
| Steering r1d | ISSUED. TRO_L (-86.819, 553.334, 345.328); rack not moved; stops +-27 mm; HXAM-5T inner rod ends (22 deg). Tie rod to rim 10.3 mm, pushrod to rim 6.2 mm (T 2.6.4 >= 5). Lock 23.65 / 24.60 deg; Ackermann 9.1 %; turning diameter 8.94 m (D 1.1.10 <= 9). Arm 65.3 mm; tie-rod force 1.27x (1.63 kN). Open: NARRco clevis M8 pin vs HXAM 5/16 bore. SUS_006 (+-30 stops) is superseded | C:\MR003_CAD\susp_r2\steering_r1d\ (MR003A_SUS_007_TROMove.md) |
| Exhaust H2a | ADOPTED. Tail +5/+10/+5 mm, can +5. Hot gaps >= 40.9 mm; T 2.1.3 margin 28.9 mm; CV 3.1.2 margins 68.4 / 110.8 mm. STEPs issued | C:\MR003_CAD\closeout\MR003A_IE_007_ExhaustH2a*.step, MR003A_IE_002_ExhaustH2a.md, MR003A_IE_001_* |
| Perf results | All jobs ran, e137-e147. Model B (realistic launch floor) is the score basis: 13/52 gives 572.07 / 600.40 / 409.19; 13/52 stays the best ratio. Fuel 3.87 L weighted, 4.20 L on the worst course. Setup sheet: ARB 262 / 500, rear pinned at the search bound | C:\MR003_CAD\closeout\MR003A_PERF_001_FloorGearingSetupFuel.md, figs\ |
| Fuel tank r3 | PASSES, no change: usable >= 5.07 L vs 4.20 L; >= 78.8 mm to H2a | C:\MR003_CAD\closeout\MR003A_FUEL_001_* |
| MRSolve fixes | Approved and APPLIED, .bak_22nov beside each file, NO commit. (1) fsEventTimesQSS.m: model B default. (2) stageFrameStructure.m: leadingNumber fix, plus the dash2\code shadow copy. (3) mhbStrength.m: inertia relief, which removes 53 kg of phantom engine-stand-in mass | FSAE_SimSuite (scoring\private, solveline\stages, runs\_dev\dash2\code, runs\_dev\mhb) |
| Frame cross-check | Independent beam FE matches MRSolve: K 925.6 / 839.8 (engine in / out) vs 925.3 / 839.6; worst U 0.959 (F1_R-FL1_R); worst buckling 0.239. Findings: bolted MH braces give K 873.8 / 799.0 (-5.6 %); the inertia-relief fix takes U to 0.970; at the 180 MPa weld basis, 21 members exceed 1 (worst 1.63). The weld basis is the biggest structural risk | C:\MR003_CAD\closeout\MR003A_FRM_007_* |
| Carrier plates r2 | DONE (topology). 0.427 kg per plate vs 0.636 (-0.418 kg per car); min FoS 1.52 over 30 cases; buckling SF 5.2; same interfaces | C:\MR003_CAD\structures_r2\MR003A_DRV_003_CarrierPlatesTopoR2* |
| IA + AIP | FSAE-IA-12 standard foam IA. AIP A: bolted 4 mm 6061, 1.887 kg. AIP B: welded 1.5 mm steel, 1.648 kg, CHOSEN. T 3.17.2 FAILS at true static (+10 mm nose-up) by 1.6-3.8 mm. Lead chose to lower the bulkhead plus AIP B | C:\MR003_CAD\structures_r2\MR003A_IA_00x_* |
| SolidWorks | Units now MMGS (69 docs + templates; true-size check PASS). CAM add-in off. Wheels r2 inserted. Mass props for 51 parts; index of 58 rows. 13 screenshots + D01-D20 detail views. Idle, waiting for the combined swap | C:\MR003_CAD\MR003A_release\ (units_audit_22nov.csv, MR003A_sw_massprops_r2.csv, MR003A_ASM_000_Index.csv), screens_22nov\, detail_views_r1\, sw_status_22nov.txt |
| Render | Preview STOPPED at frame 158 by the lead; a full re-render comes at the end. ply5 has the wheels r2 meshes | E:\MR003_render\frames_showcase_preview_22nov_stopped\, ply5\ |
| Cleanup | Stale processes ended, including SolidWorks after a 13.5 GB leak and a stray second SolidWorks instance | - |

## 2. In progress at the pause (each folder has a PROGRESS.md with the resume point)

| Workstream | State | Folder |
|---|---|---|
| ARB F/R (SUS_008) | Earlier partial results voided (rear pivot was 3.5 mm off RR5; front rod-end angle 32-46 deg). Rebuilt, kinematics validated (MR 0.888 / 1.016). DE layout search running: transmission >= 45 deg, rod-end <= 18 deg, no falling rate, sized at 1.84 g. Rocker r2 (F) / r3 (R) get ARB pickups | C:\MR003_CAD\susp_r2\arb\ |
| Uprights + hubs r2 | Loads done: 30 cases per corner on the mass envelope. Hub checks pass: stud slip 1.5x / 2.1x, spline 0.16, bearing s0 1.4 F / 1.6 R. Front upright FE iteration 1, braking: p99.99 297 MPa (FoS ~1.5) but a 1097 MPa hot spot; iteration s1 running. Rear not yet run. NOT sized yet | C:\MR003_CAD\uprights_r2\ (cloud work dir /home/claude/upr2) |
| Swan neck S1 r2 | The r1 outline fails face wrinkling (FoS 0.4) at the hook corners. r2: column +22 mm forward, R40/R15 fillets, Rohacell 110 core [A]; variants r2e-r2h | C:\MR003_CAD\structures_r2\ |
| Bulkhead lowering (FRM_008) | r6.3g (-4 mm) and r6.3g6 (-6 mm) skeletons built. -4: FE K 923.7 / 838.0, U 0.9587, T 3.17.2 margin only 0.22 mm. -6 gives 2.2 mm. F1 arm r3 (60 mm bolt spacing; r2's M4 pair was overloaded) and IA B STEPs built; clash check running | C:\MR003_CAD\structures_r2\, C:\MR003_CAD\MR003_frame_r6p3g*_skeleton.csv |
| Close-out audit (RULES_004) | Done: steering r1d skeleton diff CSV, MHB jig spec, parts-not-in-ASM list, straps geometry. Running: strap sweep, radiator/sidepod skin clash fix, front rocker r1 FE. New finding: the Nord-Lock washers on the CV 1.3.3/1.3.4 brackets are not a positive lock under T 10.2.2 | C:\MR003_CAD\closeout\ |

## 3. Lead decisions needed
1. Bulkhead: -4 mm (0.22 mm margin) or -6 mm (2.2 mm). Recommended: -6, unless the checks show a cost.
2. Mass basis for d3: d2_mass_components.csv says 315.71 kg / CG Z 320.3; MR003_d2_car.mat says 320.76 kg / CG Z 306.7. Resolve this from the SolidWorks mass props.
3. Weld basis: 305 assumed vs 180 MPa (T 3.2.4). 21 members fail at 180.
4. IA adhesive: >= 24 MPa product and datasheet (e.g. DP460 [A]).
5. NARRco clevis vs the HXAM-5T rod end.

## 4. Remaining chain (timeline estimate, from resume)
| Step | Est. | Machine |
|---|---|---|
| Finish ARB, uprights/hubs, S1 r2, FRM_008, RULES_004 | 2-4 h | cloud |
| Step 0: native feature-tree recipes (all machined/cut parts, final geometry) | 1-2 h | cloud |
| Step 1: SolidWorks combined swap. Parts: steering r1d, ARB, uprights/hubs, CP r2, S1 r2, IA/AIP B, H2a, bodywork Config A (+NoBodywork state), frame rebuilt from r6.3g(6) with macros MR003_1/_2/_3, native rebuilds N01-N10 (+N11). Then mass props, screenshots (window maximized), close SolidWorks | 1.5-2.5 h | laptop |
| Step 2: car d3 in MRSolve: mass table from SW, stops +-27, ARB box widened (rear >= 750), H2a/tank CGs, model B. Score, MC, sensitivity, kinematics, setup, events, gearing, fuel (one mhb queue) | 1-2 h | laptop MATLAB |
| Step 3: re-tessellate to ply5, then showcase (960 frames) + stills + turntable + exploded | 2-3 h | laptop GPU (parallel with step 2) |
| Step 4: deck to d3 (model B) plus new slides; Step 5: final handoff | 1-2 h | cloud |
Total about 8-13 h of work.

## 5. Plan and logs
- Plan: C:\MR003_CAD\MR003_final_pass_plan_r0.md (r1, step 0 added).
- SolidWorks log: C:\MR003_CAD\sw_status_22nov.txt.
- Leftovers that can't be deleted: ~$ lock files, *_nobody_* screenshots, SHOWCASE_STOPPED_preview_superseded.txt.
- A one-shot check-in is scheduled for 13:32 UTC. Deleting it was blocked; it will fire once and not reschedule.
