# MR003 final pass plan, r1 (22 Nov 2026, 12:00 UTC; native feature-tree step 0 added)

The lead's directive: all open items done, engineering done, then redo the renders, presentation, scoring and solves on the final car.
The showcase preview render was stopped at frame 158 by the lead's decision, because it showed superseded parts. Its frames are in E:\MR003_render\frames_showcase_preview_22nov_stopped\.

## 1. Engineering workstreams (cloud compute; output in C:\MR003_CAD\...)
- Suspension: steering r1d ISSUED (stops +-27 mm, TRO (-86.819, 553.334, 345.328), HXAM-5T inner rod end) -> susp_r2\steering_r1d\; ARB front and rear with rocker pickups -> susp_r2\arb\
- Uprights and hubs: uprights front and rear, hubs, FE, T 2.6.x -> uprights_r2\
- Structures: diff carrier plates r2 (topology), swan neck S1 r2 on the r6.3e rear post, standard IA + AIP -> structures_r2\
- Close-out: muffler T 2.1.3 fix, MRSolve e137-e147 read, fuel tank, closing audit RULES_004 (brackets, straps, radiator/sidepod, MH brace jig, skeleton rows) -> closeout\
- SolidWorks: MMGS units pass and true-size proof, wheels r2 insert, frame beam FEA (torsion) -> MR003A_release\, screens_22nov\

## 2. Final chain (in order, once every STEP is on disk)
0. Native feature trees (scheduled by the lead AFTER all other engineering work).
   - Write native-rebuild recipe CSVs (schema of C:\MR003_CAD\native\macros\*_native.csv) for every machined or cut part in its FINAL geometry: tabs, rockers (with ARB pickups), carrier plates r2, mounts, steering r1d parts, uprights and hubs r2, ARB, brackets, AIP, S1 r2 metal parts.
   - Build the recipes in the cloud, check each one by rebuilding in cadquery (volume within +-0.5 %), and refresh any superseded r1 recipes.
   - Wings, bodywork, the IA block and bought parts stay imported.
   - Then run N01-N10 (plus N11 if a new record type is needed for 3D machined parts) in SolidWorks as part of step 1. Native parts replace the imported bodies in place, with a volume/CG check against the import.
1. SolidWorks combined swap batch.
   - Parts: steering r1d, ARB, uprights/hubs r2, carrier plates r2, S1 r2, IA/AIP, muffler fix, tank, brackets.
   - Then: mass properties, final screenshots and detail views, the release index, then close SolidWorks.
2. Car (d3) in MRSolve.
   - Mass table from the SolidWorks mass properties plus the new parts (unsprung mass from uprights/hubs).
   - Steering lock limited by the +-27 stops; ARB box widened (rear to at least 750 N.m/deg); new muffler and tank CGs.
   - One mhb queue (single worker, no parpool): fsScoreCar, MC, sensitivity, kinematics, setup sheet, event setups, gearing, fuel.
   - Scores reported as capped / uncapped / FSG.
3. Render.
   - Re-tessellate the final release STEPs into ply5 in the cloud.
   - Rebuild the showcase (EEVEE, 960 frames) and the stills, and regenerate the turntable and exploded sets on the laptop GPU.
   - Runs in parallel with step 2 once SolidWorks is closed (RAM protocol).
4. Deck: car (d3) numbers everywhere, and slides for steering r1d, ARB, uprights, carrier plates, S1, IA, exhaust, tank, setup, gearing and fuel, audit and release. Positives only.
5. Handoff r2 to the laptop (the Project is full; the lead must free space for Project writes).
