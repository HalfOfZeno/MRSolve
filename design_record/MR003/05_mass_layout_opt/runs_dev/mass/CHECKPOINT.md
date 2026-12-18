# MR003 frame mass study - CHECKPOINT (paused 18 Nov 2026, on coordinator request)

Status: PAUSED mid-study. No verdict yet. Baseline reproduced, helpers written, lever batch m005 queued (written to mrq\in just before the pause; it will have run - read mrq\out\m005.txt first on resume, nothing from it has been read yet).

## Done / measured (MATLAB R2026a, mrq instance, workspace persistent)
- Baseline reproduced exactly (m001): fail 0, tube 30.3985 kg, gussets 1.000 kg (17 members, 25 hot ends), K 1106.64 N m/deg, views 0/0/0, zeroModes 6, worst util 0.858, 2 passes. pts = -37.102.
- `msBuild(I5, {'PTCU','F1x'}, mounts0, B.legs)` is isequal to B.Mbase (members, nodes, tubes, views, hosts). `msSize` with empty options returns r6Size2's tubes and mass exactly.
- One evaluation (size + K) costs about 1 s, so exhaustive enumeration of topologies is affordable.
- Mass by class, sized baseline (kg): hoop 7.657 (4.969 m of A) | impact 6.140 | bracing 1.999 | bulkhead 1.287 | FBHS 3.460 | bracing-support 2.922 => rule classes 23.465 kg. Non-rule: non-primary 2.933, stiffness 2.762, strength 0.899, mount 0.341 = 6.935 kg, plus 1.00 kg gussets.
  By tube: A 4.97 m, B 11.71 m, C 11.92 m, N 7.39 m.
- Finding: r6Size2 steps a mirrored row once per failing SIDE in one pass, so rows BX-PU_, PL-PX, PX-F1_ jumped N -> B without C being screened. One rung per pass (msSize so.oneRung): tube 30.079 + gussets 1.24 (19 members, 31 ends) = 31.319 kg, K 1091.6, pts -37.080 (delta -0.080 kg, -15.0 K, +0.022 pts).
- Rules (FS Rules 2027 v1.0). The Projects tool is NOT available in this session, so the values were read from the official PDF on formulastudent.de via WebFetch (a summarising reader, not verbatim text); they match the suite's rules/sesTubeCheck.m. T 3.2.1 Table 2: hoops + shoulder harness bar t >= 2.0 mm, A >= 173 mm2, I >= 11320 mm4; impact structures / front bulkhead / roll hoop bracing t 1.2, A 119, I 8509; FBHS / main hoop bracing supports t 1.2, A 91, I 6695. T 3.2.5: t < 1.2 or I < 6695 = non-structural. No OD minimum. T 3.2.2: unalloyed carbon steel (C <= 0.3 %, Mn <= 1.7 %, others <= 0.6 %), so 4130 would be an alternative material. T 3.2.4: 305 MPa continuous, 180 MPa welded.
- Rule flag: front bulkhead overall is 399.95 wide x 351.05 mm high (BB z 174, BT z 493.3, tube B OD 31.75). T 3.17.7: taller than 350 mm overall needs a diagonal / X-brace of FBHS tube for the standard IA without testing. So bhDiag (BB-BT_, tube C) is rule-required unless the AIP is physically tested or the bulkhead loses 1.05 mm: option noBhDiag is NOT free.
- Tube candidates against Table 2 (kg/m, A, I, Z): current A 31.75x2.108 1.541 / 196.3 / 21671 / 1365. Hoop-legal and lighter: 25.4x2.413 1.368 / 174.3 / 11637 / 916; 28.575x2.108 1.376 / 175.3 / 15446 / 1081; 30x2.0 1.381 / 175.9 / 17329 / 1155; 25x2.5 1.387 / 176.7 / 11320.8 / 906; 26.9x2.3 1.395 / 177.8 / 13564 / 1008. Area floor 173 mm2 = 1.358 kg/m, so the hoop lever is worth at most about 0.9 kg on 4.97 m (ESTIMATE until m005 is read).
  B 31.75x1.245 has A 119.28 against 119: already at the floor, no lighter B exists. C 25.4x1.245 has A 94.45 against 91: at most 3.6 % (26x1.2 would be 0.734 against 0.741 kg/m): negligible.
- Baseline pickup test already has 3 non-passing rows (FURAI, RLFAI, RUFAI plan angle < 30 deg): use 'no regression' as the criterion.
- Earlier 1024-set search (r6_search2, slightly different model): lightest feasible set 29.689 kg at K 881 (PTCU+F1x+noFloorXbb+noBhDiag), so the builder options alone do not reach 28 kg.
- Bound (ESTIMATE): rule classes at minimum tubes are about 22.6 kg, so 25 kg looks out of reach; 28 kg needs about 2.5 kg out of 7.9 kg of non-rule tubes + gussets.
- Gusset mass convention: r6Size2 counts ONE 0.040 kg plate per hot end; bfeGussetCredit's header says TWO per hot end (two bending planes). With two, baseline gussets are 2.0 kg, not 1.0. Flag in the report.

## Files created (all under runs\_dev\mass)
msSize.m (r6Size2 copy: ladder, oneRung, noGusset, gussetKg), msEval.m, msPts.m, msRow.m, msFinal.m (r6Final copy, rack / cfloor switches), msBuild.m, msRemove.m (remove rows, or keep one half of an X), mass_results.mat (RES: baseline, baseline oneRung; m005 appends), mrq\in\m001-m005.m, mrq\out\m001-m004.txt (m005.txt expected).

## Exact next steps
1. Read mrq\out\m005.txt: lever 1 (five hoop tubes as tube H, ladder N-C-B-H), lever 3 (S 15.875x0.889, 12.7x0.889, 16x1, 12.7x0.711, two small sizes, 8-size rich ladder), lever 5 (13 option toggles), lever 6 (noGusset), lever 7 (waive rack / C floor / both), lever 8 (bump 2.5 g; bump + curb 2.5 g). Fix any error and re-run under a new name (m006...).
2. Lever 6 detail: per gusseted row, try one rung up and keep it if tube + gusset mass drops; report at 0.040 and 0.080 kg per hot end.
3. Lever 4: greedy backward elimination with msRemove on (a) the stock catalogue and (b) the best tube set. Candidates: floorXbb (BB-BF, BF-F1_; X / one diagonal), floorX (PL-PX, PX-F1_), FH-plane X (F7-HX, HX-F1_), F1-F1_, PT-CU, PL-F7, diff laterals singly. Keep: rule classes, plates, engine, LNK, RK-RK_, M8-EB, M8_-EA, topX BT-BX / BX-PU_ (front damper node BX), PL-PU, PU-RK, RK-F8, rear cage CU-PM, CL-PB, PB-PM, PM-PT, and bhDiag (T 3.17.7; report it separately as 'if AIP tested'). Then enumerate all topologies (about 1024 x 1 s, in chunks under 10 min) for the true mass-vs-points front.
4. Best combination (hoop tube + small size + removals + oneRung); clearances with ko.ie(19).P = G.PG on every proposed candidate; save sized model, o, K in mass_results.mat.
5. Cite a purchasable-size source for any proposed tube (web search), write mass_study.md, final report.
