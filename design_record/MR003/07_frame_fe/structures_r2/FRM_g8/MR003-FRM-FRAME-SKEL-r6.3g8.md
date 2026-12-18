# MR003-FRM-FRAME-SKEL-r6.3g8: rear rocker r03b ears, F1 r3 stations, ear tabs, FE
22 Nov 2026. Car frame: X rearward, Y left, Z up, ground 0, mm. **Weld basis 305 assumed; T 3.2.4 180 MPa open.**

## 1 Skeleton r6.3g8 = r6.3g7 + rocker r03b diff + audit item (r6.3g7 not overwritten)
**Rocker r03b diff:**
- RBE1 → (1761.8869, ±303.8131, 294.7575) and RBE2 → (1725.1805, ±291.7908, 315.9945), −21.0 mm along the pivot axis.
- New point RBBM (1743.5337, ±297.8019, 305.3760), the bearing-span mid-point.
- TAB RBCP LOAD_N 9215 → **4513 N per ear**.
- RBCP keeps its coordinates; its note now says it is no longer the bearing mid-point.

**PB-PM upsized:** **31.75 × 1.245 → 31.75 × 2.108** L/R (same OD, fit-up unchanged; +0.10 kg/side). This is needed for the ear-1 host (section 3). The FE flags it as "unmatched" against e062 because the wall changed; that is intentional.

**Audit item (F1 r3 stations):**
- FWA_L/R X −569 → **−576.0**; FWS_L/R X −551.5 → **−516.0** (60 mm spacing).
- Z 145.75 = 151.75 − 6 (bulkhead −6), Y ±191.1.
- **Single owner of the F1 tab: this tab pack**, one per side (verified in the STEP). FWMNT r03 must drop its copy of the tab.

New and changed rows: `MR003-FRM-FRAME-SKEL-r6.3g8_rows_new.csv`.

## 2 Tab pack MR003-TAB-TABS-CAD-r6.3g8 (car + _SW): 79 solids, 3.54 kg
**Removed:** the r6.3f/g7 RR5 ear 1 + saddle block, ear 2 bridge plate, bridge web and the 2.0 mm PB-PM doubler (L/R).

**New, at the r03b ear points** (plates outboard of the ear points; the hub-side faces sit at the ear points):
- **Ear 1:**
  - 6 mm 4130 plate in the ear plane; lug R18, M12 hole Ø12.2.
  - **Weld foot 50 mm** on PB-PM (convex hull of the lug and the foot, cut by the tube); no saddle block.
  - Lug centre 53.1 mm above the PB-PM surface (the shift moved it +16.6 mm away from the tube).
- **Ear 2:** 5 mm 4130 bridge plate at PM landing on PB-PM, CU-PM and PM-DHa/DHb (replaces the plate + web).
- **PB-PM doubler: 3.0 mm 4130 full wrap, 130 mm**, centred on the ear-1 crossing, notched round the other tubes.

**Clearance to the rocker r03b ARMS** (hub r ≤ 24 excluded: the hub faces the ears across the 1.0 mm washers by design, 3.5 mm):

| | Clearance (swept −25…+32.7 mm, 24 poses, MR 1.016, damper lever 83.2 mm) | Status |
|---|---|---|
| Ear 1 | 29.9 / 33.1 mm | OK |
| Ear 2 R | 5.2 mm after 3 local outline trims | OK |
| **Ear 2 L** | **3.4 mm**, constant over travel, so it is ring-like (the arm root next to the hub at r ≈ 24–26) | **OPEN** |

Ear 2 L fix options: a 2 mm relief on the rocker hub end on the ear-2 side (rocker owner; the same area as the ARB-link relief already open), or a 2 mm spot-face on the plate. An outline trim cannot fix it without cutting off the lug.

## 3 Ear tab check at the new per-ear load
- **Load:** F = 4.8 kN per ear (FE basis; the rocker model gives 4513 N).
- **Method:** scaled from the r6.3f tabCheck results (EN 1993-1-8 lug, fillet, tube wall). Scaling laws [A]:
  - bearing / tear-out / net ∝ F/t;
  - weld ∝ F·h/L²;
  - root ∝ F·h/(t·L²);
  - host ∝ F·h/(L·t0), consistent with tabCheck's doubler rows (U·t0 constant).
  - Script: `earcheck_g8.py`.

| Ear | bolt | bearing | tear-out | net | weld | root | host | max | weld on 180 |
|---|---|---|---|---|---|---|---|---|---|
| **Ear 1** (t6, foot 50, PB-PM 2.108 + 3.0 doubler, t0 5.108) | 0.09 | 0.14 | 0.33 | 0.16 | **0.95** | 0.82 | **0.92** | **0.95** | 1.61 |
| Ear 1, same but PB-PM 1.245 + 3.0 | | | | | 0.95 | 0.82 | **1.11** ✗ | | |
| **Ear 2 bridge** (t5, PB-PM 2.108 + 3.0) | 0.09 | 0.17 | 0.40 | 0.19 | 0.23 | 0.21 | 0.28 | **0.40** | 0.39 |

Result: **≤ 1.0 on the 305 basis**, but only with the PB-PM wall upsize. Re-run the real tabCheck on these plates when the suite is available (OPEN: the scaling is an approximation; weld 0.95 leaves little margin).

## 4 FE on r6.3g8 (node loads changed)
- **What changed:** the rocker force now enters through the re-centred bearings, i.e. at RBBM rather than RBCP. That changes the PM node moment by 21 mm × F. PB-PM is also stiffer.
- **Load model:** RR5 / r1d per case as in section 5 of r6.3g7, with the RBCP force applied at RBBM.

| | r6.3g7 (RR5 / r1d) | **r6.3g8** |
|---|---|---|
| K engine in / out (N·m/deg) | 922.7 / 837.1 | **925.0 / 837.4** |
| K with bolted MH braces | 871.1 / 796.4 | **873.6 / 796.8** |
| Worst U_tip (F1_R-FL1_R) | 0.9363 | **0.9407** |
| FAIL / hot node ends | 0 / 13 | **0 / 14** |
| Worst tube buckling (F1_L-F1_R) | 0.2377 | **0.2378** |

- **Members rising by > 0.05:** DHb-PM_R 0.32 → 0.42, PM_L-DHa 0.45 → 0.54, CL_R-PB_R +0.08, M8_R-EA +0.08.
- **PB-PM:** 0.45 → 0.47.
- **Node ends above 1.0 (gusset-credited, as before):** CU_L-PM_L 1.04, PM_L-DHa 1.03.

## OPEN
1. Ear 2 L arm clearance 3.4 mm (relief, see above).
2. Run the real tabCheck on the new ear plates.
3. FWMNT r03 must drop its F1 tab (owner is the tab pack).
4. Earlier items: TRI rack-clamp tabs, PU-RK doubler re-wrap, BT 24.9° weld angle, the MRSolve re-run.

## Files (`C:\MR003_CAD\MR003\02_cad\current\`, root, `structures_r2\FRM_g8\`)
- `MR003-FRM-FRAME-SKEL-r6.3g8.csv`, `MR003-FRM-FRAME-SKEL-r6.3g8_rows_new.csv`, `MR003-FRM-FRAME-SKEL-r6.3g8.md`
- `MR003-TAB-TABS-CAD-r6.3g8.step`, `MR003-TAB-TABS-CAD-r6.3g8_SW.step`
- `fe_r6p3g8.zip`, `earcheck_g8.json`, `ears_g8.json`, `pack_g8.json`, `MR003-FRM-g8-scripts.zip`
