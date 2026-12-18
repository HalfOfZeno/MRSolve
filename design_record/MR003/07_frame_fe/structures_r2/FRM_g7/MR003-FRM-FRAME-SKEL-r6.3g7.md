# MR003-FRM-FRAME-SKEL-r6.3g7: r6.3g6 + steering r1d + RR5, frame FE, rule checks and tab pack r6.3g7
22 Nov 2026 (CAD audit finding C21). Car frame: X rearward, Y left, Z up, ground 0, mm. Weld basis 305 assumed; T 3.2.4 180 MPa open.

## 1 Skeleton (r6.3g6 is not overwritten)
- **r6.3g7** = r6.3g6 (bulkhead −6.0, issued) + the RULES_004 ST1 steering r1d diff + the RR5 rear-actuation rows.
- **Steering diff:**
  - The diff file has 24 rows: 20 POINT REPLACE, 2 TAB, 2 ADD (PARAM RACK_STOP_MM, META r1d_steering); the brief said 23.
  - Every "old" value matched r6.3g6 within 0.01 mm.
  - TRI, TRO and rack centre match `MR003_steering_r1d_hardpoints.csv` exactly (0.000 mm).
  - Rack stubs: RS/RK move +3.2512 X / +1.0742 Z (3.42 mm), so the stubs now sit on the r1c rack, which clears C21.
  - TRO is at (−86.8191, ±553.3337, 345.3277). TRI tab load goes 1226 → 1560 N.
- **RR5** (`rearact5/issue`, lead-accepted e128):
  - RPRO, RBCP, RBCPR, RBCDA and RDCP replaced.
  - New MOUNT points RBE1 (rear ear on PB-PM: saddle block, 2.0 mm 4130 wrap doubler) and RBE2 (front ear on a 5 mm 4130 bridge plate at PM, 3 mm web to PM-DHa).
  - TAB RBCP axis set to the RR5 axis, sign kept as in r6.3e: (0.83275, ±0.27275, −0.48180).
  - TAB loads set to the RR5 maximum design values: RBCP 9215 N (was 4732; RR5 pivot load ratio 2.98), RDCP 3054 N.
- **Diff table:** `MR003-FRM-FRAME-SKEL-r6.3g7_diff.csv`, 42 rows changed.

## 2 Independent beam FE (FRM_007 code, MRSolve BCs, the 14 e062 cases)
| | r6.3e | r6.3g6 | **r6.3g7** |
|---|---|---|---|
| K engine in / out (N·m/deg) | 925.6 / 839.8 | 922.7 / 837.1 | **922.7 / 837.1** |
| K with bolted MH braces | 873.8 / 799.0 | 871.1 / 796.4 | **871.1 / 796.4** |
| Worst U_tip (F1_R-FL1_R) | 0.9591 | 0.9584 | **0.9576** |
| FAIL / hot node ends | 0 / 17 | 0 / 17 | **0 / 17** |
| Worst tube buckling (F1_L-F1_R) | 0.2385 | 0.2371 | **0.2369** |

The MRSolve reference nodes are moved to the r6.3g7 positions for the map (38 points); 136/136 members matched.

[A] The e062 load vectors are reused, so the steering-load rise (TRI 1226 → 1560 N) and the RR5 pickup loads are **not** in this FE. MRSolve st_issue (r1c rack) gave 0 FAIL, K 925.3 / 839.6, and rr5_fe gave the RR5 loads. Re-running MRSolve on r6.3g7 with both is OPEN (MATLAB not started, by the standing rule).

## 3 Rule re-check (bulkhead identical to r6.3g6; full table in FRM_008 BulkheadMinus6.md)
| Rule | r6.3g7 | Status |
|---|---|---|
| T 3.14.1 FBHS | BT-F8 15.9 below the top; F8 = USIS node; BB-PL-F1; BT-PL + PL-F8 | PASS |
| T 3.17.7 b4 | 399.95 × 350.00 | PASS |
| T 3.17.2 (AIP B, true static +10, 22.1° tolerance) | margin 3.43 / 2.22 mm | PASS (≥ 2 mm) |
| T 2.2.1 | bulkhead / IA bottom true static ≈ 166, ≈ 131 at full dive | PASS |
| T 4.2.3 feet | bulkhead lower edge 6 mm lower; the pedal face is unchanged | PASS |
| T 3.19.4 / T 3.20.2 | 111.9 kN; F1 arm 3.125 below the AIP; FW max Z 126.8 in the AIP slab; tab behind the AIP | PASS |
| Steering T 2.8.3 / T 2.6.4 | stops ±27; tie rod 10.3, pushrod 6.2, TRO ears 13.1 mm [S MR003A_SUS_007] | PASS (from SUS_007, not re-run) |
| Weld angles ≥ 30° | RK 90.2°, PU 102.9° / 105.6°, BB 88.5°; **BT-FB / BT-F8 24.9°** (pre-existing since r6.3e) | OPEN (BT only) |

## 4 Tab pack MR003-TAB-TABS-CAD-r6.3g7 (car + _SW): PROVISIONAL
- **Base:** the r6.3f pack (52 plates + 18 doublers + RR5 bridge / web / saddle; RR5 ears are already in r6.3f). The r6.3f generator script is not on the laptop or in the cloud; only `cadpack/tabs_r6p3b/tabs_r6p3b.py` exists.
- **Re-land:**
  - Solids touching a tube whose end node moved (BB/BT −6, RS/RK +3.42) are re-landed with the generator rule (foot copied by the local tube shift, then the new tube cut). Bolt holes are not moved, so wishbone tabs still bolt normal to the wishbone plane.
  - 14 solids are affected. Local shift: FLFAI on BB-PL / BT-PL ≤ 0.54 mm; FUFAI on PU-RK ≤ 0.55; FBCP E1 saddle ≤ 0.77; **PU-RK wrap doublers 0–1.48 mm** (re-wrap OPEN).
- **Added:**
  - F1 tab r3 L/R (FRM_008).
  - **4 CP r2 frame tabs:** CPTAB_FH/FL_L/R, 4 mm S355, R14 lug, Ø8.4 at the CP r2 FH (1684, 418) / FL (1693.8, 98) holes. Y 71.9–75.9 (L) / −118.0 to −114.0 (R), on the posts DLa-DHa / DLb-DHb, 40 mm root.
  - Hole-to-post distances: 21.9 / 18.9 mm (spec 22.0 / 19.0).
  - e/D = 14 / 8.4 = 1.67 (T 10.1.4 ≥ 1.5). Check values per engine_diff_mounts §6: bearing 0.77, tear-out 0.54, bending 0.45.
- **Count / mass:** 82 solids, 3.31 kg steel (7.85 g/cm³).

**OPEN (tabs):**
1. TRI rack-clamp tabs on RS (skipped in r6.3f too; needs the NARRco clamp measurement).
2. Re-wrap the PU-RK doublers (FUFAI_U) and check the FBCP E1 saddle fit on the moved PU-RK.
3. Pre-existing RR5 item: ear 1 host utilization 1.16 at 305 with the 2 mm doubler (r6.3f rr5 checks).
4. Full regeneration with the r6.3f generator once found.

## Files (`C:\MR003_CAD\MR003\02_cad\current\`, root `C:\MR003_CAD\`, `structures_r2\FRM_g7\`)
- `MR003-FRM-FRAME-SKEL-r6.3g7.csv`, `MR003-FRM-FRAME-SKEL-r6.3g7_diff.csv`
- `MR003-TAB-TABS-CAD-r6.3g7.step`, `MR003-TAB-TABS-CAD-r6.3g7_SW.step`
- `fe\` (results JSON, members CSV, figure, console); `MR003-FRM-g7-scripts.zip`; `tabs_g7.json`, `misfit.json`, `angles_g7.json`


## 5 Addendum: FE with RR5 / r1d loads (22 Nov 2026)
Weld basis 305 assumed; T 3.2.4 180 MPa open.

**Load model** (`newloads.py`; deltas on the e062 nodal loads, raw, force + arm moment about the host node, which is how MRSolve applies pickups: checked at RS_L, the moment matches to 0.1 %):
- **RR5 rocker:**
  - Pushrod force = sum of the r6.3e frame reactions RBCP + RDCP. It lies on the old pushrod line within sin 0.08.
  - It is re-pointed along the RR5 pushrod with the same vertical component [A: wheel-side statics unchanged, RPRO moved 5.6 mm].
  - The damper force comes from the moment about the RR5 pivot axis. The frame gets P + f·u_d at RBCP (host PM) and −f·u_d at RDCP (host PB).
  - Check against the RR5 issue (rr5_fe), raw: RBCP 6296 vs 6143 N, RDCP 2161 vs 2036 N (lateral peak); curb RL 7768 vs 7558 N. These are within +1 to +3 % (conservative).
  - Note: the e062 vectors were already about 6.4 kN raw at RBCP. "4732" was only the TAB LOAD_N label, not the FE load. The 9215 N RR5 design peak (6143 × 1.5) is what the FE carries now.
- **r1d steering:** TRI force × 1.273 (65.3 mm arm, same steering torque [S RULES_004]) along the new TRI→TRO line, same sign; host RS. Peak raw 815 → 1038 N; design peak 1557 N ≈ the 1560 N tab load.

**Results** (r6.3g7, MRSolve BCs, 14 cases):

| | e062 loads | RR5 / r1d loads |
|---|---|---|
| K engine in / out (N·m/deg) | 922.7 / 837.1 | 922.7 / 837.1 (loads do not enter K) |
| K with bolted MH braces | 871.1 / 796.4 | 871.1 / 796.4 |
| Worst U_tip | 0.9576 (F1_R-FL1_R) | **0.9363** (F1_R-FL1_R) |
| FAIL / hot node ends | 0 / 17 | **0 / 13** |
| Worst tube buckling | 0.2369 (F1_L-F1_R) | **0.2377** (F1_L-F1_R) |

Members whose U_tip rises by > 0.05: **PU_L-RK_L 0.191 → 0.286, PU_R-RK_R 0.204 → 0.298** (+0.095), **RK_L-RS_L / RS_R-RK_R 0.282 → 0.347** (+0.064): the rack load path, all still low. Node-end U above 1.0 is gusset-credited, as before: CL_R-CU_R 1.010 → 1.046, CL_L-CU_L 0.955 → 1.005.

### RR5 ear-1 host (and ear 1 itself): FAIL on the real ear split
- **The r6.3f tabCheck basis is not conservative for ear 1.** It used 4477 N per ear, an equal split. With the bearing span 44.1 mm and the RR5 load line 21.4 mm from the bearing mid-point (RR5 accepted deviation 18.34 mm; r6.3e geometry was 8.0 mm), ear 1 carries almost all of the pivot load.
- **Worst case:** Max lateral (lap sim peak, left turn) (R): **ear 1 = 9257 N design** (6171 raw × 1.5); ear 2 ≤ 871 N.
- **Scaled ear-1 checks** (tabCheck values × 2.07):

| Check | r6.3f value (4477 N basis) | Scaled to the real load |
|---|---|---|
| Host, 2.0 mm doubler | 1.16 | **2.40** |
| Weld | 0.95 | **1.97** |
| Root | 0.99 | **2.05** |
| Bearing / tear-out | 0.16 / 0.37 | 0.33 / 0.77 (OK) |

- **Fixes sized** (host U ∝ F / t0, from the tabCheck doubler cases, U·t0 = 3.76):

| Fix | Host U | Notes |
|---|---|---|
| 3.0 mm doubler | 1.83 | |
| PB-PM 31.75 × 2.108 (same OD, fit-up unchanged) + 2.5 mm doubler | 1.69 | weld / root still about 2 |
| Plus saddle foot 40 → 70 mm (spread about 1.5×) | ≈ 1.1 | marginal |

  No local reinforcement reaches ≤ 1.0 with margin without re-designing ear 1.
- **Recommendation (lead / RR5 owner decision):** re-centre the bearing pair on the load line. Move both ears about 18–21 mm along the pivot axis, as r6.3e did with its +24.5 mm move. The split then returns to about 50/50 (ear 1 about 4.7 kN). With the 2.0 mm doubler that gives host about 1.2; take a **3.0 mm doubler** (host about 0.9) or PB-PM 31.75 × 2.108 + 2.0 mm doubler (about 0.96). Weld / root are then about 1.00 / 1.04, so also lengthen the weld (foot 40 → 50) and re-run tabCheck.
  - This is an RR5 geometry change: rearact5 must re-solve. That is why the skeleton and tab pack are **not** changed here; RBE1/RBE2 stay as issued and are flagged.
- **Interim, if RR5 must stay:** PB-PM → 31.75 × 2.108, 3.0 mm wrap doubler, ear 1 t5 → t8, saddle foot 70, and a re-run of tabCheck at 9257 N per ear 1.
