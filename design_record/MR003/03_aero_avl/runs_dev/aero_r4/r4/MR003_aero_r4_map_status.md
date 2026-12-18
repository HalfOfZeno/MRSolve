# MR003 aero map r4 (21 Nov 2026) - status

Map family for the FRONT WING r4 CAD (`MR003_aero_cad_r4`); rear wing = r3 rows unchanged. Same file formats as rev B / r3 (index CSV columns, hF x hR map CSVs with hF_mm, hR_mm, ClA, CdA, CoP, ClA_F, ClA_R, z_drag_m). File names use `r4`.
**LOW FIDELITY**: nonlinear strip VLM on 2-D viscous free-air polars (NeuralFoil decambering), Trefftz induced drag, times a flat-plate VLM ground law with the empirical Zerihan peak (familyB.GL, HPK 0.10, K_RED 0.3, R_PK 0.75). Undertray and body are the rev B constants. No separation, tyre wake, interference or yaw.

## hFW0 convention (unchanged)
hFW0 = FW low point Z at the map reference hF 35 / hR 45 (= CAD Z). On car (d1) (maps read at hF + 10) the true static low point = hFW0 + 15.6 (low point X -831.7). **Nominal r4 = hFW0 65 = true 80.4** (T 2.1.4 lead reading: >= 75 + 5). Family: 60, 65, 70, 75, 80 (M/M), 65 / 70 / 80 for all holes. hFW0 60 is below the T 2.1.4 line (true 75.4): information only.

## r4 front wing
- 2-element MR40, 57 / 43 %: main 356.6 mm at 8 deg, flap 269.0 mm; holes on the flap pivot (camber at 12 % flap chord, X -548.3, Z 177.5; main fixed): **L 28 / M 32 / H 34 deg**.
- Centre |Y| < 223.5: main only (frame BB-PL); in CAD the centre main (|Y| <= 200) has 4 deg less incidence (twist to the outboard section over |Y| 200-228), which is what the 4-deg main-only polar of the rows models.
- Span 1460 (main full span; flap |Y| 228.25-730). Endplates |Y| 730-733, X -941 to -344, **skirt** bottom Z 49.0 -> 38.6 (outboard of the front tyre outer face 720.25, on the rh3 dynamic-clearance line + 3 mm), top = true 335. Footplate |Y| 733-743.5 on the skirt.
- Section height 250 mm (hole M) is set by T 8.2.1 (true top 335) and the 80 mm low point; streamwise extent 580 mm by T 8.2.3 (endplate LE -941 vs -955.8) and T 2.1.3 (TE -344.5 vs -336.5).

## Static on car (d1) (map read at hF 45 / hR 45, hFW0 65), FW part and full car with RW r3 M
| | FW ClA | FW CdA | FW x | x r3 FW ClA | car ClA | car CdA | CoP (this toolchain) |
|---|---|---|---|---|---|---|---|
| r3 FW at hFW0 65 | 1.979 | 0.562 | -0.575 | 1.000 | 6.085 | 1.729 | 0.4745 |
| r4 L (28) | 2.595 | 0.827 | -0.617 | 1.311 | 6.701 | 1.995 | 0.5603 |
| **r4 M (32)** | **2.690** | **0.928** | -0.601 | **1.359** | 6.797 | 2.096 | 0.5654 |
| r4 H (34) | 2.752 | 0.992 | -0.597 | 1.390 | 6.858 | 2.159 | 0.5701 |
| r4 M without skirt (`r4_parts_FW_M_noskirt.json`) | 2.578 | 0.878 | -0.599 | 1.303 | 6.684 | 2.045 | 0.5520 |
CoP here uses the map's UT constant (share 0.45): MRSolve's BA1 floor gives lower absolute CoP (r3 at h 65: 0.39 per e120); compare deltas.
Against the e120 stand-in (r3 parts x k, CdAi x k^2): stand-in FW CdA = 0.134 k + 0.428 k^2 -> at k 1.311 / 1.359 / 1.390: 0.911 / 0.972 / 1.013. r4 L / M / H: 0.827 / 0.928 / 0.992 (-0.084 / -0.044 / -0.021), with the FW centre of pressure 22-42 mm further forward (more front share per unit ClA).

## Ride-height sensitivity, FW part (front map, hFW0 65, hR 45; car d1 reads at hF + 10)
| map hF (car hF) | 45 (55) | 35 (45) | 25 (35) | 15 (25) | 5 (15) |
|---|---|---|---|---|---|
| FW low point h (mm) | 80 | 65 | 50 | 34 | 19 |
| r4 M ClA / CdA | 2.690 / 0.928 | 2.794 / 0.961 | 2.726 / 0.889 | 2.525 / 0.746 | 2.318 / 0.614 |
| r3 ClA / CdA | 1.979 / 0.562 | 2.094 / 0.600 | 2.161 / 0.604 | 2.012 / 0.504 | 1.819 / 0.398 |
The longer r4 chord moves the ground-law peak up (h/c 0.10-0.11 -> h about 60 mm): r4 peaks 15 mm below static and loses 6 % at a 30 mm drop, where r3 still gains. Under braking the front share falls (stable, but less front load at the brake limit).

## Files
`aero_map_MR003_r4_index.csv` + 51 maps; `r4_summary.json` (map summaries incl. the car (d1) static line, and the a2Map `parts` block: fw L/M/H rows + ground law, rw M/H = r3); `r4_parts_FW_M_noskirt.json` (alternative FW part); `MR003_aero_geometry_r4.csv`. Scripts: `aero_r4/` (`polar4.py`, `rotscale.py`, `r4def.py`, `fw4.py`, `cand.py`, `final_rows.py`, `make_family_r4.py`) on the `aero2/tc` toolchain.
