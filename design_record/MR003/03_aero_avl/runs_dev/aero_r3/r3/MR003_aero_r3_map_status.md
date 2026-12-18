# MR003 aero map r3 (21 Nov 2026) - status

Map family for the r3 wing CAD (aero CAD r3.1). Same file formats as rev B: the index CSV has the same columns, and each map CSV holds hF_mm, hR_mm, ClA, CdA, CoP, ClA_F, ClA_R and z_drag_m on the rev B hF x hR grid. File names use `r3` in place of `revB`.
**LOW FIDELITY**: nonlinear strip VLM on 2-D viscous polars with Trefftz induced drag. Undertray and body are the rev B constants. Endplate corner radii, separation and tyre wake are not modelled. CoP = front-axle share of downforce, as rev B.

## What changed against rev B
- **FW flap on the CAD pivot** (camber at 12 % flap chord, X -514.21, Z 163.20 at hFW0 90; the main is fixed). L = **20 deg** (was 16, team decision 21 Nov), M = 24 deg, H = 32 deg.
  - New 2-D polars (`r3map/fw_pol_r3.json`, ncrit 9, V 15) for L and H. These settings reproduce the rev B M polar exactly.
  - Pivot slot gaps: 10.9 / 9.9 / 7.9 mm.
- **FW endplates:** X -839 to -344, Z 89-335, plus a 30 mm footplate (X -829 to -344, Z 89-95.5). The ground law was re-solved on this geometry.
- **RW endplates:** X 1470.9-2048, Z 710-1090, span 1.384. The flap-2 pivot reproduces the rev B M (46) / H (54) sections to about 1 mm, so the rev B 2-D polars are kept.
- **FW L row at theta +2.6 deg** did not converge (stall of the 20 deg polar, err 6e-2) and was dropped, as in rev B (`familyB.ERR_OK`). The map holds it at the +1.3 deg row.

## Static (hF 35, hR 45) against rev B

| map | r3 ClA | r3 CdA | r3 CoP | rev B ClA | rev B CdA | rev B CoP |
|---|---|---|---|---|---|---|
| front_FW90_FHRN | 2.1025 | 1.2509 | 1.3226 |  2.0144 | 1.2258 | 1.3103 |
| front_FW90_FLRN | 1.7620 | 0.9235 | 1.3520 |  1.4112 | 0.8294 | 1.3643 |
| front_FW90_FMRN | 1.8899 | 1.0331 | 1.3400 |  1.8527 | 1.0412 | 1.3386 |
| full_FW90_FHRH | 6.0814 | 1.8749 | 0.5042 |  5.9860 | 1.8578 | 0.4876 |
| full_FW90_FHRM | 6.2302 | 1.9264 | 0.4827 |  6.1294 | 1.9082 | 0.4668 |
| full_FW90_FLRH | 5.7409 | 1.5475 | 0.4647 |  5.3827 | 1.4614 | 0.4095 |
| full_FW90_FLRM | 5.8897 | 1.5990 | 0.4430 |  5.5261 | 1.5118 | 0.3886 |
| full_FW90_FMRH | 5.8687 | 1.6570 | 0.4802 |  5.8242 | 1.6733 | 0.4737 |
| full_FW90_FMRM | 6.0176 | 1.7085 | 0.4585 |  5.9676 | 1.7236 | 0.4528 |
| wings_FW90_FHRH | 4.1814 | 1.7149 | 0.5305 |  4.0860 | 1.6978 | 0.5068 |
| wings_FW90_FHRM | 4.3302 | 1.7664 | 0.4987 |  4.2294 | 1.7482 | 0.4761 |
| wings_FW90_FLRH | 3.8409 | 1.3875 | 0.4738 |  3.4827 | 1.3014 | 0.3895 |
| wings_FW90_FLRM | 3.9897 | 1.4390 | 0.4414 |  3.6261 | 1.3518 | 0.3583 |
| wings_FW90_FMRH | 3.9687 | 1.4970 | 0.4964 |  3.9242 | 1.5133 | 0.4871 |
| wings_FW90_FMRM | 4.1176 | 1.5485 | 0.4642 |  4.0676 | 1.5636 | 0.4558 |

- r3 `parts` (FW L/M/H rows and ground law, RW M/H rows) are in `r3_summary.json` in the a2Map `PP` struct layout used by `score_revB_job.m`.
- Scripts: `aero2/r3map/fw_pol_r3.py`, `r3_rows.py`, `make_family_r3.py` (+ `aero2/tc`).
