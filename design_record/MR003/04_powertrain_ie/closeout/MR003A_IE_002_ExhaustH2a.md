# MR003A_IE_002 — Exhaust H2a STEP for the SolidWorks swap batch

22 Nov 2026. FS 2027 v1.0. Car frame: X rearward from the front axle, Y left, Z up, mm. `_rh` = SolidWorks copy (Y_sw = −Y_car). Tags [S] / [C] / [A].
**Status: ISSUED (lead adopted H2a, 22 Nov).** Supersedes `MR003A_IE_007_ExhaustH2` and `MR003A_IE_007_IntakeExhaustH2` in the assembly (the assembly still holds H1, handoff §5).

## Files (C:\MR003_CAD\closeout\ and /mnt/user-data/outputs/MR003_closeout/)
| File | Bodies | Replaces |
|---|---|---|
| `MR003A_IE_007_ExhaustH2a.step` / `_rh.step` | 12: primaries a–d, secondaries A/B, collector R2a, tail R2c, can, outlet, reflector, guard | `MR003A_IE_007_ExhaustH2` (12 bodies) |
| `MR003A_IE_007_IntakeExhaustH2a.step` / `_rh.step` | 22 (intake bodies unchanged from H2) | `MR003A_IE_007_IntakeExhaustH2` (superseded row; keep for reference only). The plenum stays `MR003A_IE_008_PlenumR1` |
| `MR003A_IE_003_MufflerStrapsTailHanger.step` / `_rh.step` | 14 (2 can straps + tail hanger) | new (see RULES_004 §3) |

## Geometry (from H2 `ie\MR003_intake_exhaust_revH2_rh.step`) [C, `ie/build_h2a_step2.py`]
- Engine-fixed bodies (headers, secondaries, collector, slip joint at (1240.9, −178.0, 227.0)) and all intake bodies: **unchanged** (centroid shift 0.00 mm).
- Frame-hung tail R2c, reflector and guard: lift dz(X) piecewise linear, C1 X 1316.2 **+0**, C2 1358.0 **+5**, C3 1770.6 **+10**, C4 1849.1 **+5** (`scripts/h2a.py`). Applied as thin translated slabs (1 mm on C1–C2 and C3–C4, 5 mm on C2–C3) and fused: deviation from the exact field ≤ 0.06 mm, surface step ≤ 0.12 mm. Exact affine shear is not possible in OCCT on the R 76.2 torus bends (NurbsConvert / GTransform fail), so slabs were used.
- Muffler can and outlet: **+5 Z** (can axis Z 458.75 → 463.75; outlet tip (1931.6, −46.5, 463.8)).
- Volumes unchanged (tail 118.8, reflector 46.8, guard 122.4 cm³ solid-modelled); mass unchanged.

## Checks (carried from MR003A_IE_001, H2a on r6.3e)
T 2.1.3 zone B min **28.9 mm** (tail C4) · CV 3.1.2 rearward **68.4** / height **110.8 mm** · hot gaps to the rear suspension ≥ **40.9 mm** over −20.5 / +31.2 · CV 2.2.3 tank r3 **78.8 mm** · frame tubes tail 26.6 / can 55.9 · guard notch 5.3 (fit 3 mm silicone edge trim).

## Swap-batch actions (SolidWorks, when approved)
1. Back up `MR003_Car.SLDASM`. 2. Replace H1 (`MR003_IE_revH1_rh`) with `MR003A_IE_007_ExhaustH2a_rh.step` + `MR003A_IE_008_PlenumR1`. 3. Add `MR003A_IE_003_MufflerStrapsTailHanger_rh.step`. 4. Remove the stock throttle bodies / boots from the engine (use `MR003A_ENG_002_CBR600RRPC37NoStockIntake`). 5. Interference check IE vs frame r6.3e part.
