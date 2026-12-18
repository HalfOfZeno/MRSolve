# MR003A_SUS_007_TROMove — steering r1d (22 Nov 2026)

**Status:** ISSUED (lead accepted option a, 22 Nov). Supersedes MR003A_SUS_006_RackStop30.
**Change:** TRO moved on the upright (steering arm 83.1 → 65.3 mm); rack position unchanged (r1c); positive rack stops at ±27.0 mm; rack-end rod end changed to a high-misalignment type.
**Conventions:** car frame X rearward, Y left, Z up, mm; `_rh` = SolidWorks copy (Y_sw = −Y). [S] sourced, [C] computed, [A] assumed. FS Rules 2027 v1.0.

## Hardpoints (left; right = mirror)
| Point | r1c | r1d |
|---|---|---|
| TRI | (−122.720, 144.750, 309.141) | unchanged |
| TRO | (−104.819, 554.834, 340.328) | **(−86.819, 553.334, 345.328)** = r1c + (18.0, −1.5, 5.0) |
| Rack travel | ±33.84 (design) | **±27.0 positive stops** |

## Before / after [C, corner kinematics: wishbones about their inboard axes, upright on LBJ/UBJ/TRO; same model reproduces r1c: Ack 10.25 %, toe@+30 0.745°, outer 23.36°]
| Quantity | r1c (±33.84) | r1d (±27.0) | Target |
|---|---|---|---|
| T 2.6.4 tie rod (tube + rod ends) to rim, any rack × travel −25…+32.7 | 1.1–1.3 mm | **10.3 mm** | ≥ 5.0 ✓ |
| T 2.6.4 pushrod (F05C) to rim | 6.6 mm | **6.2 mm** | ≥ 5.0 ✓ |
| T 2.6.4 upright TRO clevis ears (r1 frozen ears moved to TRO) | r 156.2, 3.1 mm | r 146.2, **13.1 mm** | ≥ 5.0 ✓ |
| Outer / inner wheel at full rack (ride) | 23.36 / 24.40° | **23.65 / 24.60°** | outer ≥ 23.45° (D 1.1.10) |
| Ackermann at full rack | 10.3 % | **9.1 %** | ≈ 10 % |
| Turning radius, FW r4 endplate corner (zero slip, outside-wheel centre) | 4.51 m (dia 9.03) | **4.47 m (dia 8.94)** | ≤ 4.50 m ✓ (28 mm margin) |
| Turning radius, outside tyre outer edge | 4.10 m | 4.06 m | — |
| Bump steer RMS, heave ±30 (this model; MRSolve 0.321 for r1c) | 0.352° | **0.352°** | ≤ r1c ✓ |
| Toe at +30 mm | 0.745° | 0.781° | — |
| Tie-rod elevation, max over every pose (this model; MRSolve 10.0° for r1c) | 9.6° | **≈ 10.1° (≈ 10.5° MRSolve basis)** | NARRco T15 end 10° → rod end changed |
| Steering arm (TRO ⟂ kingpin) | 83.1 mm | **65.3 mm** | — |
| Rack → wheel (centre) | 0.687 °/mm | **0.869 °/mm** | — |
| Handwheel at lock (101.65 mm/rev [S NARRco]) | ±119.8° | **±95.6°** | — |
| Overall ratio (handwheel / mean road wheel at lock) | ≈ 5.0 : 1 | **≈ 3.96 : 1** | — |
| Tie rod c–c | 411.66 mm | 411.75 mm | — |
| Tie rod to upper wishbone (swept) | 8.0 mm | **6.2 mm** (recorded) | — |
| Tie rod to tyre / upper wishbone to rim | 8.7 / 17.1 | 18.4 / 16.8 | — |

## Hardware
- **Rack-end (inner) rod end:** Timken/Aurora **HXAM-5T** (RH) / HXAB-5T (LH), high-misalignment series. Bore 5/16 in, thread 7/16-20 UNJF-3A, head OD 1.150 in, head 0.355 in, ball width 0.813 in, **maximum misalignment 22°**, static radial rating 11,781 lb [S Pegasus 3064 / Timken HXAM sheets]. Margin over the ≈ 10.5° requirement ≈ 11°. Fit high-misalignment spacers both sides; **check the NARRco clevis bore (5/16 in pin vs M8) and gap for the 0.813 in ball before ordering** [A].
- **Outer rod end:** AM-M8T as r1c, in the upright r2 clevis (moved).
- **Rack stops:** positive steel stops at ±27.0 mm (collars on the rack bars inside the boots or housing-end spacers) [A: to be detailed on NARRco's drawing]; T 2.8.3.
- Tie-rod force rises with the shorter arm by about 83.1 / 65.3 = 1.27 for the same steering torque. The r1 design TRO load of 1283 N becomes about 1630 N. Euler buckling 14.1 kN (r1 tube), so SF ≈ 8.6 ✓. Steering effort at the wheel rises by about 27 % per degree, but handwheel travel is 20 % shorter.

## Files
`MR003_steering_r1d.step` / `_rh.step` (70 bodies: r1c column/mount unchanged, tie rods rebuilt on the r1d TRO, HXAM-5T inner ends); `MR003_steering_r1d_hardpoints.csv` / `_rh.csv`; `MR003_steering_r1d_swept_clearance_front.csv` (410 poses: rack −27…+27 × travel −25…+32.7, tyre and rim vs tie rod, pushrod, pushrod mount, wishbones) + summary json; search record `tro_search/` (tromodel.py, grids, tro_compare.json).
