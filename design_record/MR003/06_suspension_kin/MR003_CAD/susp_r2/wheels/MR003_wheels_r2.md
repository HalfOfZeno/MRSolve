# MR003 wheels r2 — Hoosier 20.0×7.5-13 (43167) on Keizer 13×8, swept clearances (22 Nov 2026)

Car frame: X rearward from the front axle, Y left, Z up, mm. Tags: [S] sourced, [C] computed, [A] assumed. FS Rules 2027 v1.0.

## Model
- Tyre [S Hoosier bulletin 13 Aug 2025, 43167 on a 13×8 measured rim]: OD 20.6 in = 523.2, tread 8.0 in = 203.2, section 9.4 in = 238.8.
- Profile [C/A]: crown radius 784 mm (6.6 mm drop at the tread edge [A]); max section width at r 213.4 (bead + 50 % of the sidewall height [A]); bead hugs a J flange (height 17.5, thickness 6.5 [A]); loaded flat at Z 0 (loaded radius 255.832 [S skeleton] → 5.8 mm deflection).
- Rim visual [A]: 8.0 in bead-to-bead, barrel inner radius 159 (uprights r1 design-space basis: brake clearance r 154 = 5 mm inside the shell), closed centre disc ±6 mm on the wheel centre plane (offset-agnostic), 4×100 PCD, Ø57.1 bore.
- Wheel centres [S r6.3e]: FL (0, 625, 255.832), RL (1550, 605, 255.832); right = mirror.
- Tyre faces |Y| [C, from the solid]: front outer 744.6 / inner 505.4; rear outer 724.6 / inner 485.4 (spec 744.4 / 505.6, 724.4 / 485.6; 0.2 mm = spline + bbox tolerance).
- Files: MR003_wheels_r2.step (car frame) + MR003_wheels_r2_rh.step (mirror XZ); 8 solids, all valid.

## Swept clearance (left corners; worst over the sweep) [C]
Front: rack −33.84…+33.84 mm (9 steps) × wheel travel −25…+32.7 (331 poses); kinematics: wishbones about their inboard axes, upright from LBJ/UBJ/TRO spheres, TRI on the r6.3e steering issue hardpoint + rack shift.
Rear: travel −25…+32.7 (47 poses), RR5 pushrod, toe link modelled as Ø15.875 tube + Ø28 rod-end housing [A, no STEP].

| corner | part | to rim | to tyre | worst pose |
|---|---|---|---|---|
| front | tie rod (steering r1c tube + rod ends) | **1.1** | 8.7 | rack −33.84 (outside wheel, 23.8°), full droop −23.5 |
| front | pushrod F05C | 6.6 | 15.4 | same |
| front | upper wishbone r1 | 17.1 | 25.4 | same |
| front | lower wishbone r1 | 27.2 | 36.1 | rack −33.84, bump +32.6 |
| front | pushrod mount on the lower wishbone | 37.1 | 43.1 | same |
| rear | upper wishbone | 20.6 | 26.6 | bump +32 |
| rear | lower wishbone | 41.2 | 54.5 | bump +32 |
| rear | toe link [A geometry] | 55.6 | 69.7 | bump +32 |
| rear | pushrod RR5 | 75.9 | 89.6 | droop −25 |

Front tie rod to rim vs rack (worst over travel): 0 → 13.7; −16.9 → 9.1; −25.4 → 5.2; −33.84 → 1.1 (droop) / 4.5 (bump). The contact is the tie-rod tube passing the inboard rim lip (a −109, r 157 at the lip plane |Y| ≈ 475). The inside-wheel direction (+33.84) stays 13.6.
**Finding (action for the lead):** below a 3–5 mm working margin over the last ≈ 8 mm of rack on the outside wheel. Options: rack stop at ±30 mm (≈ 3.0 mm, outside-wheel lock −2.7°), or move TRO ≈ 5 mm inboard / lower on the upright (uprights r2 item; re-runs the steering issue bump steer), or a rim with a larger inboard-lip radius (measure the Keizer barrel: 159 is assumed from the design-space basis).

## Front wing / T 2.1.3 [C]
- T 2.1.3 fore line (steering straight ahead) X = −261.6 − 75 = −336.6. FW r4 aft-most X outboard of the inboard wheel plane (|Y| 505.4) = −344.0 → **7.4 mm inside the rule** ✓.
- Tyre to FW r4 physical gap (mesh, up to 3 mm optimistic): straight 85.9–89.4; full lock outside-front swing 39.8 (bump +32.7) – 46.9; nearest FW point is the flap trailing edge at X −344.6, Z 300 (not the endplate).

Scripts: wheels.py, clr_wheels.py; sweep tables clr_front_sweep.csv, clr_rear_sweep.csv; summary clr_wheels.json; fw_clr.txt.
