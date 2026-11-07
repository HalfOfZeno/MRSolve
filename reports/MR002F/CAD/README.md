# MR002F CAD package
Generated 06 Nov 2026 01:29 by tests/dev/dev_mr002f_readme.m from the build / export outputs in this folder.

## Pick
- Front corner: `solve_front_car_r77_act75v3.mat` (rear wishbone legs straight)
- Rear corner: `solve_rear_car_r78_act65v3.mat`
- FS points, corner pair (QSS + FS 2027, trim-solve MMM): ****; with the rule-minimum frame mass: pending (frame-mass re-score running). MR002E on the same scorer: 367.77 (fronts with the MR002E rear: r21 367.41, r43 367.64 - the anti-roll-bar search's own spread is about +-2 pts).
- Car mass 317.3 kg, front fraction 0.386

## Kinematics (solver metrics, left corners)
| Metric | Front | Rear |
|---|---|---|
| roll camber (deg/deg) | 0.572 | 0.584 |
| RC height (mm) | 52.000 | 48.000 |
| RC migration RMS (mm) | 24.391 | 25.653 |
| bump steer (deg RMS, +-25 mm) | 0.048 | 0.020 |
| anti (%) | 30.480 | 14.764 |
| KPI (deg) | 8.250 | 6.196 |
| scrub radius (mm) | 41.788 | -1.000 |
| caster (deg) | 2.750 | 0.000 |
| trail (mm) | 21.000 | -60.000 |
| heave camber (deg) | 0.999 | 1.000 |
| tyre clearance (mm) | 5.000 | 10.392 |

## Steering
- Ackermann -0.0 % (team floor 30 %), inner lock 21.7 deg, outer lock 21.8 deg (hairpin need 21.8 deg)
- Tie rod inner (rack end) [-283.7 229.5 297.8] mm, outer [62.8 473.6 378.8] mm
- Rack above the master cylinders, box [-405.7 125 297.8; -283.2 230 436.6] mm (FS T 3.20.1 bulkhead at X -444.6).
- Limiter found 5 Nov: inner-tyre clearance at lock against the rear wishbone legs (FURAI / FLRAI on the Front Hoop).

## Springs, rockers
- Springs [250 250] lb/in (team: 250 lb/in DBB 2.25 on the TTX25 MkII until measured), motion ratios [0.9 0.978], wheel rates [35.5 41.9] N/mm (MR002E tuned setup [35.6 42.1])
- Stiffness tuning without spare springs: damper-mount hole set on each rocker (wheel rate ~ MR^2: +-5 % MR = +-10 % rate), blade / multi-hole anti-roll bars; preload collar = ride height only.

## Frame
- Rule-minimum frame 33.24 kg in 3 sizes (FS T 3.2.1 / FSAE F.3.4.1: A 1.0x0.095, B 1.0x0.065, C 1.0x0.049), AISI 1020 density
- FS rules checked 54, failed 0; torsion 917 N m/deg (beam FE, information only - FEA after CAD)
- Station moves made by the rule pass:
  - bulkhead X -300.0 -> -444.6 (FS T 3.20.1: team pedal box + 25 mm)
  - Main Hoop bend / brace +2 mm (helmet, FS T 4.3.1.a)
  - steering wheel +1 mm rearward (rim vs FH)
  - shoulder-harness bar / MH taper +1 mm (strap tangent, FS T 5.5.5)
  - bulkhead bottom -1 mm (heel vs lower FBHS)

| SKU | members | length (mm) | mass (kg) |
|---|---|---|---|
| 1.000x0.049 | 47 | 20710 | 15.40 |
| 1.000x0.065 | 18 | 11513 | 11.16 |
| 1.000x0.095 | 3 | 4873 | 6.68 |

## Pickup tabs (hole centre to tube surface, window 17.1-23 mm)
| Pickup | tab (mm) | in window |
|---|---|---|
| FLFAI | 17.0 | yes |
| FLRAI | 17.1 | yes |
| FUFAI | 17.2 | yes |
| FURAI | 23.0 | **no** |
| RLFAI | 17.4 | yes |
| RLRAI | 16.8 | yes |
| RUFAI | 22.9 | yes |
| RURAI | 22.6 | yes |
| FBCP | 17.5 | yes |
| RBCP | 20.7 | yes |
| RTLI | 16.8 | yes |
| FDCP | 19.7 | yes |
| RDCP | 20.1 | yes |
| TRI | NaN | yes |

## Loads (MR002F_upright_rocker_loads.csv, N)
| Member | Front | Rear |
|---|---|---|
| upper ball joint | 1748 | 2587 |
| lower ball joint | 5111 | 5805 |
| tie rod / toe link outer | 786 | 1050 |
| pushrod | 3983 | 5814 |
| damper | 2122 | 2728 |
| rocker pivot | 2017 | 3738 |
| upper front leg | 1126 | 1782 |
| upper rear leg | 1820 | 1751 |
| lower front leg | 6591 | 2944 |
| lower rear leg | 4707 | 4766 |

## Tab / mount spec
- Double-shear clevis tabs, 3 mm 4130 ears, 8.4 mm hole (M8 / 5/16 rod end bolt), 13 mm hole-to-edge, 14.1 mm ear gap (rod-end + spacers).
- Hole centre 17.1-23 mm from the host tube surface (MM-5 head R 11.1 + 6 mm weld toe, ISO 13920 class B); gusset each tab into the node.

## SolidWorks run order
1. New part. Run `cad/MR005_build_car_F.bas` and point it at `MR002F_variables.txt` (this folder): 3D sketches per rule class.
2. In the same part run `cad/MR005_weldment_F.bas`: structural members from `C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2025\weldment profiles\FSAE\Chromoloy\` (SizeA / SizeB / SizeC; SizeD only if a bent USIS is used).
3. Trim / extend at the nodes, then add the tabs from `MR002F_tabs.csv` and the gussets.
4. Suspension: `MR002F_geometry.json` / `MR002F_load_points.csv` hold every hardpoint (left corners, X rearward, Y left, Z up, mm).

## Open items
- Frame 33.2 kg vs the team's 26-27 kg: thinner non-structural members, drop optional floor X-brace / laterals / FH A-frame where the rules allow.
- Front scrub radius 41.8 mm is large (the solver band ends at its tolerance): check steering effort and kickback in the upright CAD.
- Torsion / gusset / fatigue FEA on the CAD (beam-FE K above is information only).
