# MR002F CAD package
Generated 05 Nov 2026 14:48 by tests/dev/dev_mr002f_readme.m from the build / export outputs in this folder.

## Pick
- Front corner: `solve_front_car_r90_kw.mat` (rear wishbone legs cranked 12 mm)
- Rear corner: `solve_rear_car_r91_kw.mat`
- FS points, corner pair (QSS + FS 2027, trim-solve MMM): **365.47**; with the rule-minimum frame mass: pending (frame-mass re-score running). MR002E on the same scorer: 367.77 (fronts with the MR002E rear: r21 367.41, r43 367.64 - the anti-roll-bar search's own spread is about +-2 pts).
- Car mass 316.5 kg, front fraction 0.386

## Kinematics (solver metrics, left corners)
| Metric | Front | Rear |
|---|---|---|
| roll camber (deg/deg) | 0.571 | 0.583 |
| RC height (mm) | 52.018 | 47.987 |
| RC migration RMS (mm) | 24.524 | 26.076 |
| bump steer (deg RMS, +-25 mm) | 0.033 | 0.002 |
| anti (%) | 19.000 | 17.885 |
| KPI (deg) | 8.145 | 6.133 |
| scrub radius (mm) | 34.841 | -1.000 |
| caster (deg) | 3.000 | 2.292 |
| trail (mm) | 10.977 | -45.986 |
| heave camber (deg) | 0.999 | 1.000 |
| tyre clearance (mm) | 5.000 | 10.694 |

## Steering
- Ackermann 36.8 % (team floor 30 %), inner lock 25.0 deg, outer lock 21.8 deg (hairpin need 21.8 deg)
- Tie rod inner (rack end) [-283.2 224.9 297.8] mm, outer [58 472.9 381] mm
- Rack above the master cylinders, box [-405.7 125 297.8; -283.2 230 436.6] mm (FS T 3.20.1 bulkhead at X -444.6).
- Limiter found 5 Nov: inner-tyre clearance at lock against the rear wishbone legs (FURAI / FLRAI on the Front Hoop).

## Springs, rockers
- Springs [250 250] lb/in (team: 250 lb/in DBB 2.25 on the TTX25 MkII until measured), motion ratios [0.908 0.988], wheel rates [36.1 42.8] N/mm (MR002E tuned setup [35.6 42.1])
- Stiffness tuning without spare springs: damper-mount hole set on each rocker (wheel rate ~ MR^2: +-5 % MR = +-10 % rate), blade / multi-hole anti-roll bars; preload collar = ride height only.

## Cranked front rear wishbone legs
- Both front REAR legs (upper and lower, to FURAI / FLRAI) cranked 12 mm away from the tyre where they pass the inner wheel at full lock. Kinematics are set by the leg end points only (unchanged); the crank buys the inner-tyre clearance that Ackermann >= 30 % needs (straight legs: 6.6 % max on these arms).
- Peak axial leg force (load cases): lower 4707 N, upper 1820 N -> crank moment 56 / 22 N m.
- 3/4 x 0.049 in 4130 (Z 291 mm^3): lower 262 MPa, upper 101 MPa combined -> SF 1.7 / 4.3 on 435 MPa (normalised 4130).
- Spec: upper rear leg 3/4 x 0.049; LOWER rear leg 3/4 x 0.065 (Z 362 mm^3: 208 MPa, SF 2.1). Mandrel-bend the crank (no mitre weld at the peak moment); FEA the beam-column in compression.

## Frame
- Rule-minimum frame 32.41 kg in 3 sizes (FS T 3.2.1 / FSAE F.3.4.1: A 1.0x0.095, B 1.0x0.065, C 1.0x0.049), AISI 1020 density
- FS rules checked 54, failed 0; torsion 917 N m/deg (beam FE, information only - FEA after CAD)
- Station moves made by the rule pass:
  - bulkhead X -300.0 -> -444.6 (FS T 3.20.1: team pedal box + 25 mm)
  - Main Hoop bend / brace +2 mm (helmet, FS T 4.3.1.a)
  - steering wheel +1 mm rearward (rim vs FH)
  - bulkhead bottom -1 mm (heel vs lower FBHS)

| SKU | members | length (mm) | mass (kg) |
|---|---|---|---|
| 1.000x0.049 | 41 | 19599 | 14.57 |
| 1.000x0.065 | 18 | 11513 | 11.16 |
| 1.000x0.095 | 3 | 4869 | 6.68 |

## Pickup tabs (hole centre to tube surface, window 17.1-23 mm)
| Pickup | tab (mm) | in window |
|---|---|---|
| FLFAI | 22.8 | yes |
| FUFAI | 19.6 | yes |
| FLRAI | 17.1 | yes |
| FURAI | 20.1 | yes |
| RLFAI | 17.1 | yes |
| RUFAI | 22.7 | yes |
| RLRAI | 17.1 | yes |
| RURAI | 23.0 | yes |
| RTLI | 20.0 | yes |
| FBCP | 20.0 | yes |
| FDCP | 20.0 | yes |
| TRI | 20.0 | yes |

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
- Frame 32.4 kg vs the team's 26-27 kg: thinner non-structural members, drop optional floor X-brace / laterals / FH A-frame where the rules allow.
- Front scrub radius 34.8 mm is large (the solver band ends at its tolerance): check steering effort and kickback in the upright CAD.
- Torsion / gusset / fatigue FEA on the CAD (beam-FE K above is information only).
