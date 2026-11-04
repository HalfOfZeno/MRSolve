# MR005-F — Release 1: stations and primary structure

Released 4 Nov 2026, ~22:20 Dubai. FS 2027 rules only (`Rules/FS_Rules_2027_v1.0.txt`).

## What is frozen
- **Stations** from MR005 design A (`reports/MR005/MR005_layout.mat`): wheelbase 1595.3 mm, FH X 361.4, MH base X 1264.7 at 8.0° lean, rear post X 1754.8, bulkhead X −427.3, diff X 1726.3.
- **Primary structure centrelines**: bulkhead, Front Hoop, Main Hoop, FBHS (upper/lower/diagonal), FH braces, SIS (upper/lower/diagonal), MH braces, shoulder-harness bar and its struts, MH base lateral.
- **Driver, Percy, pedal box, engine and diff positions**, keep-out envelopes.
- **Primary tube OD = 30 mm.** Notching and node geometry can be drawn now. Walls (1.5 / 2.0) are final in R2.

## Why the stations are safe to freeze
Station moves in the MR005 search were worth ≤ 2.7 FS points, about 2σ of the scorer's noise. The sprint moves stations only on a > 2σ win in its closing pass, so R1 changes only if the new frame shifts mass or stiffness enough to beat that bar.

## What is NOT in R1 (comes in R2)
- Suspension, steering and actuation hardpoints (front corner is being re-solved with hard kinematic bands).
- Pickup posts, laterals, mount braces, engine-mount tubes (pickup-first: each pickup becomes a node with its own tubes).
- The rear box (`rear post`, rails, diagonal, base/top laterals, `floor lateral 2`): FS T 3.11.5 only needs a side-view triangulated path from the brace foot to the two SIS nodes on the Main Hoop, so these may change. Marked PROVISIONAL.
- Final tube walls, gussets, tabs.

## Files
| File | Contents |
| --- | --- |
| `MR005F_R1_stations.txt` | 109 `"NAME" = value` rows (mm): stations, hoops, SIS/USIS, FUP, pedal box, driver, steering wheel, head restraint, engine, diff, sprocket, wheel centres, envelopes |
| `MR005F_R1_primary_members.csv` | Each primary member: governing FS clause, T 3.2.1 class, design-A OD/wall, class minima, frozen/provisional |
| `MR005F_R1_frame_rules.csv` | 55 FS 2027 rule rows on these stations, 0 failing |
| `MR005F_R1_envelopes.csv` | Oversized keep-outs for parts not yet designed |

## CAD notes
- Draw one side and mirror; hoops and bulkhead from the station rows.
- Tightest rule margins to watch while modelling: Percy hip-to-pedal (925 vs 915 mm), helmet-to-HR pad (T 5.7.2), USIS band (T 3.15.1).
- The SES file in the project is the FSAE 2026 v1.3 template; confirm the FS 2027 submission template before filling it.
