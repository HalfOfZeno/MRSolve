# MR003 aero wings r3 - changes vs requirements (21 Nov 2026)

Car frame X rearward, Y left, Z up, mm. Details and evidence: `MR003_aero_wings_r3_validation.md`.

| # | requirement (r3 brief) | status | what is in the CAD |
|---|---|---|---|
| 1 | Endplates aero-driven, chosen by the endplate study, keep flow attached, favour front load | DONE | Front `EP_FW_*`: X -839 to -344, Z 89-335, R40 LE corners, R8 TE corners, plus a 30 mm footplate (+2.8-3.0 % FW ground downforce at the same drag). Rear `EP_RW_*`: X 1470.9-2048, Z 710-1090, R40 / R10 corners. The study ranked "fill the legal box + LE radius + footplate" top. Shaped (r2) outlines, TE kick and louvres showed no modelled gain, so the plates stay close to rectangles in outline. Car (low order): ClA +0.90 %, CdA -0.63 %, CoP +0.0056 forward (MRSolve e097 front-share CoP 0.326, forward = gain): **+1.20 points aero**, +0.95 to +1.01 including mass. |
| 2 | T 8.2.2 adjusters (flap angle adjust holes / slots) | DONE | 6061 hard point flush inside each endplate. D6.4 pivot hole plus a D6.4 arc slot: FW flap 20-32 deg (base 24), RW flap-2 42-54 deg (base 46). Flap tip and inner tip-plate inserts D10 / D6 x 12 mm. Nothing protrudes past the endplate faces. |
| 3 | T 2.4.1 edge bead / minimum edge radius on exposed edges | DONE | Forward-facing endplate and tip-plate edges: bonded bead R3.25. Footplate: R3.2 all round. Other plate edges: R1.4. Element LEs R >= 3.3. Element TEs 3 / 2 mm with a full round (R1.5 / R1.0). Bolt heads not modelled. |
| 4 | Front-wing mounting hole pattern L | DONE (F1 pattern) / hole L = 20 deg by decision | F1 r1 wing-bolt pattern: 2 x M5 per side at X -722 / -628, \|Y\| 186-196, tapped in the 6061 hard blocks `FW_main_hardblock_L1/L2/R1/R2`. Both sides are in the CAD. Rev B flap hole L (16 deg) is NOT provided: **team decision 21 Nov, 20 deg is the lowest front flap setting and the front wing does not move.** Reason: with the fixed main and the pivot, 16 deg puts the flap round TE at X -334.2, 2.3 mm into the T 2.1.3 keep-out (X <= -336.5). Moving the pivot does not help either (slot gap 9.9 -> 16-32 mm, `pivot_scan.py`). The FW-L map rows are re-queued at 20 deg. |
| 5 | Mount pads matched to frame tabs F1 r1 / S1 r1 with bolt holes | DONE | Front: 4 hard blocks matching the measured F1 r1 arm footprints, M5 holes, arm volume subtracted. Rear: S1 r1 hard-block pocket, pylon foot and M6 foot bolts subtracted from `RW_main` and its flange. Mount interference listed in the validation md. Open: the F1 rear wing bolt is 40 mm long and passes 5.5 mm through the suction surface; shorten to <= 25 mm. |
| 6 | Real aerofoil sections (as r2) | DONE | rev B solver sections (MR40 family). CAD within 0.034 mm of the intended profile. Solver nodes within 0.012 mm on the pressure side; max 2.41 mm only at the solver 3 / 2 mm suction-side TE. Hardpoints CSV within 0.083 mm. |
| 7 | `_rh` copies with Y_sw = -Y_car (`.mirror("XZ")`) | DONE | `MR003_aero_wings_r3_rh.step`: 46 bodies `*_rh`, all valid. Box mirror error 0.0000 mm in X / Z and 6e-11 mm in Y; names match the LH file. |
| 8 | Interference | DONE (r3.1) | Exact boolean on every box-overlapping pair: 0 mm3 between all bodies, including bead-footplate (exact) and tip plate-main. r3.1 source fixes in `build_r3.py`: tip plate trimmed against the main solid (was 12.8 mm3); front bead box-trimmed over the footplate root (was <= 230 mm3); footplate root cut with the endplate (was 0.68 mm3). Rebuilt and re-validated: 96 pairs, max 0.000 mm3. |
| 9 | Rules margins | DONE | T 8.2.3 front X 115.0 mm; T 8.2.1 front Z 13.4 mm; T 2.2.1 57.4 mm; T 2.1.3 keep-out 7.4 mm; front width 1.4 mm; T 8.2.3 rear X 7.6 mm; T 8.2.1 rear Z 8.9 mm; T 8.2.2 rear low Z 8.4 mm; T 8.2.2 c rear width 3.5 mm. |

## Changes r2 -> r3
- Endplate outlines replaced by the study winners. The front footplate is new.
- Rear endplates moved 3 mm inboard (span 1384) for T 8.2.2 c.
- Adjusters are now flush 6061 hard points (previously proud).
- Edge beads and full-round edges added (T 2.4.1).
- TE restored to the solver 3 / 2 mm with a full-round TE.
- Front flap inner tip plate re-placed: 0.3 mm bond gap; r3.1 exact trim against the main.
- r3.1: front edge bead trimmed at the footplate root.
- Aero map r3 re-solved (FW L 20 / M 24 / H 32 on the pivot, r3 endplates + footplate): `aero_map_MR003_r3.zip`. Static FW90 M/M ClA +0.84 %, CdA -0.88 %, CoP +0.0057 against rev B.
- F1 r1 hard blocks and S1 r1 pockets added.
- Aero map: see the validation md, section 8.
