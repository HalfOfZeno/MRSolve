# MR003 aero wings CAD r3 - aero endplates, audit r2 fixes, F1 / S1 hard points (built 20 Nov, delivered 21 Nov 2026)

Car frame: X rearward from the front-axle centre, Y left, Z up, mm. `_rh` = mirror in XZ (Y_sw = -Y_car), names suffixed `_rh`. Scripts in `/home/claude/aero_cad_r1/`: `ep_study.py` (+ `ep_study_rear.py`, `ep_final_*.py`), `ep_score.py`, `build_r3.py`, `validate_r3.py`; resumed-session scripts in `/home/claude/aero_cad_r3/`: `ep_r3_extra.py`, `diag_kick2.py`, `validate_r3b.py` (same checks, bodies read back from the delivered STEP), `validate_r3c.py` (final run, + `bead_bound.py`), `patch_r3_tipplate.py`, `validate_r3_patch.py`, `render_r3b.py`, `ep_drawing_r3.py`, `pivot_scan.py`.
**LOW FIDELITY**: the aero numbers come from the rev B strip VLM (potential flow, 2-D viscous polars). Separation, tyre wake and vortex bleed are not modelled. Literature figures are labelled [lit].

## 1. Files (`/mnt/user-data/outputs/MR003_aero_cad_r3/`)
- `MR003_aero_wings_r3.step`: left-handed car-frame set, 46 named, coloured bodies (both sides of the car; units mm).
- `MR003_aero_wings_r3_rh.step`: the same set mirrored in XZ (Y_sw = -Y_car, cadquery `.mirror('XZ')`), body names suffixed `_rh`.
- Renders (VTK, shaded with B-rep edges): `r3_iso_package.png`, `r3_front_view.png`, `r3_side_view_left.png`, `r3_top_view.png`, `r3_front_wing_iso_front_left.png`, `r3_front_wing_iso_rear_left.png`, `r3_rear_wing_iso_front_left.png`, `r3_rear_wing_iso_rear_left.png`.
- Endplate close-ups: `r3_ep_front_outboard.png`, `r3_ep_front_footplate_closeup.png`, `r3_front_flap_tipplate_detail.png`, `r3_ep_rear_outboard.png`, `r3_ep_rear_adjuster_closeup.png`, and the 2-D side elevation `r3_endplate_outlines_drawing.png` (r3 vs rev B / r2 outlines, all flap settings, hard point, holes, rule lines).
- `MR003_aero_wings_r3_validation.md` (this file) and `MR003_aero_wings_r3_changes_vs_requirements.md`.
- In the side view the endplates hide the elements; use the 2-D drawing for the sections.

## 2. Endplate study
**Method.** `revb.py` lattice (nc 10 x ns 30 per half, front cut-flap zone polars), with the endplates as sealed vertical lifting surfaces of arbitrary outline (panel mask), plus optional footplate panels, toe-out TE kick and louvre slots.
- Front: free-air nonlinear solve as rev B `FWB`, times a linear flat-plate ground ratio on the same geometry (`mapgenB.E_flat_sealed` method) at the static height.
- Rear: in ground, as rev B.
- Each variant is a ratio to the rev B rectangle solved the same way (check: the F0 and R0 rows reproduce the rev B rows, front free ClA 0.9812 against 0.9824, rear ClA 2.2147 / CdA 0.5224 against 2.215 / 0.522). The ratio is applied to the rev B static parts (FW 1.853 / 0.541, RW 2.215 / 0.522).
- Endplate skin friction added: Cf 0.004 [A] on both faces of both plates.
- Score: the a002 suite sensitivities (+0.87 points per +1 % car ClA, -0.18 per +1 % CdA, -1.09 per +0.02 CoP) and 1.27-1.70 points per kg (the aero-mounts report).

| case | dClA part | dCdA part | car dClA % | car dCdA % | dCoP | d mass kg | points (aero) | points incl. mass |
|---|---|---|---|---|---|---|---|---|
| F0 rev B rectangle Z90-310 | +0.000 | +0.0000 | +0.00 | +0.00 | +0.0000 | +0.000 | +0.00 | +0.00 to +0.00 |
| F1 r2 outline | -0.013 | -0.0042 | -0.22 | -0.24 | -0.0020 | -0.111 | -0.04 | +0.15 to +0.10 |
| F2 rule box Z50-340 | +0.081 | +0.0020 | +1.36 | +0.12 | +0.0123 | +0.101 | +0.49 | +0.32 to +0.37 |
| F6 top to rule box Z89-340 | -0.003 | -0.0121 | -0.04 | -0.70 | -0.0002 | +0.045 | +0.10 | +0.02 to +0.04 |
| F7 F6 + footplate 30 mm outboard | +0.039 | -0.0070 | +0.65 | -0.41 | +0.0061 | +0.088 | +0.31 | +0.16 to +0.20 |
| F8 F6 + TE kick 12 deg aft of X -446 | +0.151 | +0.0774 | +2.52 | +4.49 | +0.0212 | +0.045 | +0.23 | +0.15 to +0.17 |
| F9 F6 + footplate + kick | +0.180 | +0.0620 | +3.02 | +3.60 | +0.0258 | +0.080 | +0.57 | +0.44 to +0.47 |
| Ffinal Z89-335 + footplate 30 mm | +0.041 | -0.0042 | +0.68 | -0.25 | +0.0063 | +0.086 | +0.29 | +0.15 to +0.18 |
| R0 rev B rectangle Z727-1073 | +0.000 | +0.0000 | +0.00 | +0.00 | +0.0000 | +0.000 | +0.00 | +0.00 to +0.00 |
| R1 r2 outline | -0.034 | -0.0158 | -0.57 | -0.92 | +0.0050 | -0.203 | -0.60 | -0.26 to -0.34 |
| R2 rule box Z705-1095 | +0.031 | -0.0070 | +0.52 | -0.40 | -0.0024 | +0.081 | +0.66 | +0.52 to +0.56 |
| R3 lower extension only Z705-1073 | +0.028 | -0.0041 | +0.47 | -0.24 | -0.0024 | +0.043 | +0.59 | +0.52 to +0.53 |
| R2b3 R2 with span 1384 (endplates 3 mm inboard) | +0.020 | -0.0082 | +0.33 | -0.48 | -0.0012 | +0.081 | +0.44 | +0.30 to +0.33 |
| R2f R2 fine endplate grid (louvre reference) | +0.034 | -0.0066 | +0.56 | -0.38 | -0.0027 | +0.081 | +0.70 | +0.57 to +0.60 |
| R4 R2 + 3 louvres over the flap TE | +0.034 | -0.0066 | +0.56 | -0.38 | -0.0027 | +0.075 | +0.70 | +0.58 to +0.61 |
| Rfinal Z715-1085 X1470.9-2048 span 1384 | +0.006 | -0.0050 | +0.10 | -0.29 | -0.0001 | +0.044 | +0.15 | +0.07 to +0.09 |
| Rsel Z710-1090 X1470.9-2048 span 1384 | +0.013 | -0.0066 | +0.22 | -0.38 | -0.0007 | +0.061 | +0.29 | +0.19 to +0.22 |

Notes on the table:
- F2 (endplate down to Z 50) is information only. The map's lowest front-wing point is 21.6 mm (FW90, `revB_summary.json` hFWmin), so any endplate below the wing would ground. The front endplate bottom stays at the wing low point, Z 89.
- F8 / F9 (12 deg toe-out kick): almost all of the gain comes from the linear ground ratio (+8 %). In free air the kick gives +0.2 % ClA and +1.7 % CdA, and the low-order drag rise is +4.5 % car CdA. I judge the ground gain an artefact of a toed vortex sheet next to its ground image, and the tyre-wake benefit is not modelled. It also opens a gap of up to 21 mm between the flap tip and the endplate at the TE. **Not adopted**; it needs CFD with the tyre.
- R4 louvres: three 75 x 8 mm slots above the flap-2 TE change nothing in potential flow (R4 = R2f). The literature effect (weaker tip vortex, lower induced drag, small local downforce loss) is a viscous effect, given without magnitude in the sources found. **Not adopted** (the brief: only with supporting aero data).
- R2b3 against R2: moving the rear endplates 3 mm inboard (audit F2) costs about 0.2 points; this is in the chosen design.
- Literature [lit]:
  - Flat footplate on an FS front wing (CFD): about +12 % downforce over yaw, +13.6 % at 0 deg, "minimal" drag increase ([engrXiv 3399](https://engrxiv.org/preprint/view/3399)). The low-order model gives only +2.2 % FW ClA, so the footplate value is likely under-read here. At the literature value the footplate would be worth about +3 to +3.7 points; not used in the score.
  - FST Lisboa rear wing (IST thesis 75409, [extended abstract](https://fenix.tecnico.ulisboa.pt/downloadFile/1126295043837453/75409_extended_abstract.pdf)): a deeper endplate below the wing gave the largest gain (+4.2 % lift, -5.3 % drag on the single element). An aerofoil-section endplate gave +2.0 % lift / +3.4 % drag on the full wing, so it was not taken.
  - Louvres / cut-outs ([SAE 2025-01-5012](https://saemobilus.sae.org/papers/computational-investigation-wingtip-vortices-generated-by-double-element-wing-endplates-2025-01-5012) abstract; [F1technical endplate review](https://f1technical.net/features/20279?page=2)): better efficiency and lower induced drag; no magnitudes given.
  - Katz, *Race Car Aerodynamics* (endplates raise the effective aspect ratio) and McBeath: qualitative only; not quoted for numbers.

**Resumed-session check of the kick and the footplate (21 Nov).** The kick gain above is mostly the ground ratio, so I solved each front variant directly in ground and in free air at 0 / 3 / 6 deg added incidence (`diag_kick2.py`, coarse grid, downforce per unit q, solver units):

| variant | ground 3 deg | ground 6 deg | free 3 deg | drag in ground at 3 deg |
|---|---|---|---|---|
| Fz Z89-335 | 0.2001 | 0.4168 | 0.1335 | 0.00230 |
| F11 Z89-335 kick12 | 0.1995 | 0.4222 | 0.1234 | 0.00636 |
| F10 Z89-335 kick6 | 0.1992 | 0.4184 | 0.1285 | 0.00305 |
| Fz Z89-335 + foot | 0.2057 | 0.4293 | 0.1352 | 0.00226 |
| F13 Z89-335 foot(-446) kick12 | 0.2045 | 0.4310 | 0.1256 | 0.00571 |

- In ground, the 12 deg kick gives no extra downforce (0.1995 against 0.2001 at 3 deg; +1.3 % at 6 deg) and 2.8x the drag. Its higher "ground ratio" is because it loses free-air lift, not because it gains in ground. This confirms **kick not adopted**.
- The footplate gives +2.8 % (3 deg) / +3.0 % (6 deg) ground downforce at unchanged drag. This confirms **footplate adopted**.
- Fine grid (22 x 30 endplate panels, `ep_r3_extra.json`): rectangle ClA 0.9815, kick 12 deg 0.9851, Z89-340 0.9832. The grid changes free-air ClA by at most 0.4 %, so the coarse-grid ranking holds.
- Why the r3 outlines look close to rectangles: the r2 shaped (cut-away) outlines lost points front and rear (F1 -0.04, R1 -0.60). In this model, every mm2 of sealed endplate inside the legal box and ahead of the TE adds downforce. The aero-driven result is therefore: fill the legal box; use large LE radii (R40) so the flow stays attached at the endplate LE in yaw; add a footplate at the front. Shaping beyond that (kick, louvres) showed no modelled gain.

**Chosen (r3):** front = Ffinal, rear = Rsel. Against the rev B rectangles: car ClA +0.90 %, CdA -0.63 %, CoP (front share) +0.0056, plate mass +0.147 kg, **+1.20 points aero, +0.95 to +1.01 including mass** (low order; forward CoP scored as a gain, see below).
The tip strips also gain stall margin (front tip margin 17.4 -> 27.1 deg with the footplate).

**Balance (CoP), resolved 21 Nov.** The current MRSolve (e097, item-6 r1 car) defines static CoP as the front-axle share of total downforce = 0.326. Moving it forward gains points: about +0.04 to +0.96 capped / +2.36 uncapped, with the optimum near 0.44-0.45 capped. The a002 sensitivity in the table above (-1.09 points per +0.02 CoP, evaluated at the rev B 0.453 of `ep_score.py`) is stale, and its sign is wrong for this car. The "points (aero)" column above therefore under-scores every forward-CoP case.
- r3 moves CoP +0.0056 forward: front +0.0063, rear -0.0007.
- Re-scored with the forward shift as a gain of the same magnitude (54.5 points per unit CoP): **+1.20 points aero** (the a002 sign gave +0.59). This is a linear estimate; MRSolve e097 should confirm it.
- The endplate choice does not change. Front: Ffinal is the best case without the rejected kick, and F7 (Z89-340) is within 0.01 points but leaves less Z 350 margin. Rear: Rsel keeps >= 8 mm margins. Note that with forward CoP as a gain, the extra rear area of R2 / R2b3 is worth less.

## 3. r3 endplate design
- **Front `EP_FW_L/R`** (|Y| 710-713): X -839.0 to -344.0, Z 89.0 to 335.0 (15 mm under the 350 limit). Leading corners R 40 (rounded LE, keeps the flow attached at the endplate LE), trailing corners R 8. TE flush with the flap TE.
  - Footplate `EP_FW_L/R_footplate`: 30 mm outboard of the endplate along its bottom edge, X -829 to the TE, Z 89-95.5, 6.5 mm sandwich with every edge R 3.2.
- **Rear `EP_RW_L/R`** (|Y| 692-695, 3 mm inboard of rev B): X 1470.9 to 2048.0, Z 710.0 to 1090.0 (10 mm margins to 700 / 1100). Leading corners R 40, trailing R 10. The rear edge is 1 mm behind the flap-2 round TE.
  - The 10 mm margins hold for static rear ride-height changes up to +-10 mm (T 8.2.4: any suspension setup). If the team adjusts more than that, reduce the height.
- **Construction:** plates are 3 mm sandwich with a full-round R 1.4 perimeter. Forward-facing edges carry a bonded edge bead (`*_edgebead`, R 3.25, PU / EPDM trim).
- **Flap adjusters:** 6061 hard points `EP_*_hardpoint` flush inside the sandwich, so nothing protrudes. Pivot and slot as r2: FW 20-32 deg, RW flap2 42-54 deg.
- **Front flap inner tip plate `FW_tipplate_L/R`:** |Y| 225.25-228.25 with an edge bead to 223.5, so the flap runs |Y| 228.25-710. Bond gap to the main is 0.3 mm, with zero-gap contact at the main TE round (patch 21 Nov, section 6).

## 4. Audit r2 fixes
- **F2 (T 8.2.2 c):** the adjusters are now flush hard points, and the rear endplates sit 3 mm inboard. Rear max |Y| is 696.75 (bead) against the rear tyre outer face 700.25 (audit, 190.5 nominal width): margin 3.50 mm. Use countersunk or flush bolts on the rear outer face.
- **F3 (T 2.4.1):** every edge that could be reached now has a radius:
  - endplate and tip-plate forward edges: bead R 3.25;
  - footplate: R 3.2 all round;
  - other plate edges: R 1.4 (>= 1);
  - element LEs: MR40 LE radius 2.39 % c, i.e. 6.8 / 5.2 mm (FW main / flap), 7.6 / 4.3 / 3.3 mm (RW main / flap1 / flap2), all >= 3;
  - element TEs: back to the solver's 3 / 2 mm (main / flaps) with full-round R 1.5 / 1.0. The r2 0.5 mm TE could not carry the 1 mm "other edge" radius. This also brings the TE back to what the viscous polars assumed.
  - Bolt heads are not modelled.
- **R10 (rear length):** rear endplate X 2048.2 against 2055.8 (loaded tyre radius): margin 7.6 mm (was 3.8).
- **Front hole L (rev B flap setting 16 deg):** not provided. The slot stops at 20 deg. With the fixed main and the pivot, 16 deg puts the flap round TE at X -334.2, 2.3 mm into the T 2.1.3 keep-out (r2 quoted 1.2 mm at the sharp TE). Moving the pivot aft along the camber line keeps the TE in, but the slot gap goes from 9.9 mm to 16-32 mm at 16 deg and closes at 32 deg (`pivot_scan.py`), so moving the pivot does not fix it. **Team decision (21 Nov): 20 deg is the lowest front flap setting; the front wing does not move.** Map rows to re-solve (sent to the MATLAB queue):
  - every FW-L row: `aero_map_MR003_revB_front_FW80/90/100_FLRN`, `..._full_FW80/90/100_FLRM/FLRH`, `..._wings_FW80/90/100_FLRM/FLRH`. Replace them with a 20 deg row, or drop them.
  - every FW-H row (FH*): rev B used `fw_car`, which moves the main to keep the TE at -346. With the pivot the main is fixed, and the H flap sits 13.8 mm from the rev B hardpoint.
  - all rows, for the r3 endplates and TE (section 2 gives the static deltas only).

## 5. Mount hard points (F1 r1 / S1 r1 from `MR003_details_r0/`)
- **Front `FW_main_hardblock_L1/L2/R1/R2`** (6061, full section depth): exactly the F1 arm contact footprints measured on the main top (X -737.2 to -706.8 and -643.2 to -612.8, |Y| 186.1-196.1). The F1 wing-bolt holes (M5, X -722 / -628) are tapped in the blocks, and the arm volume is subtracted, so there is zero overlap.
  - **Mounts agent:** the rear F1 wing bolt (X -628) is 40 mm long. The main is 14.5 mm deep there (Z 109.7-124.2), so the bolt passes right through and stands 5.5 mm below the suction surface. The hole is modelled through. Shorten the bolt to <= 25 mm (about 12 mm engagement), or use a stud.
- **Rear:** the S1 r1 hard block (`RW_main_hardblock`, in the S1 file), the S1 pylon foot and the M6 foot bolts are subtracted from `RW_main` and its flange. The 52 mm3 pylon-into-skin overlap and the bolts-through-skin flags are gone: see the mount interference check below.

## 6. Validation on the solids
- **Sections (17 slices):** CAD within 0.034 mm of the intended profile (round TE included). Solver nodes within 0.012 mm on the pressure side and 0.016 mm on the suction side ahead of 20 % chord. Overall 2.41 mm, which is the 3 / 2 mm suction-side TE.
- **Slots:** FW main-flap gap 9.82 (solver 9.94), overlap 7.51 (solver 7.51); RW main-flap1 gap 12.50 (solver 12.62), overlap 9.53 (solver 9.53); RW flap1-flap2 gap 12.57 (solver 12.65), overlap 9.49 (solver 9.49).
- **Hardpoints CSV (rev B):** max 0.083 mm over 14 points. The rear points are compared at |Y| 691.5 because the r3 span is 1384.
- **Re-import (delivered r3.1 files):** 46 bodies, unique names True, `_rh` names suffixed True, all valid True. LH vs RH body volume difference 8.9e-05 mm3.
- **r3.1 source fixes (21 Nov, `build_r3.py`, rebuilt):**
  - The front flap tip plates overlapped the FW main round TE (12.8 mm3 each in r3). The 2-D outline is now offset 0.3 mm from the round-TE section, and the plate solid is then cut with the `FW_main` solid. The extra cut is needed because the 2-D offset alone still left 8.1 mm3 from spline deviation of the lofts.
  - The front endplate edge beads overlapped the footplate root (<= 230 mm3 each in r3). Each bead is now cut by a box over the footplate root: X -830 to -790, |Y| 712.75-716, Z 80-95.5. The exact bead-footplate boolean gave an invalid solid, so the box is used instead.
  - The footplate R3.2 root round sat 0.2 mm into the endplate (0.68 mm3). The footplate is now cut with the endplate solid.
  - All bodies are valid single solids.
- Note: OCC volume integration on the bull-nose plate and bead solids is noisy (1-2 %, and up to about 2x on the beads), so masses of plates and beads are +-2 % and bead masses are indicative only. Clash checks use the exact common solids, not volume differences.

| check (optimal boxes of all bodies) | value | limit | margin |
|---|---|---|---|
| T 8.2.3 front: most forward X | -840.8 | >= -955.8 (loaded r) / -961.5 (free r) | 115.0 |
| T 8.2.1 front: top Z | 336.6 | < 350 | 13.4 |
| T 2.2.1 front: lowest Z (static) | 87.4 | >= 30 | 57.4 |
| T 2.1.3 keep-out: rearmost X of parts at \|Y\| > 505.5 | -343.9 | <= -336.5 (free r) / -330.8 (loaded r) | 7.4 |
| front half width \|Y\| (info) | 743.1 | tyre outer plane 744.5 (toolchain) | 1.4 |
| T 8.2.3 rear: rearmost X | 2048.2 | <= 2055.8 (loaded r) / 2061.5 (free r) | 7.6 |
| T 8.2.1 rear: top Z | 1091.1 | < 1100 | 8.9 |
| T 8.2.2 rear: lowest Z | 708.4 | > 700 | 8.4 |
| T 8.2.2 c rear: half width \|Y\| | 696.8 | <= 700.25 (audit r2 tyre, 190.5 nominal) / 724.5 (toolchain) | 3.5 |
| T 8.2.1 b: rear most forward X vs head-restraint support face X 1205.4 (audit r2) | 1469.1 | > 1205.4 | 263.7 |

Flap settings (pivot, fixed main), as r2: FW 20-32 deg TE X -340.1 to -359.5; RW flap2 42-54 deg TE X 2051.6 to 2031.7, top Z 1039-1055. All inside the limits (the RW 42 deg TE is 4.2 mm inside 2055.8).
- **Wing-body interference:** 96 box-overlapping pairs, largest common volume 0.000 mm3: none.
  - Method: exact OCC common volume for every box-overlapping pair without a bead. Edge-bead pairs use an upper bound from the 2-D build outlines instead (all bodies are prisms; `bead_bound.py`): the OCC common on the bead B-splines takes about 6.5 min per pair here and returned an invalid solid when trimming. Bead-to-host pairs are zero by construction, because each bead is made as band.cut(host).
  - Bead-to-footplate pairs are checked by the exact OCC common (r3.1): 0 mm3.
- **Against the F1 r1 / S1 r1 bodies** (> 0.5 mm3): none.
- **Frame r6.3 (`mp/common.py` skeleton), bodies within 40 mm:** FW_main to BB_L-PL_L 15.6 mm; FW_flap_L to BB_L-PL_L 27.3 mm; FW_flap_R to BB_R-PL_R 27.3 mm; FW_tipplate_L to BB_L-PL_L 23.3 mm; FW_tipplate_L_edgebead to BT_L-PL_L 24.6 mm; FW_tipplate_R to BB_R-PL_R 23.3 mm; FW_tipplate_R_edgebead to BT_R-PL_R 24.6 mm.

## 7. Mass (stated materials; no fasteners, adhesive or the mount parts)
| bodies | n | kg | material |
|---|---|---|---|
| FW_main | 1 | 1.334 | CFRP skin 0.66 mm (3 x 200 gsm twill, 1.02 kg/m2) + Rohacell 51 core 52 kg/m3 |
| FW_flap | 2 | 0.634 | CFRP skin 0.66 mm (3 x 200 gsm twill, 1.02 kg/m2) + Rohacell 51 core 52 kg/m3 |
| RW_main | 1 | 1.497 | CFRP skin 0.66 mm (3 x 200 gsm twill, 1.02 kg/m2) + Rohacell 51 core 52 kg/m3 |
| RW_flap1 | 1 | 0.703 | CFRP skin 0.66 mm (3 x 200 gsm twill, 1.02 kg/m2) + Rohacell 51 core 52 kg/m3 |
| RW_flap2 | 1 | 0.527 | CFRP skin 0.66 mm (3 x 200 gsm twill, 1.02 kg/m2) + Rohacell 51 core 52 kg/m3 |
| FW_main_flange | 2 | 0.055 | solid CFRP 1.55 g/cm3 |
| RW_main_flange | 2 | 0.063 | solid CFRP 1.55 g/cm3 |
| RW_flap1_flange | 2 | 0.035 | solid CFRP 1.55 g/cm3 |
| EP_FW | 2 | 0.338 | 3 mm sandwich: 2 x 0.44 mm CFRP + 2.1 mm Nomex 48 kg/m3 (1.47 kg/m2) |
| EP_FW_hardpoint | 2 | 0.065 | 6061-T6 2.70 g/cm3 |
| EP_FW_footplate | 2 | 0.046 | 6.5 mm sandwich: 2 x 0.44 mm CFRP + 5.6 mm Rohacell 51 (1.65 kg/m2) |
| EP_FW_edgebead | 2 | 0.019 | bonded PU / EPDM edge bead 1.15 g/cm3 |
| EP_RW | 2 | 0.633 | 3 mm sandwich: 2 x 0.44 mm CFRP + 2.1 mm Nomex 48 kg/m3 (1.47 kg/m2) |
| EP_RW_hardpoint | 2 | 0.025 | 6061-T6 2.70 g/cm3 |
| EP_RW_edgebead | 2 | 0.029 | bonded PU / EPDM edge bead 1.15 g/cm3 |
| FW_tipplate | 2 | 0.046 | 3 mm sandwich: 2 x 0.44 mm CFRP + 2.1 mm Nomex 48 kg/m3 (1.47 kg/m2) |
| FW_tipplate_edgebead | 2 | 0.021 | bonded PU / EPDM edge bead 1.15 g/cm3 |
| FW_flap_inserts | 8 | 0.013 | 6061-T6 2.70 g/cm3 |
| RW_flap2_inserts | 4 | 0.007 | 6061-T6 2.70 g/cm3 |
| FW_main_hardblocks | 4 | 0.077 | 6061-T6 2.70 g/cm3 |
| **front wing** | | **2.65** | |
| **rear wing** | | **3.52** | |

## 8. Aero map r3 (re-solved 21 Nov)
- `aero_map_MR003_r3.zip` (outputs, and the laptop `ReferenceComponents\_claude_view\`): 51 maps in the rev B format. FW L 20 / M 24 / H 32 deg on the CAD pivot; RW M 46 / H 54; r3 endplates and footplate.
- Static FW90 M/M full: ClA 6.0176, CdA 1.7085, CoP 0.4585 against rev B 5.9676 / 1.7236 / 0.4528, i.e. ClA +0.84 %, CdA -0.88 %, CoP +0.0057. This matches the endplate-study estimate.
- The re-score with fsScoreCar is queued with the MATLAB queue owner. The queue server was stopped when the map arrived, so it is not scored yet.

## 9. Open items
1. Score the r3 map (section 8), and confirm the footplate with CFD: the literature suggests up to 5x the low-order gain.
2. TE kick and louvres: CFD with a rotating front tyre (kick) and the full rear wing (louvres) before adopting.
3. Mounts agent: the F1 rear wing-bolt length (section 5); the S1 hard-block overlap with its own pylon foot is theirs to check.
4. Rear endplate margins: confirm the rear ride-height adjustment range (T 8.2.4), and the real tyre width for the |Y| 700.25 line.
