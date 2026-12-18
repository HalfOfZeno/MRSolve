# MR003 front wing r4, hole L: concept CAD (rebuilt 22 Nov 2026)

- **Lead decision 22 Nov:** r4 at **hole L (28°)** is the nominal setting. Holes M (32°) and H (34°) stay as track settings on the same endplate holes.
- **Why rebuilt:** the original r4 STEP was lost with the old cloud workspace.
- **Method:**
  - Sections are the exact r3 MR40 B-rep sections from `MR003_aero_wings_r3_rh.step`, scaled **1.250** in XZ and placed by a least-squares fit to the r4 render mesh (`E:\MR003_render\ply4\wing_front__carbon.ply`, tessellated from the lost r4 STEP).
  - Free fit: scale 1.2494–1.2497, rotation +4.05° (main outboard), +0.06° (main centre), +8.04° (flap). Snapped to the design values 1.25 / +4° / 0° / +8°. Residual to the mesh: mean 0.12–0.17 mm, max ≤ 0.56 mm (decimation noise). [C]
  - Plates, holes and spans come from `MR003_aero_geometry_r4.csv` (r4 generator). [S]
- **Frame:** car frame (X rearward, Y left, Z up, mm), map-reference attitude (hFW0 65 = CAD low point Z, as r3). True static on car (d1) = CAD + 15.6 mm.

| Check (CAD frame) | Value | Generator / limit |
|---|---|---|
| Main LE X / low point Z | −925.7 / 65.1 | −925.5 / 65 |
| Flap round TE X at L / M / H | −344.46 / −353.51 / −358.39 | CSV −344.5 (round) / −354.1 / −358.9 |
| Rearmost X, parts at \|Y\| > 505.5 (T 2.1.3) | −344.0 | ≤ −336.5: margin 7.5 |
| Top Z (T 8.2.1) | 322.7 (true ≈ 338.3) | < 350 true: margin ≈ 11.7 |
| Most forward X (T 8.2.3) | −941.0 | ≥ −955.8: margin 14.8 |
| Half width | 743.5 (footplate) | tyre outer plane 744.5 (toolchain) |
| Slot gap at Y 400, L / M / H | 13.55 / 12.32 / 11.67 mm | r3 9.82 × 1.25 = 12.3 at M |

**Concept level (lead scope 22 Nov):**
- Bodies: main, flaps L/R, endplates with pivot and L/M/H adjuster holes (Ø6.4, M6), footplates, concept inner tip plates (flap section offset 6 mm), main tip flanges.
- Not modelled in this rebuild: edge beads, the 6061 endplate hardpoints, flap inserts, main hard blocks.
- Pivot at (−548.32, 177.47). Adjuster hole at M (−439.1, 235.3) from the mesh, rotated −4° / +2° about the pivot for L / H.

**Open, needs work:**
- **F1 mount arms r1 do not seat on the r4 main.** The arm underside is Z 123.6, the main top is Z 106.9 at X −722 and 114.4 at X −628, so the gap is 9–17 mm (0.5 mm near the main TE). Fix: F1 arm r2 = r1 plus a 7075 fill matched to the main top, with 6061 hard blocks in the main. Same frame interface, more section.
- **T 2.1.4 reading:** the skirt bottom is Z 38.6 (true ≈ 54) outboard of the front tyre outer face (|Y| 730–743.5 vs 720.25). The r4 generator treats that as outside "ahead of the front tyres". Confirm with officials.

## F1 mount arm r2 (22 Nov 2026)
- **What:** F1 r1 arm plus a 7075 fill bounded below by the r4 main top surface (|Y| 186.1–196.1, X −747.5 to −565.5) and above by the r1 arm underside (+1 mm overlap). The fill is cut with the main, so the contact is zero-gap with no overlap. [C]
- **Gap filled:** 0.6–22.4 mm. Fill is 26.4 cm³ per arm, **+74 g per arm** in 7075 (ρ 2.81). [C]
- **Interface:** unchanged. The arm-to-frame tab under BB and the wing-bolt X stations (−722 / −628) stay; through-holes are Ø5.5 for M5.
- **Bolt length:** about 60 mm at X −722 (arm plus fill about 48 mm, plus about 12 mm engagement in the main hard block).
- **Strength:** material is only added below the r1 arm, so the section modulus rises and the r1 arm FE (aero mounts r0) stays conservative. [C]
- **Not modelled (concept):** the main's 6061 hard blocks at the bolt stations. Add them at the r3 footprints (X −737.2 to −706.8 and −643.2 to −612.8, full section depth).
- **Files:** `MR003_FW_mount_F1_r2.step` and `_rh.step`. Release name: `MR003A_AER_002_FWMountF1SeatR4`.

## Skirt raised 8 mm (22 Nov 2026, T 2.2.1)
- **Why:** the MRSolve e133 dynamic-clearance check with car (d2) loads (r4 hole L) gives the skirt LE at −0.2 mm, i.e. ground contact. T 2.2.1 forbids that.
- **Change:** the endplate and footplate bottom line is raised 8 mm, to Z 57.0 → 46.6 CAD (true static about 73.1 → 66.4). Expected dynamic minimum is about 7.8 mm, the same margin the floor-to-skid line had on car (d1). [C]
- **Aero:** a small ClA loss from the skirt. The r4 map has no raised-skirt row; it is bounded by the fw.M no-skirt row (FW ClA −4 %). [A]
