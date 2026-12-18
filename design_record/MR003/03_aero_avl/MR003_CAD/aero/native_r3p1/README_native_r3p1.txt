MR003 aero wings r3.1 - native SolidWorks data (21 Nov 2026). Car frame X rearward, Y left, Z up, mm; LH set, _rh = mirror XZ.
Final STEP: MR003_aero_wings_r3.step / MR003_aero_wings_r3_rh.step (rh sha256 prefix 204800c00bb48376).

sections.csv: one closed spline per body through the 'spline' points in idx order (suction TE -> LE -> pressure TE), closed by a 3-point arc TE
through 'te_arc_mid'. TE thickness 3 mm on the mains, 2 mm on the flaps, full round. Loft straight from y0 to y1.
Base settings: FW flap 24 deg, RW flap2 46 deg.

outlines.csv: XZ outlines are extruded along Y between normal_from and normal_to. EP_FW_footplate is an XY outline extruded along Z (Z 89-95.5).
Pivot holes and adjuster slots are through cuts.

meta.json: pivots, adjuster positions per setting, inserts, stations, front hard blocks.
  FW pivot -514.21 / 163.20, range 20-32 deg, lowest 20 deg. RW pivot 1965.02 / 951.63, range 42-54 deg.

r3.1 fixes to reproduce in native CAD, otherwise the bodies clash:
 1. FW_tipplate: the outline is already offset 0.3 mm from the round-TE main section; also cut the plate with the FW_main body.
 2. EP_FW edge bead: cut it with a box X -830..-790, |Y| 712.75..716, Z 80..95.5, over the footplate root.
 3. EP_FW footplate: cut it with the endplate. The R3.2 root round sat 0.2 mm into the plate.
Delivered STEP: 96 box-overlapping pairs, all 0.000 mm3.
