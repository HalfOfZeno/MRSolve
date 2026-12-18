# MR003-SUS-WISHR-CAD-r02: rear wishbones, pushrod mount moved to RR5 (22 Nov 2026)

**Change.** The rear lower-wishbone pushrod lug is moved from the R05B point to the RR5 point.
- Old point (1550.000, ±525.394, 186.941): R05B, still listed in skeleton r6.3g6 as RPRO.
- New point (1550.000, ±531.002, 186.917) [S RR5 issue CSV].
- Move Δ = (0, ±5.607, −0.024) mm.

**Method.**
- The lug is a single lug, 8 mm thick, with an 8.2 mm hole on axis (0.762, ±0.436, −0.479).
- The lug region (within r 14 of the hole axis, ±16 mm along it) is copied at Δ/2 and Δ and fused to the lug, so the lug is continuous.
- The hole is then re-drilled at the new pin centre. The check puts the new hole axis through the RR5 point (offset 0.000 mm).
- Side effects:
  - The lug is 5.6 mm longer in its plane.
  - It is 2.4 mm thicker on the face away from the rod end (Δ has a 2.44 mm component along the pin).
  - +1.05 cm³ (+8 g) per side.
- Nothing else changed. Front wishbones and the other rear solids are identical to release r1.

**Open.**
- Update RPRO_L/R in the frame skeleton to the RR5 values. g6 still holds R05B.
- The lug is single-shear on the drawn geometry. It needs a captured washer larger than the rod-end housing bore (T 10.2.5), or a second ear.

**Files:** `MR003-SUS-WISHR-CAD-r02.step` (car frame), `_SW.step` (Y_sw = −Y), `wishr_r02_change.json`.
