# ERRATUM, 22 Nov 2026 (CAD integrator, CAD audit MR003-ADM-CADAUDIT-RPT-r01) to `MR003_aero_wing_front_r4_rebuild_note.md`

The original note is left unchanged. This sidecar corrects the numbers in its section "Skirt raised 8 mm (22 Nov 2026, T 2.2.1)".

| Quantity | Note says | Correct [C from the hole-L CAD, car frame] |
|---|---|---|
| Endplate + footplate bottom, CAD | "Z 57.0 → 46.6 CAD" | **38.6 → 46.6 CAD** (+8.0 raise; the earlier "Open" bullet gives 38.6 before the raise) |
| Endplate + footplate bottom, true static | "about 73.1 → 66.4" | **54.6 → 58.8** (after the raise: 58.8, = the CFD r1 FW low point) |
| Main-element low point | "hFW0 65 = CAD low point" | CAD **65.16** at X −836; true static **80.55** (handoffs 80 / setup sheet 80.4) |
| "True static = CAD + 15.6" | uniform offset | Not uniform. True static = a rotation of 0.370° about the rear-axle ground line (front axle +10 mm), so the lift is (1550 − X)·tan 0.370°: **+15.4 mm at the main low point (X −836)** and **+12.2 mm at the footplate (X −344)** |

T 2.2.1 at full dive (front bump stop +32.7 mm, rigid tyre, pitch about the rear axle): footplate **≥ 18.8 mm** if travel is measured from true static, **≥ 6.6 mm** if it is measured from CAD ride. Dynamic with tyre compliance: e133 gave −0.2 mm before the raise, so about +7.8 mm after it [S note / C].
