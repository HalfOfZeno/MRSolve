# Uprights r02b, item: rear upright vs RR5 pushrod outer rod end (22 Nov 2026), PROPOSAL

**Swept check.**
- Rear-left upright r02a (`MR003A_UPR_002_UPR_RL.step`) against the RR5 pushrod (tube + outer rod end, release SUS_003 solids 16/17).
- Travel −25…+32.7 (kin.py RR5 corner: upright on LBJ/UBJ/toe link; pushrod from RPRO on the lower wishbone to RBCPR on the rocker).

| | Gap |
|---|---|
| Static (sampled model; audit B-rep 2.87) | 2.95 mm |
| Minimum over travel | **2.87 mm** at dz −23.8 (nearly constant: 2.87–2.97 across the whole travel) |

**Result:** < 3 mm, so a relief is proposed. No hardpoint moves.

**Relief:** a local spot-face / pocket on the upright's inboard lower face.
- Location: where the outer rod-end head of the pushrod passes.
- Zone (upright points within 5 mm of the swept pushrod, car frame at ride): X 1543.1–1556.8, Y 541.6–543.7, Z 186.1–196.6.
- Cut: **2.5 mm deep along +Y** (the upright face moves from Y ≈ 541.6 to 544.1), over X 1540–1560 × Z 182–200, with R3 corners.
- Gives about **5.3 mm** (target ≥ 5).

**Before issue**
- Check the local wall left at the LBJ clevis back / web (upright FE r02a, clevis lugs U ≤ 0.12, so there is margin).
- Re-run the upright FE if the remaining wall is < 4 mm.
