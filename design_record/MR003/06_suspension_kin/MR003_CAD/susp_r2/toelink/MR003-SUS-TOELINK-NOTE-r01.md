# MR003-SUS-TOELINK-CAD-r01: rear toe link (22 Nov 2026)

**Points [S skeleton r6.3e = r6.3g6, unchanged]**
- RTLI (1668.391, ±253.000, 198.296)
- RTLO (1618.406, ±540.367, 219.920): the upright r02a toe-link clevis
- Centre to centre 292.5 mm.

**Build**
- Tube: 4130, 15.875 OD × 1.47 wall (5/8 × 0.058 in [A wall]), with 3/8-24 threaded ends.
- Rod ends: HXAM-4T (RH) / HXAB-4T (LH) for turnbuckle adjustment [S Pegasus 3064-4: 1/4 in bore, ball width 15.06, 23°, 48 kN static].
- Jam nuts both ends per T 10.2.6.
- Mass 256 g per link [C].

**Rod-end pins** (bolt directions; set at ride to minimise swing misalignment):
- Inner pin (0.982, ±0.176, −0.070): the RTLI tab bolt runs nearly fore-aft. Maximum misalignment over travel 0.10°.
- Outer pin (0.978, ±0.178, −0.104), fixed in the upright. Maximum misalignment 0.07°.
- If the upright bolt were car-vertical instead, the misalignment would be 5.7°.

**Swept clearance** (wheel travel −24.7…+32.5 mm, 70 poses, RR5 / r6.3e kinematics):

| Against | Minimum | Pose |
|---|---|---|
| Half shaft (shaft + CVs) | **26.4 mm** | droop −24.7 |
| Lower wishbone r1/r02 | **14.0 mm** | droop −24.7 |
| Upper wishbone | 124.8 mm | |
| ARB rear r01a | **96.6 mm** | droop −24.7 |
| Rim (T 2.6.4 ≥ 5) | **45.5 mm** ✓ | |
| Tyre | 69.7 mm | |

**Strength**
- Design load 1.64 kN: RTLI, max traction × 1.5 [S r6.3e pickup loads].
- Euler buckling of the tube (pinned, full c–c) 40.3 kN → SF 24.6.
- Rod-end rating 48 kN.

**Open: the upright r02a RTLO clevis is sized for M8** (gap 18, AM-M8T).
- HXAM-4T has a 1/4 in bore and a 15.1 mm ball. Either fit 1.45 mm spacers each side and re-drill the clevis to 6.5 mm for an AN4 bolt, or use a top-hat bush.
- HXAM-5T/6T balls are 20.65 mm wide and do not fit the 18 mm gap.

**Files:** `MR003-SUS-TOELINK-CAD-r01.step` / `_SW.step` (L + R, bolts included); `toelink_r01.json`; scripts.
