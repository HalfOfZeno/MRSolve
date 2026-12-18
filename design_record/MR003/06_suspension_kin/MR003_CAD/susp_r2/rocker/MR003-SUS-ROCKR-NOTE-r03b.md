# MR003-SUS-ROCKR-CAD-r03b: rear rocker with the bearing pair re-centred on the load line (22 Nov 2026; re-issued in place with the ARB-link hub relief)

**Lead decision:** re-centre the bearing pair on the load line. The trigger was the FE result: ear 1 at utilization 2.40, with the load line 21.4 mm from the bearing mid-point.

**Unchanged:** pivot axis, RBCP, RBCPR, RBCDA, the ARB r01a pickup, and therefore all kinematics.

**Changed:**
- Ear points RBE1 and RBE2.
- Rocker hub, bearing seats and bearing choice.

Tags: [S] sourced, [C] computed, [A] assumed.

## Shift [C]
- **Method:** ears modelled as two supports on the axis, half span 22.04 [S RR5 HALFSPAN], using the full moment of all rocker loads about the ear mid-point (same statics as structures' ear1.py: the axial-force couples are included, and axial thrust goes to ear 1).
- **Cases:** the 14 RR5 rocker load cases, design = raw × factor, run twice: without the ARB, and with ARB r01a at its stiffest index (1097 N·m/deg). The ARB link force comes from the roll moment of each case.
- **Load line:** the load line without the ARB sits at w = −21.0 mm for every case (pushrod and damper directions are fixed). The same model gives E1 8.69 kN at the old ears; structures' FE basis gives 9.26 kN, about 6 % higher.
- With the ARB, the load line moves to −11…−29 mm depending on the case.
- **Minimax over both sets: shift s = −21.0 mm along the axis (−0.83275, −0.27275, 0.4818).** Negative = toward ear 1 (rearward/outboard).

| | r03a (ears ±22.04 about RBCP) | **r03b (ears at −21.0 ± 22.04)** |
|---|---|---|
| Ear 1 design load (governing) | 8.69 kN (FE basis 9.26) | **4.51 kN** |
| Ear 2 design load | 1.63 kN | **4.51 kN** |

On the FE basis, add about 6 %: about 4.8 kN per ear.

## New points: skeleton diff `MR003-FRM-FRAME-SKEL-r6.3g8_diff.csv` vs r6.3g7

| Point | r6.3g7 | r6.3g8 |
|---|---|---|
| RBE1_L (ear 1, PB-PM) | (1744.3991, 298.0853, 304.8753) | **(1761.8869, 303.8131, 294.7575)** |
| RBE2_L (ear 2, PM bridge plate) | (1707.6927, 286.0630, 326.1123) | **(1725.1805, 291.7908, 315.9945)** |
| RBBM_L (new: bearing-span mid-point) | — | (1743.5337, 297.8019, 305.3760) |

- The right side is mirrored.
- TAB RBCP LOAD_N: 9215 → **4513 per ear** [C].
- RBCP keeps its coordinates, but is no longer the bearing mid-point. Its note must change.

## Rocker r03b
- **Hub:** a single Ø41 hub (r 20.5) from w −39.54 to −2.46 relative to RBCP, i.e. 37.08 long. That leaves 1.0 mm thrust washers each side in the 39.04 ear gap.
- **Bore:** through, on a straight hardened sleeve, OD 25 h6.
- **Ear lugs:** the region within r 22 of the axis outside the hub is cleared for the R18 ear lugs and washers.
- **Other geometry:** arms, clevises, pockets and the ARB lug are as r03a.
- **Mass:** **339 g** per rocker [C, 7075] (r03a 361 g, r2 264 g).

**Bearings (s0 = C0r / design load, worst case over both load sets):**

| Option | Seats (w from RBCP) | s0 near / far | Notes |
|---|---|---|---|
| r03a (HK2516 −10.5 / HK1512 +6.0) | — | 1.64 / 1.43 | with the ARB at its stiffest |
| Keep HK2516 + HK1512, best positions | −25.0 / −8.5 | 3.31 / **1.77** | HK1512 is below 2 (curb RL) |
| **Adopted: HK2516 pair** [S INA C0r 24.0 kN] | **−31.54 / −10.54** | **4.65 / 4.08** | the stepped hub's reason (PB-PM tube at w +16.5…18.5) is gone after the shift |

- The pair takes 25 × 32 × 16 seats both sides.
- Maximum thrust is 473 N, on the washers.
- **Pivot:** M12 10.9 bolt through the ears, clamping a straight 25 h6 hardened sleeve (100Cr6, 58 HRC min, ground), 37.08 + 2 × 1.0 washers.

## Swept clearance (−25…+32.7 mm, 25 poses)

**Hub region (r ≤ 24 of the axis), r03a vs r03b:**

| Against | r03a | r03b |
|---|---|---|
| Damper | 25.4 | 24.3 ✓ |
| Pushrod | 12.5 | 12.9 ✓ |
| Frame tubes (PB-PM, PM) | 4.8 | 9.6 ✓ |
| H2a | 103.7 | 103.6 ✓ |
| ARB r01a | 11.9 | **0.25 ✗** at +32.7 |

**ARB r01a, open item:** at full bump the drop link passes the new hub / ARB-lug root at w ≈ −39. Fix options:
- relieve the hub end on the link side (3 × 45° chamfer or a local flat);
- or trim the lug root.

To be confirmed in SolidWorks. No link point moves.

**Moved ear tabs** (the r6.3f RBE1/RBE2 tab solids translated by s; not re-designed):
- to the rocker arms: **2.0 mm** at +15.9 mm ✗ (< 5). Structures should trim the ear-plate outline in the new tab pack.
- to H2a: 102.5 ✓.
- to the host tubes: 1.05, informational (they are welded to them).

**Rocker, whole part:**
- other frame tubes 9.6 ✓;
- other tabs 3.6 at +32.7 (as in r03a, RURAI tab b);
- H2a 39.2 ✓.

## Open for structures and the RR5 owner
1. Tab pack: re-design ear 1 and ear 2 at the new points, 4.5 kN design each (≈ 4.8 on the FE basis). Then run tabCheck. The FE note suggests a 3.0 mm doubler or PB-PM 31.75 × 2.108 + 2.0 doubler, with foot 50.
2. Trim the ear-plate outlines for ≥ 5 mm to the rocker arms.
3. Relieve the hub end for the ARB r01a link (0.25 mm).
4. rearact5 re-solve / issue note: the bearing mid-point now differs from RBCP.

## Files (C:\MR003_CAD\susp_r2\rocker\ and 02_cad\wip\)
- `MR003-SUS-ROCKR-CAD-r03b.step`, `_SW.step`
- `MR003-FRM-FRAME-SKEL-r6.3g8_diff.csv`
- `MR003-SUS-ROCKR-NOTE-r03b.md`
- `earshift.json`, `brg3.json`, `brg3_pair2516.json`, `rk3b_clear.json`, `hubchk.json`
- `MR003-SUS-ROCKR-r03b-scripts.zip`

## Update (re-issued in place): hub-end relief for the ARB r01a drop link
**Status:** CLOSED. The change is a local relief only: no interface, bearing or point changes, so r03b is re-issued in place.

**Relief cut**
- The swept envelope of the drop link (jam nut / neck r 8.0 + 5.0 target + 0.5 = r 13.5) was removed, over the full travel, in the rocker's own frame.
- It runs from the rod-end head edge (13.2 mm from the pickup) outward.
- Removed 2.16 cm³ (6 g). Rocker 333 g.
- No link point moved.

**Bearing seats:** both HK2516 seats keep the full 16.0 mm of complete circumference (probed at r 16.3). s0 is unchanged at **4.65 / 4.08**, because the seats and positions are unchanged.

**Clearance after the relief** (−25…+32.7 mm):

| Pair | Before | After |
|---|---|---|
| Drop link ↔ hub end | 4.8 mm (0.25 incl. lug root) | **8.5 mm** ✓ |
| Rod end ↔ hub | 10.2 mm | **8.9 mm** ✓ |
| Arm clevis ↔ rocker | — | 10.4 mm |

**Remaining item, different from the hub item:**
- The rod-end neck sits **1.55 mm** from the rocker's own ARB clevis prong rim at full bump, at the pin joint.
- This is joint swing: the rocker turns ±22° relative to the link about the pin, plus 7.4° of misalignment.
- It was already in r03a (0.06 mm).
- Fix in the drawing: radius the prong rim R13 → R11 on the link side, or fit an HXAM spacer stack check. It does not affect the hub, bearings or points.

**Skeleton diff:** the RBCP note is updated (kinematic pivot reference; not the bearing mid-point). RBBM is the bearing / ear-pair mid-point.
