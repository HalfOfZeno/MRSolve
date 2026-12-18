# MR003 rear rocker r2 on the RR5 points (22 Nov 2026)

**Part:** 7075-T651 single-piece rocker, machined 3-axis. Every feature is a 2-D profile along the pivot axis w; setups from the +w and −w faces plus one side setup for the clevis slots.
- Mass **264 g** per rocker (93.85 cm³, ρ 2.81). [C]
- Files: `MR003_rear_rocker_r2.step` (car frame, L + R), `_rh.step`, `_LOCAL_machining.step` (origin at the bearing mid-point; w = pivot axis).
- Tags: [S] sourced, [C] computed, [A] assumed.

## 1. Geometry (RR5, accepted 21 Nov)

| Point | Car frame (L) |
|---|---|
| Pivot, bearing mid-point | (1726.05, 292.07, 315.49); axis (−0.833, −0.273, 0.482) |
| Pushrod RP | (1735.99, 334.99, 327.22) |
| Damper RD | (1791.06, 216.44, 338.65) |

**Motion ratio and travel:**
- Damper / wheel motion ratio **1.016 at ride**, 0.981–1.113 over −25 / +32.7 mm. Matches MRSolve e135. [C]
- Rocker swing −22.1° to +18.4°.
- Damper stroke: 51.1 mm for wheel ±25 mm. At ride the damper sits at 179.2 mm eye to eye.
- TTX25 MkII FSAE is 200 / 57 mm [S Öhlins], giving about 20.5 mm droop and 34.7 mm bump at the wheel, about 55 mm usable in total. T 2.5.1 (≥ 50, jounce ≥ 25) passes.
- The packers at +25 mm limit bump in normal running.

## 2. Bearings and pivot

**The HK1516 pair on a 44 mm span from the handoff cannot be built.** The frame ear gap is 39.04 mm (tab pack r6.3f), so a pair of 16 mm bearings in a 37 mm hub sits on about a 21 mm span. At that span the near-side bearing reaches s0 = 1.53 under curb strike.

**Adopted, stepped hub:**
- Near side: INA **HK2516** (25 × 32 × 16, C0r 24.0 kN [S INA via RS]).
- Far side: **HK1512** (15 × 21 × 12, C0r 9.4 kN [S]).
- Bearing centres at w −10.5 / +6.0.

**Static safety factor (loads split from the RR5 rocker loads CSV):** [C]

| Bearing | Recurring (ggv × 1.5) | Rare (curb, × 1.15) |
|---|---|---|
| HK2516 | 12.7 kN → s0 1.89 | 12.0 kN → s0 2.00 |
| HK1512 | s0 2.65 | s0 2.81 |

- Axial thrust is at most 292 N, carried by 2 × 1.0 mm thrust washers against the ears.
- **Pivot:** M12 10.9 bolt through the frame ears, clamping a stepped hardened sleeve that is the needle raceway (100Cr6 or 52100, 58 HRC min, ground; OD 25 h6 / 15 h6, bore 12.2). This follows the INA shaft-raceway requirement for drawn-cup needle bearings. [S INA catalogue requirement; sleeve design C]
- **Pins:** M8 at RP and RD (8.2 holes) in double-shear clevis slots: pushrod gap 14.0, damper gap 23.5 (TTX25 eye 18.8 + tilt allowance).

## 3. Strength (1 mm hex voxel FE, 112k nodes)

**Method:** loads applied to the pin holes, bearing bores fixed; E 71.7 GPa, ν 0.33.

| Case | Load | von Mises, 99.5 % of elements | Peak, single voxel | Max deflection |
|---|---|---|---|---|
| 2: max lateral (lap-sim peak) | ggv × 1.5, pushrod 6.46 kN | **131.7 MPa** | 374.7 MPa at the swing-cut root (u 2, v −39, w −10) | 1.04 mm |
| 13: curb strike RL | × 1.15, pushrod 6.09 kN | **124.2 MPa** | 353.4 MPa, same spot | 0.98 mm |

**Allowables and safety factors:**
- Bulk: 7075-T651 plate, Sy ≈ 440 MPa (A-basis for 12–25 mm plate) [S MMPDS class value; confirm on the mill certificate]. SF **3.3** at the factored load (99.5 %).
- Peak: the isolated voxel is a stair-step artefact at a cut corner that the CAD rounds with R4. Even taken at face value it gives SF 1.17 at factored load and 1.76 unfactored.
- Fatigue: unfactored bulk stress is about 88 MPa, against about 159 MPa for 7075-T6 at 5 × 10⁸ cycles [S Shigley / ASM class value]. Passes.
- **Confirm the notch with a SolidWorks tetrahedral FE (R4 fillets meshed at ≤ 1 mm)** before release.

**Changes from the first r2 cut:**
- arm root r 12 → 14, waypoint node r 12 → 14, pocket wall 6 → 8, spine 7 → 8 mm
- peak 486 → 375 MPa, 99.5 % 167 → 132 MPa
- mass 237 → 264 g

## 4. Clearances (swept −25 / +32.7 mm wheel travel, rocker −22° / +18°)

| Obstacle | Minimum gap |
|---|---|
| H2 exhaust and muffler (mirrored from the right side) | **59.7 mm** |
| Tube PB_L-PM_L 31.75 | 4.6 mm |
| PB-PM wrap doubler | **2.6 mm** at −20.9° (end of travel); chamfer the rocker edge 1 mm if the built part is tighter |
| RURAI tab b / a | 3.9 / 12.8 mm |
| RBE2 bridge plate | 7.6 mm |
| PM S1 clevis tab | 24.3 mm |
| Tubes CU-PM / PM-DHa | 19.4 / 22.7 mm |
| RBE1 ear + saddle | 1.0 mm: the designed thrust-washer gap at the hub face, not a clash |
| Damper body and spring, pushrod shank | swept envelopes + 3 mm cut into the part by construction |

## 5. Open
1. SolidWorks tetrahedral FE of the swing-cut root with real R4 fillets.
2. Choose the sleeve material and heat treatment.
3. Machining drawing: datum the bearing bores, true position of RP / RD ≤ 0.05.
4. Rear-ear saddle block (147 g): not refined in this pass.
