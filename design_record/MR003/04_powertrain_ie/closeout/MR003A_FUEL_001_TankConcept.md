# MR003A_FUEL_001 — Fuel tank concept: check of the issued tank r3 against the CV 2 rules and the endurance fuel estimate

22 Nov 2026. FS 2027 v1.0. Car frame mm. Tags: [S] sourced, [C] computed, [A] assumed.

**Approach.** A tank already exists and is frozen: **tank r3** (systems r3 §5; `C:\MR003_CAD\systems\r3\MR003_fuel_tank_r3_rh.step`). It is a low, flat 5052 tank under and behind the seat, with a lidded collector, an in-collector pump, a vertical sight section and a 28° filler neck rising beside the main hoop on the left. A new zone-A (firewall-to-head) tank would duplicate it and raise the CG, and the lead ruled "CG: leave layout as is" (handoff §6). So this item checks r3 against every CV 2 rule and the item 2 fuel estimate, and issues it as the concept STEP. **Result: r3 passes. No new tank is needed.**

Deliverables:
- `MR003A_FUEL_001_TankConcept.step` (car frame) and `MR003A_FUEL_001_TankConcept_rh.step` (SolidWorks, Y_sw = −Y_car). These are the r3 bodies: shell, collector, pump, neck, mounts.
- `fuel_checks.json` and `scripts/f1.py`.

## 1. Volume vs requirement

| Quantity | Value | Basis |
|---|---|---|
| Shell internal (gross) | **5.50 L** | [C] inner shell of solid 0; envelope X 804–1025, Y −130…230, Z 83–179.5 |
| Internal parts (collector walls + lid, pump, sock, bulkheads) | ≤ 0.33 L | [C] solid volumes, upper bound |
| Residual below the pickup | 0.10 L | [A] 6 mm layer over the 100 × 180 collector floor |
| **Usable to the tank top** | **≥ 5.07 L** | [C]; the sight column to the fill line (about 0.15 L) is extra |
| Endurance fuel, weighted | 3.87 L (2.89 kg) | [C] MRSolve e141, BSFC 400 g/kWh [A, uncalibrated] |
| Endurance fuel, worst course | **4.20 L** (stage1i_gen2) | [C] e141 |
| Margin over the worst course | **0.87 L (+21 %)** | [C] |
| Break-even BSFC | **483 g/kWh** | [C] fuel ∝ BSFC: 400 × 5.07 / 4.20 |

Endurance length is about 22 km [S FS 2027 D 7.1.3]. **PASS-C**: the condition is that the measured BSFC from the first MaxxECU-logged test day stays below 483 g/kWh. If it is higher, raise the tank floor area (the tub has room aft of X 1025 up to the firewall) rather than its height.

## 2. Rules (FS 2027 v1.0)

| Rule | Check | Value [C] | Status |
|---|---|---|---|
| CV 2.2.1 inside the rollover envelope (T 1.1.16) | shell against the convex hull of the primary-structure nodes X 300–1500 (centreline nodes, so conservative by the tube radius) | worst point (1025, −130, 83) **+0.3 mm inside the centreline hull**, i.e. about +13 mm inside the tube surfaces | PASS-C: check the shell bottom against the floor tubes in CAD |
| CV 2.2.1 filler-neck exception | neck parts outside the hull | only above Z 619.8 (≥ 350) | PASS |
| CV 2.2.2 inside the surface envelope (T 1.1.18) | neck top Z 639 at |Y| 221–284, X 1094–1160, well below the main-hoop top and inside the tyre outer edges | — | PASS |
| CV 2.2.3 ≥ 50 mm from the exhaust | every tank solid (mounts included) to H2a | **78.8 mm** (primary 3); tail 206.7 | PASS |
| CV 2.3.2 flexible mounts | 4 rubber-isolated mounts at X 865 / 960 on FL1-FL2 (systems r3 item 5) | — | PASS (design intent) |
| CV 2.3.3 no contact except mounts / fuel parts | systems r2: pump 3.0 mm to the shell; tank clear of the firewall pocket by 13.0 | — | PASS |
| CV 2.3.5 emptying provision | outlet bulkhead AN6 at (1000, −25) on the collector: drains through the pump outlet line | — | PASS-C: add a drain tee or use the pump-outlet quick-disconnect |
| CV 2.3.6 fixed capacity | rigid 5052 shell | — | PASS |
| CV 2.6.1 filler ID ≥ 35 mm | tessellated inner radius 17.6, so **ID 35.2** (tolerance +0.2) | — | PASS-C: **buy 1.5 in × 0.049 in tube, ID 35.61** [S standard size]; no swaged section |
| CV 2.6.1 sight tube ≥ 125 mm above the tank top | vertical clear section Z 192–342 = **150 mm**, above the tank top Z 179.5 | +25 mm | PASS |
| CV 2.6.1 / 2.6.3 neck angle ≤ 30° above the lowest sight point | angled section **28.0°** from vertical [C, principal axis] | +2.0° | PASS |
| CV 2.6.4 fill line 12–25 mm below the visible sight-tube top | ring at Z 324 = **18 mm** below 342 | centred | PASS |
| CV 2.6.5 / 2.6.6 accessible opening; rollover-proof cap | cap at Z 639 beside the main hoop, left side, outside the bodywork | — | PASS-C: specify a locking aircraft-type cap (team purchase) |
| CV 2.7.1 fill without air pockets | collector vent Ø3 + Ø5 vent tube to the high corner under the neck (systems r2) | — | PASS |
| CV 2.7.2 spill not onto the exhaust / driver | neck on the left (+Y); exhaust on the right; neck behind the seat back | — | PASS |
| CV 2.8.1 / 2.8.2 vent: no spill, check valve, exit outside the bodywork | vent line not modelled in the STEP | — | PASS-C: rollover check valve (team purchase) at the neck top, line exiting under the floor behind the main hoop on the left |
| CV 2.4.x lines | systems r2 fuel system | — | covered by systems r2 |
| T 4.8 firewall between tank and driver | firewall r1 (X 790–1225) | — | covered in RULES_004 |

## 3. Open (needs a purchase or a measurement only)
- Filler cap and vent check valve: team purchase.
- The BSFC calibration from the first logged day.
