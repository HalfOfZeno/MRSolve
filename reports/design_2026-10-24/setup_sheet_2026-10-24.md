# Setup sheet - FSAE 2027 car - v6 hardpoints
24-Oct-2026 01:44:28

## Springs

| Axle | Rate_Npmm | Catalogue_lbin | CatalogueRate_Npmm | MotionRatio | WheelRate_Npmm | RideFreq_Hz | SprungCornerLoad_N | SpringForceAtRide_N | CompressionAtRide_mm | DamperLengthAtRide_mm |
|---|---|---|---|---|---|---|---|---|---|---|
| front | 39.4 | 225 | 39.4 | 0.7463 | 21.95 | 2.847 | 572.7 | 767.4 | 19.48 | 179.8 |
| rear | 26.27 | 150 | 26.27 | 0.9316 | 22.8 | 2.613 | 722.2 | 775.2 | 29.51 | 179.9 |

## AntiRollBars

| Axle | K_at_wheels_NmPerDeg | BarTorsion_NmPerRad | SolidBarDiameter_mm | Arm_mm | LinkMotionRatio | Track_mm | BarLength_mm | TotalRollStiffness_NmPerDeg | RollShare_pct |
|---|---|---|---|---|---|---|---|---|---|
| front | 400 | 154 | 9.95 | 100 | 1 | 1220 | 500 | 685.1 | 71.21 |
| rear | 0 | 0 | 0 | 100 | 1 | 1180 | 500 | 277 | 28.79 |

## Dampers

| Axle | Damper | LS_clicks_from_closed | HS_turns_from_open | LengthAtRide_mm | UsableBump_mm | UsableDroop_mm | Stroke_mm |
|---|---|---|---|---|---|---|---|
| front | Ohlins TTX25 MkII (2015) | 10 | 2 | 179.8 | 49.62 | 27.25 | 57 |
| rear | Ohlins TTX25 MkII (2015) | 10 | 2 | 179.9 | 40.27 | 21.87 | 57 |

## Alignment

| Axle | StaticCamber_deg | StaticToe_deg_perWheel_toeOutPos | Caster_deg | KPI_deg | RideHeight_mm | RollCentre_mm |
|---|---|---|---|---|---|---|
| front | -3.195 | 0 | 2.99 | 6.202 | 35 | 33.21 |
| rear | -0.937 | 0 | 0.1851 | 6.484 | 45 | 8 |

## Brakes

| Item | Value |
|---|---|
| brake bias front | 0.586 |
| balance bar front share | 0.586 |
| master cylinder bore (in) | 0.700 |
| pedal ratio | 5.00 |
| pad mu | 0.45 |
| rotor diameter (in) | 10.00 |

## Driveline

| Item | Value |
|---|---|
| front sprocket teeth | 13 |
| rear sprocket teeth | 52 |
| final drive | 4.000 |
| chain | 15.875 mm pitch |
| chain links | 86 |
| centre distance (mm) | 412.9 |
| differential | lsd |
| torque bias ratio | 3.0 |

## Aero

| Item | Value |
|---|---|
| rear wing angle (deg) | 8.0 |
| ClA at static ride (m^2) | 2.200 |
| CdA (m^2) | 1.000 |
| centre of pressure, front share | 0.450 |
| ride height front / rear (mm) | 35 / 45 |

## Tyres

| Item | Value |
|---|---|
| pressure front (bar) | NaN |
| pressure rear (bar) | NaN |
| tyre | 457 mm OD, 190 mm wide (PLACEHOLDER) |

## Notes

| Item | Value |
|---|---|
| car | FSAE 2027 car - v6 hardpoints |
| written | 24-Oct-2026 01:44:27 |
| mass model | 300 kg total, 44.9 % front, CG 260 mm (20 PLACEHOLDER rows) |
| ARB sizing | solid steel U-bar, K_roll = G J / L (track x MR / arm)^2 - PLACEHOLDER arm / motion ratio / length in car.setup.arb*; a hollow bar needs its own J |
| spring preload | spring force at ride = sprung corner load / motion ratio; compression = force / rate; set the preload collar so the ride height holds |

