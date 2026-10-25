# Setup sheet - MR001
25-Oct-2026 23:53:57

## Springs

| Axle | Rate_Npmm | Catalogue_lbin | CatalogueRate_Npmm | MotionRatio | WheelRate_Npmm | RideFreq_Hz | SprungCornerLoad_N | SpringForceAtRide_N | CompressionAtRide_mm | DamperLengthAtRide_mm |
|---|---|---|---|---|---|---|---|---|---|---|
| front | 26.3 | 150 | 26.27 | 0.8841 | 20.56 | 2.744 | 578.6 | 654.5 | 24.89 | 180.4 |
| rear | 52.5 | 300 | 52.54 | 0.9857 | 51.01 | 3.635 | 706.5 | 716.7 | 13.65 | 179.6 |

## AntiRollBars

| Axle | K_at_wheels_NmPerDeg | BarTorsion_NmPerRad | SolidBarDiameter_mm | Arm_mm | LinkMotionRatio | Track_mm | BarLength_mm | TotalRollStiffness_NmPerDeg | RollShare_pct |
|---|---|---|---|---|---|---|---|---|---|
| front | 130 | 47.67 | 7.422 | 100 | 1 | 1250 | 500 | 410.3 | 38.63 |
| rear | 0 | 0 | 0 | 100 | 1 | 1210 | 500 | 651.8 | 61.37 |

## Dampers

| Axle | Damper | LS_clicks_from_closed | HS_turns_from_open | LengthAtRide_mm | UsableBump_mm | UsableDroop_mm | Stroke_mm |
|---|---|---|---|---|---|---|---|
| front | Ohlins TTX25 MkII (2015) | 10 | 2 | 180.4 | 40.27 | 22.67 | 57 |
| rear | Ohlins TTX25 MkII (2015) | 10 | 2 | 179.6 | 36.49 | 20.38 | 57 |

## Alignment

| Axle | StaticCamber_deg | StaticToe_deg_perWheel_toeOutPos | Caster_deg | KPI_deg | RideHeight_mm | RollCentre_mm |
|---|---|---|---|---|---|---|
| front | -1.5 | 0 | 5.584 | 8.016 | 35 | 2.087 |
| rear | -1.5 | 0 | 6.543 | 5.117 | 45 | 7.997 |

## Brakes

| Item | Value |
|---|---|
| brake bias front | 0.650 |
| balance bar front share | 0.650 |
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
| torque bias ratio | 2.5 |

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
| tyre | 512 mm OD, 239 mm wide (PLACEHOLDER) |

## Notes

| Item | Value |
|---|---|
| car | MR001 |
| written | 25-Oct-2026 23:53:56 |
| mass model | 312 kg total, 45.8 % front, CG 263 mm (6 PLACEHOLDER rows) |
| ARB sizing | solid steel U-bar, K_roll = G J / L (track x MR / arm)^2 - PLACEHOLDER arm / motion ratio / length in car.setup.arb*; a hollow bar needs its own J |
| spring preload | spring force at ride = sprung corner load / motion ratio; compression = force / rate; set the preload collar so the ride height holds |

