# Setup sheet - MR001
26-Oct-2026 02:16:27

## Springs

| Axle | Rate_Npmm | Catalogue_lbin | CatalogueRate_Npmm | MotionRatio | WheelRate_Npmm | RideFreq_Hz | SprungCornerLoad_N | SpringForceAtRide_N | CompressionAtRide_mm | DamperLengthAtRide_mm |
|---|---|---|---|---|---|---|---|---|---|---|
| front | 43.78 | 250 | 43.78 | 0.8841 | 34.22 | 3.394 | 578.6 | 654.5 | 14.95 | 180.4 |
| rear | 43.78 | 250 | 43.78 | 0.9857 | 42.54 | 3.398 | 706.5 | 716.7 | 16.37 | 179.6 |

## AntiRollBars

| Axle | K_at_wheels_NmPerDeg | BarTorsion_NmPerRad | SolidBarDiameter_mm | Arm_mm | LinkMotionRatio | Track_mm | BarLength_mm | TotalRollStiffness_NmPerDeg | RollShare_pct |
|---|---|---|---|---|---|---|---|---|---|
| front | 691.1 | 253.4 | 11.27 | 100 | 1 | 1250 | 500 | 1158 | 60.46 |
| rear | 213.5 | 83.55 | 8.54 | 100 | 1 | 1210 | 500 | 757 | 39.54 |

## Dampers

| Axle | Damper | LS_clicks_from_closed | HS_turns_from_open | LengthAtRide_mm | UsableBump_mm | UsableDroop_mm | Stroke_mm |
|---|---|---|---|---|---|---|---|
| front | Ohlins TTX25 MkII (2015) | 10 | 2 | 180.4 | 40.27 | 22.67 | 57 |
| rear | Ohlins TTX25 MkII (2015) | 10 | 2 | 179.6 | 36.49 | 20.38 | 57 |

## Alignment

| Axle | StaticCamber_deg | StaticToe_deg_perWheel_toeOutPos | Caster_deg | KPI_deg | RideHeight_mm | RollCentre_mm |
|---|---|---|---|---|---|---|
| front | -3.031 | 0 | 5.584 | 8.016 | 35 | 2.087 |
| rear | -1.582 | 0 | 6.543 | 5.117 | 45 | 7.997 |

## Brakes

| Item | Value |
|---|---|
| brake bias front | 0.672 |
| balance bar front share | 0.672 |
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
| written | 26-Oct-2026 02:16:26 |
| mass model | 312 kg total, 45.8 % front, CG 263 mm (6 PLACEHOLDER rows) |
| ARB sizing | solid steel U-bar, K_roll = G J / L (track x MR / arm)^2 - PLACEHOLDER arm / motion ratio / length in car.setup.arb*; a hollow bar needs its own J |
| spring preload | spring force at ride = sprung corner load / motion ratio; compression = force / rate; set the preload collar so the ride height holds |

