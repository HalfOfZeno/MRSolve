# MR003 baseline setup sheet r0 (car (d2), 22 Nov 2026)

| Item | Value | Source |
|---|---|---|
| Springs front / rear | 65.7 / 43.8 N/mm (375 / 250 lb/in) | [S] car (d2): front x1.5 package (375 lb/in), rear 250 lb/in |
| Motion ratio (damper/wheel) at ride | 0.888 F05C / 1.016 RR5 | [C] kinematics d2data.m (issued points) |
| Wheel rate front / rear | 51.8 / 45.2 N/mm | [C] k x MR^2 |
| Ride frequency front / rear | 4.25 / 3.34 Hz (tyre 135 N/mm in series) | [C] sprung corner mass from the (d2) mass table |
| Spring roll stiffness front / rear | 706 / 578 N m/deg | [C] k_w t^2 / 2 |
| ARB (scorer optimum) front / rear | 262 / 500 N m/deg (box F 0-700, R 0-500) | [C] fsScoreCar bar search on (d2); bar hardware to size |
| Ride height | front +10 mm over the map reference (floor front true static 45.0 mm, FW r4 low point 80.4 mm); rear at reference (floor rear 45.0 mm); packers at 25 mm wheel travel, all four corners | [S] lead decisions 21 Nov; d2score clearance table |
| Static camber front / rear | -3.03 / -1.58 deg | [S] car (d2) setup |
| Static toe front / rear | 0.00 / 0.00 deg | [S] car (d2) setup |
| Brake bias front | 67.2 % (model); hardware bias hard stop 69 % | [S] car / systems r3 |
| Tyre pressure (hot) | 12 psi hot target, tune 10-14 psi on tyre temperatures | [A] FSAE practice; TTC rounds test FSAE tyres at 8-14 psi. Not modelled in the lap sim |
| Dampers C12/R12 (LS clicks from closed / HS turns from open) | front LS 4 / HS 0.5, rear LS 5 / HS 0.0 (pos-branch basis) | [C] zeta LS 0.675 / HS 0.35 target; dyno curves digitised +-15 % |
| Final drive | 13/52 (4.000); best single ratio uncapped 13/52, capped 13/52 | [C] perf_sweeps.m |
| Wing holes | FW r4 L (28 deg) / RW r3 M (lead pick 22 Nov) | [S] |
| Endurance fuel | 2.89 kg = 3.87 L per 22 km (uncalibrated fuelModelSI) | [C] |

## Event setups (from the final-drive and wing-hole sweeps; effects assumed additive [A])
| Event | Final drive | Wing holes | base s | setup s | dt s | d uncapped pts |
|---|---|---|---|---|---|---|
| accel | 13/52 | FW L / RW H | 3.878 | 3.877 | -0.001 | +0.04 |
| skid | 13/46 | FW H / RW M | 4.767 | 4.758 | -0.009 | +0.84 |
| AX | 13/52 | FW H / RW M | 69.148 | 69.070 | -0.078 | +0.52 |
| EN | 13/50 | FW M / RW M | 66.881 | 66.815 | -0.065 | +1.15 |

Notes: QSS lap sim (no damping, no tyre-pressure or temperature effect); dampers are a starting point for the shaker / track; the fuel model is uncalibrated until MaxxECU logs exist; efficiency points depend on EFmin (not supplied: see efficiency_vs_EFmin.csv).
