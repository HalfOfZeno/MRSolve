# FSAE SimSuite progress report - baseline car (v6)
Generated 05-Oct-2026 23:17:13 by FSAE_SimSuite (Formula SAE Rules 2027 V1.0). Every number below is computed from `car/carDefault.m` + edits; source tags: REAL / DERIVED / TARGET / PLACEHOLDER / FIXED.

## 1. Vehicle parameters

| Parameter | Value | Units | Source |
|---|---|---|---|
| Wheelbase | 1.535 | m | FIXED |
| Track, front | 1.22 | m | FIXED |
| Track, rear | 1.18 | m | FIXED |
| Tyre loaded radius | 0.2286 | m | PLACEHOLDER |
| Tyre section width | 0.19 | m | PLACEHOLDER |
| Car mass (no driver) | 225.00 | kg | TARGET |
| Driver mass | 75.00 | kg | PLACEHOLDER |
| Static front weight fraction | 0.45 | - | TARGET |
| CG height | 0.26 | m | TARGET |
| Unsprung mass per corner | 9 | kg | PLACEHOLDER |
| Unsprung CG height | 0.2286 | m | PLACEHOLDER |
| Yaw inertia Izz | 110.00 | kg m^2 | PLACEHOLDER |
| Roll inertia Ixx (sprung) | 35.00 | kg m^2 | PLACEHOLDER |
| Pitch inertia Iyy (sprung) | 100.00 | kg m^2 | PLACEHOLDER |
| Wheel assembly spin inertia | 0.2 | kg m^2 | PLACEHOLDER |
| Spring rate, front | 26.30 | N/mm | DERIVED |
| Spring rate, rear | 52.50 | N/mm | DERIVED |
| Anti-roll bar, front | 130.00 | N m/deg | DERIVED |
| Anti-roll bar, rear | 0 | N m/deg | DERIVED |
| Static camber, front | -1.5 | deg | DERIVED |
| Static camber, rear | -1.5 | deg | DERIVED |
| Static toe, front (per wheel) | 0 | deg | TARGET |
| Static toe, rear (per wheel) | 0 | deg | TARGET |
| Brake bias, front | 0.65 | - | TARGET |
| Damper compression at ride | 0.35 | - | PLACEHOLDER |
| Damper low-speed clicks | 10.00 | clicks | REAL |
| Damper high-speed turns | 2 | turns | REAL |
| Tyre peak lateral mu at Fz0 | 1.75 | - | PLACEHOLDER |
| Tyre lateral load sensitivity | -0.35 | - | PLACEHOLDER |
| Tyre peak longitudinal mu at Fz0 | 1.85 | - | PLACEHOLDER |
| Tyre longitudinal load sensitivity | -0.3 | - | PLACEHOLDER |
| Tyre cornering stiffness factor | 33.00 | - | PLACEHOLDER |
| Tyre camber thrust coefficient | -3.3 | 1/rad | PLACEHOLDER |
| Tyre nominal load | 1000 | N | PLACEHOLDER |
| Tyre vertical rate | 140.00 | N/mm | PLACEHOLDER |
| Rolling resistance coefficient | 0.015 | - | PLACEHOLDER |
| Tyre optimum temperature | 75.00 | C | PLACEHOLDER |
| Tyre grip bell half-width | 40.00 | C | PLACEHOLDER |
| Tyre grip loss at +- width | 0.2 | - | PLACEHOLDER |
| Tyre thermal mass | 2500 | J/K | PLACEHOLDER |
| Tyre cooling at rest | 15.00 | W/K | PLACEHOLDER |
| Front compliance toe per outboard force | 0 | deg/N | PLACEHOLDER |
| Front compliance camber per outboard force | 0 | deg/N | PLACEHOLDER |
| Rear compliance toe per outboard force | 0 | deg/N | PLACEHOLDER |
| Rear compliance camber per outboard force | 0 | deg/N | PLACEHOLDER |
| Aero CL*A | 2.2 | m^2 | PLACEHOLDER |
| Aero CD*A | 1 | m^2 | PLACEHOLDER |
| Centre of pressure, front share | 0.45 | - | PLACEHOLDER |
| CL pitch sensitivity | 0 | 1/g | PLACEHOLDER |
| Restrictor diameter | 20.00 | mm | FIXED |
| Breathing factor beta | 0.86 | - | REAL |
| Restrictor discharge coefficient | 0.97 | - | PLACEHOLDER |
| Diffuser pressure recovery | 0.85 | - | PLACEHOLDER |
| Pulsating-flow factor | 0.92 | - | PLACEHOLDER |
| Final drive ratio | 4 | - | PLACEHOLDER |
| Differential torque bias ratio | 3 | - | PLACEHOLDER |
| Gearshift torque cut | 0.08 | s | PLACEHOLDER |
| Driveline efficiency | 0.9 | - | PLACEHOLDER |
| Max pedal force | 668.00 | N | PLACEHOLDER |
| Pedal ratio | 5 | - | PLACEHOLDER |
| Master cylinder bore | 0.7 | in | PLACEHOLDER |
| Pad friction coefficient | 0.45 | - | PLACEHOLDER |
| Rotor diameter | 10.00 | in | PLACEHOLDER |
| Rack travel, lock to lock | 80.00 | mm | PLACEHOLDER |
| Target outer steer per g | 16.67 | deg/g | PLACEHOLDER |
| Front hoop X | 50.00 | mm | PLACEHOLDER |
| Main hoop X | 1350 | mm | PLACEHOLDER |
| Side structure half-width | 280.00 | mm | PLACEHOLDER |
| Lower SIS height above ground | 75.00 | mm | PLACEHOLDER |
| Reference lateral g | 1.5 | g | REAL |
| Closed-track solver passes | 3 | - | REAL |
| Track mesh | 1 | m | REAL |

50 of 72 parameters are still PLACEHOLDER values - the numbers that depend on them are only as good as those guesses.

## 2. Derived suspension kinematics vs target bands

| Quantity | Front | Rear | Target (front / rear) |
|---|---|---|---|
| Roll-centre height at ride [mm] | 19.30 | 54.35 | 25-50 / 50-75 |
| Camber gain near ride [deg/mm] | -0.06647 | -0.06843 | -0.04 +- 0.02 |
| Bump steer, worst over +-25 mm [deg/mm] | -0.1525 | 0.05309 | |x| < 0.02 |
| Motion ratio at ride | -0.8043 | -0.6573 | 0.9-1.3 |
| Wheel rate [N/mm] | 17.01 | 22.68 | - |
| Ride frequency [Hz] | 2.543 | 2.61 | - |
| Usable travel [mm] | 71.43 | 82.94 | >= 50 (V.3.1.1) |
| Anti-dive / anti-squat [%] | 26.83 | 22.36 | 20-30 / 15-25 |
| Front roll-stiffness share [%] | 56.01 | - | 54-58 |
| Roll gradient [deg/g] | 0.932 | - | - |
| Max outer steer within rack travel [deg] | 8.867 | - | >= 22 (D.11.1.1.d hairpin) |
| Link-to-tyre clearance [mm] | 11.97 | 22.18 | > 0 |

![Kinematics dashboard](kinematics.png)

## 3. Dynamic events (quasi-steady-state solver)

| Event | Time [s] | Top speed [km/h] | Score |
|---|---|---|---|
| Acceleration (D.9) | 3.647 | 113.2 | n/a (no benchmark Tmin) |
| Skidpad (D.10) | 4.355 | 43.6 | n/a (no benchmark Tmin) |
| Autocross (D.11) | 62.782 | 76.3 | n/a (no benchmark Tmin) |
| Endurance lap (D.12) | 65.467 | 91.0 | n/a (no benchmark Tmin) |
| Endurance total | 1505.7 (23 laps) | | |
| Efficiency | 0.178 L/lap | 0.410 kg CO2/lap | - |

![Autocross speed map](track_map.png)

![G-G on the envelope](gg.png)

## 4. Rules check (Formula SAE Rules 2027 V1.0)

**All 13 gated rules PASS.** 13 design screens (CHECK rows) below are advisory.

| Status | Rule | Check | Value | Limit | Note |
|---|---|---|---|---|---|
| PASS | V.1.2 | Wheelbase | 1535 | 1525 | mm, must be >= |
| PASS | V.1.3.2 | Track ratio (smaller/larger) | 96.72 | 75.00 | %, must be >= |
| PASS | V.1.3.1 / IN.11.2.2 | CG height vs 60-deg tilt test (rigid-body pivot about the downhill contact line) | 260.00 | 340.64 | mm, must be <= |
| PASS | V.3.1.1 | Front usable wheel travel (stroke-limited) | 71.43 | 50.00 | mm, must be >= |
| PASS | V.3.1.1 | Rear usable wheel travel (stroke-limited) | 82.94 | 50.00 | mm, must be >= |
| PASS | V.3.1.1 | Front damper compresses in bump (dL_damper/dz_wheel at ride; engineering reading of "fully operational suspension") | -0.8043 | 0 | must be < |
| PASS | V.3.1.1 | Rear damper compresses in bump (dL_damper/dz_wheel at ride; engineering reading of "fully operational suspension") | -0.6573 | 0 | must be < |
| PASS | V.1.4.2 | Lower Side Impact Structure height above ground (chassis input) | 75.00 | 90.00 | mm, must be <= (should be <= 75) |
| PASS | packaging | Lowest suspension-linkage point (ground-strike/packaging check for the LINKAGE itself - NOT a V.1.4.2 compliance check, see header) | 70.94 | 25.00 | mm above the (moving) ground, informal target >= |
| PASS | V.4.1 | Wheel (rim) diameter | 254.00 | 203.20 | mm, must be >= |
| PASS | IC.1.1.1.b | Engine displacement | 599.00 | 710.00 | cc, must be <= |
| PASS | IC.2.4.3.a | Restrictor diameter (gasoline) | 20.00 | 20.00 | mm, must be <= |
| PASS | T.3.1.2.c | Front brake hardware lock margin at max pedal force | 59.81 | 0 | %, must be >= (hardware force over tyre capacity) |
| PASS | T.3.1.2.c | Rear brake hardware lock margin at max pedal force | 103.45 | 0 | %, must be >= |
| PASS | F.6.4.4 / F.7.5 (screen) | Side-impact keep-out clearance, worst fixed pickup (front tie-rod inner) | 0.7246 | 0 | mm outside the zone, want >= |
| PASS | packaging | Front link-to-tyre clearance (pushrod) | 11.97 | 0 | mm centreline-to-tyre, want > |
| PASS | packaging | Rear link-to-tyre clearance (pushrod) | 22.18 | 0 | mm centreline-to-tyre, want > |
| CHECK | D.11.1.1.d (design) | Max outer-wheel steer within the rack travel vs a 9 m hairpin | 8.867 | 22.07 | deg, want >= (kinematic, no slip angles) |
| PASS | D.11.1.1 | Autocross average speed (illustrative layout) | 47.69 | 48.00 | km/h, design target 40-48 |
| PASS | D.12.2.2 | Endurance average speed (illustrative layout) | 54.34 | 57.00 | km/h, design target 48-57 |

## 5. Transient stability (7-DOF two-track model)

| Metric | Value | Unit | Verdict |
|---|---|---|---|
| Understeer gradient @ 10 m/s | -1.952 | deg/g | oversteer |
| Trimmed lateral limit @ 10 m/s | 1.574 | g | front-limited (push) |
| Static stability dN/dbeta @ 10 m/s | 2085 | N m/deg | statically stable |
| Understeer gradient @ 15 m/s | -2.058 | deg/g | oversteer |
| Trimmed lateral limit @ 15 m/s | 1.752 | g | front-limited (push) |
| Static stability dN/dbeta @ 15 m/s | 631.75 | N m/deg | statically stable |
| Understeer gradient @ 20 m/s | -2.165 | deg/g | oversteer |
| Trimmed lateral limit @ 20 m/s | 1.893 | g | front-limited (push) |
| Static stability dN/dbeta @ 20 m/s | -2.031 | N m/deg | STATICALLY UNSTABLE |
| Step steer 0.7 deg @ 15 m/s: yaw-rate overshoot | 0.2638 | % | sluggish: slow yaw-rate response |
| response time (50 % steer -> 90 % yaw rate) | 0.6149 | s |  |
| equivalent damping ratio | 0.8839 | - |  |
| Step steer 2.8 deg (1.20 g): yaw-rate overshoot | 0.2012 | % | sluggish: slow yaw-rate response |
| peak sideslip | 1.017 | deg |  |
| rear grip margin | 40.20 | % |  |
| Slalom 9.14 m @ 12 m/s: yaw-rate lag | 17.62 | deg | clean (max path error 0.43 m, yaw lag 18 deg) |
| peak sideslip | 0.8772 | deg |  |
| sideslip growth (last/first gate) | 0.9609 | x |  |
| peak steer | 9.445 | deg | EXCEEDS rack limit 8.9 deg |
| Trail-brake entry R = 12 m: braking overlap | 9.483 | m | oversteer entry: 26 % yaw-rate overshoot, 3.2 deg sideslip |
| yaw-rate overshoot | 25.84 | % |  |
| peak sideslip | 3.165 | deg |  |
| rear grip margin | 1.455 | % |  |
| inner-rear minimum load | 268.44 | N |  |

**Findings**

- Oversteer in the linear range (K = -2.1 deg/g): the yaw mode goes neutrally stable near 20 m/s (critical speed). Check the bump-steer (toe vs travel) curves first - roll steer is the usual cause.
- Statically unstable at the origin at one or more speeds: dN/dbeta <= 0 - the car diverges without driver correction.
- The 9.14 m slalom at 12 m/s needs 9.4 deg of steer; the rack reaches 8.9 deg (D.11.1.1.e spacing).
- Trail-braking entry: 26 % yaw-rate overshoot with 3.2 deg sideslip - the rear loses combined-slip grip under braking (brake bias 0.65 front, anti-dive 27 %).

![Yaw-moment diagram](yaw_moment_diagram.png)

![Slalom](slalom.png)

![Trail-braking entry](trail_brake.png)

## 6. Sensitivity (one factor at a time, +-10 %, Autocross)

| Parameter | -10 % [s] | +10 % [s] | Impact [s] |
|---|---|---|---|
| Tyre peak lateral mu at Fz0 | +2.615 | -2.286 | 2.615 |
| Car mass (no driver) | -0.755 | +0.729 | 0.755 |
| CG height | -0.403 | +0.428 | 0.428 |
| Static front weight fraction | +0.232 | -0.032 | 0.232 |
| Brake bias, front | +0.150 | -0.156 | 0.156 |
| Aero CL*A | +0.147 | -0.146 | 0.147 |
| Spring rate, front | +0.086 | -0.079 | 0.086 |
| Anti-roll bar, front | +0.050 | -0.047 | 0.050 |
| Final drive ratio | -0.016 | +0.002 | 0.016 |
| Static camber, front | +0.003 | -0.003 | 0.003 |

![Tornado](tornado.png)

