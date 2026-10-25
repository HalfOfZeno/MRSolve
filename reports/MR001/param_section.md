## 6. Parameter status: every input and output

Classification used here (the user's scheme), with how it maps to the ledger: **Driven** = designed or optimized by the suite (ledger status `output`); **Derived_True** = taken from a spec sheet, catalogue, rule, tooth count or the team's own decision on a known part; **Derived_Est** = calculated or modelled with engineering confidence (a sweep result, a textbook band, a datasheet plus an estimate); **PLACEHOLDER** = a representative value that must be replaced before it is trusted for a decision. Status as of 25 Oct 2026: 58 Driven, 37 Derived_True, 60 Derived_Est, 17 PLACEHOLDER (172 rows). The PLACEHOLDERs are the tyre model (no R35B data — the whole prior + box), the tyre thermal model (off), the three link / tab / steering stiffnesses (bench measurements), and the engine mass (no published figure). Full table with sources and dates: `reports/MR001/MR001_confirmation.xlsx`.

**What matters most, by group.** Tyres: the ±120-point band — every balance trade is priced through it. Mass: the big four rows (engine, driver, frame, driver position) are 70 % of the CG; the corners set unsprung load transfer. Powertrain: the gear ratios and the restricted curve shape set every corner exit. Chassis envelope: the planes the pickups sit on — move them and the inboard nodes move. Design targets: they *are* the optimizer's definition of optimal. Aero: 25–50 % of the car's weight in the corners that matter; the setup is designed with it. Setup / geometry: outputs — never confirmed by hand.

**Identity** (4 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `tires.identity` | Hoosier 20.0x7.5-13 R35... | Derived_True | team (user, 25 Oct 2026) |
| `powertrain.engine.identity` | Honda CBR600RR 2006 (PC... | Derived_True | team (user, 25 Oct 2026) |
| `setup.damper.model` | Ohlins TTX25 MkII (2015) | Derived_True | team (user, 25 Oct 2026) |
| `steering.rackModel` | Narrco 15T | Derived_True | team (user, 25 Oct 2026) |

**Geometry** (16 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `geometry.hpFront` | (struct) | Driven | DESIGNED (optimizeCorner ranked / optimizeEverything) once the inputs above it are confirmed. The... |
| `geometry.hpRear` | (struct) | Driven | DESIGNED, as the front. |
| `geometry.hpRear.driveshaft.inboardPoint` | [1520 60 155.83] | Driven | designed relative to the engine / diff once the layout stage places them |
| `geometry.wheelbase_m` | 1.55 | Derived_Est | stageDimensions (points within 1 % over 1.525-1.65; shortest wins by mass) + 25 mm margin over V.1.2 |
| `geometry.trackFront_m` | 1.25 | Derived_Est | stageDimensions (widest in the grid: lateral load transfer) |
| `geometry.trackRear_m` | 1.21 | Derived_Est | stageDimensions (rear/front ratio kept 0.967) |
| `geometry.wheelRadius_m` | 0.25583 | Driven | DERIVED in carMR001: unloaded radius - static corner load / vertical rate |
| `geometry.tireSectionWidth_m` | 0.239 | Derived_True | Hoosier 2026 Spec Tire Catalog (metric), item 43167 row |
| `geometry.hpFront.compliance.toePerFy` | 0 | Driven | Elastokinematics (transient solver): toe-OUT change per N of OUTBOARD lateral tyre force, per whe... |
| `geometry.hpFront.compliance.camberPerFy` | 0 | Driven | SAE per-wheel camber change per N of outboard lateral force. A real upright / wishbone gives the ... |
| `geometry.hpRear.compliance.toePerFy` | 0 | Driven | Rear toe compliance is the classic hidden oversteer (< 0) / understeer (> 0) source. |
| `geometry.hpRear.compliance.camberPerFy` | 0 | Driven | Negative for a real linkage (see front). |
| `geometry.rimRadius_m` | 0.1651 | Derived_True | team (user, 25 Oct 2026) |
| `tires.unloadedDiameter_mm` | 523 | Derived_True | Hoosier 2026 Spec Tire Catalog (metric), item 43167 row |
| `tires.treadWidth_mm` | 203 | Derived_True | Hoosier 2026 Spec Tire Catalog (metric), item 43167 row |
| `tires.rimWidth_in` | 8 | Derived_True | Hoosier 2026 Spec Tire Catalog (metric), item 43167 row |

**Mass** (32 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `mass.components(1).mass_kg` | 32 | Driven | frame designed and optimized (tube schedule from the SES sheet once the nodes exist) |
| `mass.components(2).mass_kg` | 58 | PLACEHOLDER | no engine-only figure exists on any Honda spec sheet (2006 release lists bike dry mass 163.7 kg o... |
| `mass.components(3).mass_kg` | 75 | Driven | follows mass.driver_kg (carRederiveTotals) |
| `mass.components(4).mass_kg` | 8 | Driven | tank sized from the Endurance fuel use the suite computes |
| `mass.components(5).mass_kg` | 10 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(6).mass_kg` | 5 | Driven | front wing target set by the aero stage |
| `mass.components(7).mass_kg` | 8 | Driven | rear wing target set by the aero stage |
| `mass.components(8).mass_kg` | 12 | Driven | bodywork / undertray weight target |
| `mass.components(9).mass_kg` | 7 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(10).mass_kg` | 5 | Derived_True | BS Battery BSLi-04/06 datasheet (0.95 kg, 134x65x92 mm, 12 V 4 Ah, 280 CCA) + MaxxECU, harness, d... |
| `mass.components(11).mass_kg` | 4 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(12).mass_kg` | 7 | Derived_Est | Drexler Formula Student LSD (~2.9 kg bare) + sprocket carrier, bearings, mounts estimate |
| `mass.components(13).mass_kg` | 3 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(14).mass_kg` | 2 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(15).mass_kg` | 8 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(16).mass_kg` | 18 | Derived_Est | team (user, 25 Oct 2026) |
| `mass.components(17).mass_kg` | 12.5 | Derived_Est | estimate for a 13 in corner: tyre 5.44 (Hoosier) + rim ~4 + upright/hub/bearings/disc/caliper ~3 |
| `mass.components(18).mass_kg` | 12.5 | Derived_Est | estimate for a 13 in corner: tyre 5.44 (Hoosier) + rim ~4 + upright/hub/bearings/disc/caliper ~3 |
| `mass.components(19).mass_kg` | 12.5 | Derived_Est | estimate for a 13 in corner: tyre 5.44 (Hoosier) + rim ~4 + upright/hub/bearings/disc/caliper ~3 |
| `mass.components(20).mass_kg` | 12.5 | Derived_Est | estimate for a 13 in corner: tyre 5.44 (Hoosier) + rim ~4 + upright/hub/bearings/disc/caliper ~3 |
| `mass.car_kg` | 237 | Driven | DERIVED from the component table (Mass page) while mass.useComponents = 1; editing it here switch... |
| `mass.driver_kg` | 75 | Derived_True | team (user, 25 Oct 2026) |
| `mass.frontFraction` | 0.45822 | Driven | DERIVED from the component CGs while mass.useComponents = 1 (editing switches the table off). Int... |
| `mass.cgHeight_m` | 0.26314 | Driven | DERIVED from the component table (editing switches it off). Lower is always faster; IN.11.2.2 til... |
| `mass.unsprungPerCorner_kg` | 12.5 | Driven | DERIVED: mean of the four wheel-assembly rows (editing switches the table off). Enters the 3-term... |
| `mass.unsprungCgHeight_m` | 0.25583 | Driven | DERIVED from the wheel-assembly rows (~ wheel centre). |
| `mass.Izz_kgm2` | 102.13 | Driven | DERIVED: parallel-axis sum of the component table about the CG (editing switches the table off). ... |
| `mass.Ixx_kgm2` | 23.122 | Driven | DERIVED from the sprung rows about the sprung CG (transient model). |
| `mass.Iyy_kgm2` | 62.195 | Driven | DERIVED from the sprung rows about the sprung CG (transient model). |
| `mass.wheelInertia_kgm2` | 0.2 | Driven | DERIVED: the wheel-assembly rows' own Iyy. Adds I/r^2 of equivalent mass per wheel to the longitu... |
| `mass.useComponents` | 1 | Derived_True | the component table is the mass model |
| `tires.mass_kg` | 5.4431 | Derived_True | Hoosier 2026 Spec Tire Catalog (metric), item 43167 row |

**Powertrain** (24 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `powertrain.engine.dynoCsv` | powertrain/engine/cbr60... | Derived_True | team (user, 25 Oct 2026) |
| `powertrain.driveline.primary_reduction` | 2.1111 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(1)` | 2.6667 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(2)` | 1.9375 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(3)` | 1.6111 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(4)` | 1.4091 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(5)` | 1.2609 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.driveline.gear_ratios(6)` | 1.1667 | Derived_True | APE Race Parts 2005 CBR600RR spec sheet (tooth counts) + Guhl Motors 2003-2006 gear chart; both a... |
| `powertrain.engine.redline_rpm` | 15300 | Derived_True | Guhl Motors 2003-2006 chart: stock rev limit 15300 rpm (APE: 15000) |
| `powertrain.engine.launch_rpm` | 9500 | Driven | team (user, 25 Oct 2026) |
| `powertrain.driveline.final_drive` | 4 | Driven | DESIGNED by optimizeDriveline (sprocket pair) |
| `powertrain.engine.restrictor_d_mm` | 20 | Derived_True | IC.2.4.3.a (gasoline) - rule |
| `powertrain.engine.beta` | 0.86 | Derived_Est | team (user, 25 Oct 2026) |
| `powertrain.engine.restrictor_Cd` | 0.97 | Derived_Est | team (user, 25 Oct 2026) |
| `powertrain.engine.eta_rec` | 0.85 | Derived_Est | team (user, 25 Oct 2026) |
| `powertrain.engine.pulse_factor` | 0.92 | Derived_Est | team (user, 25 Oct 2026) |
| `powertrain.driveline.diff_torque_bias_ratio` | 2.5 | Derived_Est | Drexler M-Diff Formula Student (V2/V3), default ramps as delivered (commonly 45 deg drive / 60 de... |
| `powertrain.driveline.frontSprocketTeeth` | 13 | Driven | With the rear teeth: the chain final drive (powertrain/optimizeDriveline.m picks the pair; drivel... |
| `powertrain.driveline.rearSprocketTeeth` | 52 | Driven |  |
| `powertrain.driveline.chainPitch_mm` | 15.875 | Derived_True | team (user, 25 Oct 2026) |
| `powertrain.driveline.chainCentreTarget_mm` | 400 | Driven | team (user, 25 Oct 2026) |
| `powertrain.driveline.shift_cut_s` | 0.05 | Derived_True | team (user, 25 Oct 2026) |
| `powertrain.driveline.driveline_efficiency` | 0.92 | Derived_Est | engineering estimate: primary gear mesh 0.98 x gearbox pair 0.97 x 520 chain 0.96-0.98 x bearings... |

**Tires** (14 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `tires.pDy1` | 1.5 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.pDy2` | -0.35 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.pDx1` | 1.62 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.pDx2` | -0.3 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.pKy1` | 33 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.pVy3` | -3.3 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.Fz0` | 1000 | PLACEHOLDER | tires/tire_params_prior.m: Hoosier-class slick prior with its uncertainty box (no TTC data for R35B) |
| `tires.verticalRate_Npmm` | 135 | Derived_True | Hoosier spring-rate data, 20.0x7.5-13 (43167) R20 on a 7 in rim, preload 0 |
| `tires.rollingResistanceCoeff` | 0.015 | Derived_Est | bias racing slick on asphalt, typical 0.012-0.02 |
| `tires.thermal.optimum_C` | 75 | PLACEHOLDER | thermal model OFF by default; placeholders until tyre temperature data exists |
| `tires.thermal.width_C` | 40 | PLACEHOLDER | thermal model OFF by default; placeholders until tyre temperature data exists |
| `tires.thermal.gripLoss` | 0.2 | PLACEHOLDER | thermal model OFF by default; placeholders until tyre temperature data exists |
| `tires.thermal.heatCapacity_JpK` | 2500 | PLACEHOLDER | thermal model OFF by default; placeholders until tyre temperature data exists |
| `tires.thermal.convection0_WpK` | 15 | PLACEHOLDER | thermal model OFF by default; placeholders until tyre temperature data exists |

**Chassis** (12 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `chassis.frontHoopX_mm` | 400 | Derived_True | derived 25 Oct 2026 (rules + ergonomics, see carMR001 header) |
| `chassis.mainHoopX_mm` | 1120 | Derived_True | derived 25 Oct 2026 (rules + ergonomics, see carMR001 header) |
| `chassis.sideHalfWidth_mm` | 200 | Derived_True | derived 25 Oct 2026 (rules + ergonomics, see carMR001 header) |
| `chassis.lowerSISHeight_mm` | 75 | Derived_True | V.1.4.2 (<= 90, should be <= 75) - team: keep |
| `chassis.sisHeight_mm` | 345 | Derived_Est | team: keep |
| `chassis.pickupStandoff_mm(1)` | 15 | Derived_True | typical FSAE tab + 5/16 in rod end (team: assume typical) |
| `chassis.pickupStandoff_mm(2)` | 40 | Derived_True | typical FSAE tab + 5/16 in rod end (team: assume typical) |
| `chassis.massPerStiffness_kgPerNmDeg` | 0.004 | Derived_Est | Deakin 2000 / engrxiv FSAE frame FEA (2268 N m/deg at 35.5 kg) |
| `chassis.torsionalStiffness_NmPerDeg` | Inf | Driven | inf = rigid (today). A chassis in series with the axle roll stiffnesses pulls the elastic lateral... |
| `chassis.sideHalfWidthRear_mm` | 280 | Derived_True | derived 25 Oct 2026 (rules + ergonomics, see carMR001 header) |
| `chassis.cvMaxAngle_deg` | 22 | Derived_Est | team: keep |
| `chassis.actuationBoxFront_mm` | [-100 350;30 180;75 420] | Derived_Est | derived 25 Oct 2026: run2 put the rack 217 mm ahead of the axle and the front rocker at Z 490 ahe... |

**Steering** (12 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `steering.rackTravel_mm` | 105.46 | Driven | Narrco 15T: 87.88 mm per handwheel turn; 1.2 turns lock-to-lock (24 Oct 2026 decision, FSAE pract... |
| `steering.steerOuterDegPerG` | 16.667 | Driven | illustrative target only - unused by the design stages |
| `steering.rackMmPerTurn` | 87.88 | Derived_True | Narrco 15T (team-confirmed rack) |
| `steering.wheelDiameter_mm` | 254 | Derived_Est | V.3.3.4 near-circular; 250-260 mm typical FSAE |
| `steering.wheelCentre_mm(1)` | 585 | Derived_True | derived 25 Oct 2026 (rules + ergonomics, see carMR001 header) |
| `steering.wheelCentre_mm(3)` | 620 | Derived_Est | team: keep |
| `steering.efficiency` | 0.85 | Derived_Est | team: keep |
| `steering.freePlay_deg` | 3 | Derived_True | team: keep |
| `steering.rackAheadOfFrontHoop` | 1 | Derived_True | team: yes |
| `steering.stiffness_NmPerDeg` | 40 | PLACEHOLDER | PLACEHOLDER; measure the column + rack wind-up with the wheels clamped |
| `steering.rackXRange_mm(1)` | -120 | Derived_Est | derived 25 Oct 2026: run2 put the rack 217 mm ahead of the axle and the front rocker at Z 490 ahe... |
| `steering.rackXRange_mm(2)` | 80 | Derived_Est | derived 25 Oct 2026: run2 put the rack 217 mm ahead of the axle and the front rocker at Z 490 ahe... |

**Brakes** (5 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `brakes.pedalForceMax_N` | 668 | Derived_Est | ergonomics: ~150 lbf max comfortable braking effort (T.3.1.2.c lock margins use it) |
| `brakes.pedalRatio` | 5 | Driven | DESIGNED by the brakes stage (optimizeEverything) with the MC bore |
| `brakes.MCBore_in` | 0.7 | Driven | DESIGNED by the brakes stage with the pedal ratio |
| `brakes.padMu` | 0.45 | Derived_Est | Wilwood BP-10/PolyMatrix class pad on steel/cast iron, warm |
| `brakes.rotorDiam_in` | 10 | Derived_Est | team 25 Oct 2026: Wilwood calipers (GP200 in the brake model); a 254 mm rotor fits a 13 in rim (b... |

**Structure** (9 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `structure.safetyFactor` | 2 | Derived_Est | typical FSAE suspension member SF 1.5-3 on yield + Euler buckling (structure/sizeTubes.m) |
| `structure.loadFactors.bumpG` | 3 | Derived_Est | structure load cases: keep the suite defaults (3 g bump, curb strike, lap-sim peaks x margin) |
| `structure.loadFactors.curbVerticalG` | 3 | Derived_Est | structure load cases: keep the suite defaults (3 g bump, curb strike, lap-sim peaks x margin) |
| `structure.loadFactors.curbLateralG` | 2 | Derived_Est | structure load cases: keep the suite defaults (3 g bump, curb strike, lap-sim peaks x margin) |
| `structure.loadFactors.ggvMargin` | 1 | Derived_Est | structure load cases: keep the suite defaults (3 g bump, curb strike, lap-sim peaks x margin) |
| `structure.bucklingK` | 1 | Derived_Est | structure load cases: keep the suite defaults (3 g bump, curb strike, lap-sim peaks x margin) |
| `structure.compliance.rodEndStiffness_Npmm` | 25000 | PLACEHOLDER | PLACEHOLDER stiffness; measure on a bench (load a tab / rod end, dial gauge) - sets the derived c... |
| `structure.compliance.pickupStiffness_Npmm` | 15000 | PLACEHOLDER | PLACEHOLDER stiffness; measure on a bench (load a tab / rod end, dial gauge) - sets the derived c... |
| `structure.compliance.uprightStiffness_Npmm` | 40000 | PLACEHOLDER | PLACEHOLDER until the upright is designed (FEA stiffness at the ball joints) |

**Setup** (15 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `setup.springRateFront_Npmm` | 26.3 | Driven | Ohlins catalog 150-650 lb/in (26.3-113.8 N/mm). Derived from a 2.5 Hz ride-frequency target. |
| `setup.springRateRear_Npmm` | 52.5 | Driven | Derived from a 2.8 Hz target (300 lb/in step). |
| `setup.arbFront_NmPerDeg` | 130 | Driven | Closes the roll-stiffness gap to the 54-58 % front target band. |
| `setup.arbRear_NmPerDeg` | 0 | Driven |  |
| `setup.arbArm_mm` | 100 | Driven | ARB hardware DESIGNED after the setup stage sizes the roll stiffness (report/setupSheet.m) |
| `setup.arbBarLength_mm` | 500 | Driven | ARB hardware DESIGNED after the setup stage sizes the roll stiffness (report/setupSheet.m) |
| `setup.arbMotionRatio` | 1 | Driven | ARB hardware DESIGNED after the setup stage sizes the roll stiffness (report/setupSheet.m) |
| `setup.staticCamberFront_deg` | -1.5 | Driven | SAE sign: negative = top of tyre inboard. Roll-compensated for -1 deg dynamic camber at 1.5 g. |
| `setup.staticCamberRear_deg` | -1.5 | Driven |  |
| `setup.staticToeFront_deg` | 0 | Driven | setup variable (toe-out ~0-0.1 deg per wheel typical); set at the track |
| `setup.staticToeRear_deg` | 0 | Driven | setup variable (toe-in ~0.1 deg); set at the track |
| `setup.brakeBiasFront` | 0.65 | Driven | Fraction of brake force at the front. QSS optimum ~0.73 but no trail-braking stability in the QSS... |
| `setup.rideHeightCompressionFrac` | 0.35 | Derived_Est | damper stroke used at ride height: 30-40 % (Ohlins TTX25 57 mm stroke) - the actuation stage desi... |
| `setup.damper.LSClicksFromClosed` | 10 | Driven | DESIGNED by the dampers stage (tuneDampers) |
| `setup.damper.HSTurnsFromOpen` | 2 | Driven | DESIGNED by the dampers stage |

**Design** (12 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `design.apexAngleRange_deg(1)` | 55 | Derived_Est | 24 Oct compliance finding: narrow apex -> large leg loads; structural stiffness wants the upper band |
| `design.apexAngleRange_deg(2)` | 70 | Derived_Est | same |
| `design.maxPivotInclination_deg` | 15 | Derived_Est | team: performance/structural - keep (anti-dive/squat freedom) |
| `design.kingpinLengthMin_mm` | 150 | Derived_Est | team: keep (upright stiffness) |
| `design.maxHeaveCamber_deg` | 1 | Derived_Est | design target: camber change over 25 mm of heave guards braking / aero camber (Smith ch. 2) |
| `design.minGroundClearance_mm` | 25 | Derived_Est | V.1.4.1 (no number in the rule): 25 mm at the lowest suspension point over the travel, with the l... |
| `design.tyreClearance_mm` | 5 | Derived_Est | team: keep |
| `design.rideFreqTarget_Hz(1)` | 3 | Derived_Est | aero-car platform: FSAE aero cars 2.8-3.5 Hz (Smith ch. 4; Milliken ch. 16) |
| `design.rideFreqTarget_Hz(2)` | 3.2 | Derived_Est | rear 5-10 % above the front for flat ride (Smith ch. 4) |
| `design.rollGradientTarget_degPerG` | 0.8 | Derived_Est | Milliken: race cars 0.5-1.0 deg/g; aero platform favours the low end |
| `design.travelDesign_mm(1)` | -30 | Derived_Est | V.3.1.1: >= 50 mm usable (25 jounce / 25 rebound); 30/30 design gives margin |
| `design.travelDesign_mm(2)` | 30 | Derived_Est | V.3.1.1 |

**Aero** (8 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `aero.CL` | 4.55 | Derived_Est | designAero 24 Oct 2026 (reports/design_2026-10-24/aero_design.mat): T.7 box target, tyre-box robust |
| `aero.CD` | 1.85 | Derived_Est | designAero 24 Oct 2026 (reports/design_2026-10-24/aero_design.mat): T.7 box target, tyre-box robust |
| `aero.CoP_front_frac` | 0.35 | Derived_Est | designAero 24 Oct 2026 (reports/design_2026-10-24/aero_design.mat): T.7 box target, tyre-box robust |
| `aero.pitch_sensitivity_CL_per_g` | 0 | Driven | needs the aero map (gap 6) |
| `aero.rideHeightFront_mm` | 35 | Driven | DESIGNED (aero stage) once a map exists |
| `aero.rideHeightRear_mm` | 45 | Driven | DESIGNED |
| `aero.rearWing.angle_deg` | 8 | Driven | aero stage |
| `aero.map.enabled` | 1 | Driven | flat map until CFD |

**Driver** (4 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `driver.skill` | 1 | Derived_Est | reference: the perfect QSS driver (every stored number); use 0.95 to see a good amateur |
| `driver.previewTime_s` | 0.25 | Derived_Est | transient driver model default - keep |
| `driver.steerRateMax_degps` | 1000 | Derived_Est | human peak ~1000 deg/s - keep |
| `driver.reactionDelay_s` | 0.04 | Derived_Est | keep |

**Numerics** (6 rows)

| Parameter | Current | Class | Source / relevance |
|---|---|---|---|
| `ref.latAccel_g` | 1.5 | Driven | Condition for the whole-car cornering view and static-camber derivation. |
| `sim.n_loops` | 3 | Driven |  |
| `sim.mesh_m` | 1 | Driven | Lap time is mesh-converged to <0.1 % at 1 m. |
| `sim.racingLine.enabled` | 0 | Driven | 1: Autocross / Endurance run on the optimal line inside the lane (lapsim/computeRacingLine.m) ins... |
| `sim.racingLine.margin_m` | 1.0545 | Driven | Distance the CG path keeps from each cone line: 0.3 m + half the car's overall width (the point m... |
| `sim.racingLine.maxIter` | 3 | Driven | Path solves in the 'time' method (min-curvature start, then speed-weighted re-solves). method 'cu... |
