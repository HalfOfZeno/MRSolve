# MRSolve deviation ledger

Every change that moves a number away from the frozen legacy chain (tag `refactor-baseline`, legacy score
**368.266106** FS points for MR002F on the legacy-FSG26 context) gets one entry here: what changed, why (source),
the score effect, and how the legacy path is kept bit-for-bit. Refactor-only steps must reproduce the legacy numbers
exactly; corrections may move them, but only through an entry in this file (plan v2, "Naming, lineage and revisions").

Fidelities: `legacy` = the frozen chain (never moves); `qss` = the MRSolve scorer (moves with each correction).
Context for `qss` numbers below: `FS2027_ctx_v2` (FSAA 2026 CV Tmin and Pmax), hash `d27a56708b74ac21`.

| id | date | change | legacy | qss (uncapped / capped) | status |
|---|---|---|---|---|---|
| L-2026-11-14-mmmDiff | 14-15 Nov | Differential in the MMM (mmdDiffYawMoment) | 368.266106 (switched off) | 665.828 -> 665.384 / 575 -> 575 | logged |
| L-S5-flatMap | 15 Nov | Flat placeholder aero map no longer overrides the car's aero (code) | unchanged | unchanged (665.384 / 575) | logged |
| L-S5-cfdFactor | 15 Nov | CFD-to-track downforce factor 0.80 (MR002G) | n/a (MR002F frozen) | 665.384 -> 641.939 / 575 -> 575 | logged |
| L-S5-torsion | 15 Nov | Frame torsion 2302 -> 749 N m/deg (MR002G) | n/a | 641.939 -> 639.798 / 575 | logged |
| L-S5-unsprung | 15 Nov | Built-up unsprung mass, +4.2 kg net (MR002G) | n/a | 639.798 -> 630.212 / 575 -> 572.877 | logged |
| L-S5-driver | 15 Nov | Driver skill 0.95 (MR002G) | n/a | 630.212 -> 579.698 / 572.877 -> 559.215 | logged |
| L-S5-tyreGrip | 15 Nov | Tyre grip distribution as MR002G data: muY x prior truncnormal 1.00 sd 0.06 on [0.85 1.08], HELD at nominal (active false) until the TTC data | unchanged (nominal) | unchanged (559.215 capped) | logged |
| L-S5-trimRobust | 15 Nov | Trim-limit search survives an isolated unconverged trim (code; yawMomentDiagram) | unchanged (legacy keeps the old search) | unchanged at nominal (MR002F 665.384, MR002G 579.698); off-nominal moves (MR002G at muY x 0.85: 434.71 -> 408.31) | logged |
| L-S5-aeroCop | 15 Nov | Scorer scores the car's OWN aero balance (new context FS2027_ctx_v2b, scoringCar.aeroCop 'car'; code: scoring/scoringCop) | unchanged (legacy source refuses 'car') | MR002F 665.384 -> 652.298 / 575 -> 575; MR002G 579.698 -> 577.719 / 559.215 -> 558.120 | logged |
| L-S5-trimBand | 15 Nov | MMM trimmed limit with a trim BAND (|CN| <= 0.01, beta <= 8 deg) instead of exact N = 0 roots (code: yawMomentDiagram trimLimitBand; decision: user, option A) | unchanged (legacy keeps the scan: trimMethod 'scan') | v2b: MR002F 652.298 -> 668.949 / 575; MR002G 577.719 -> 579.456 / 558.120 -> 559.726 | logged |
| L-S6-vcCurve | 16 Nov | Grip calibrated on a 7-speed CURVE (time-weighted cornering-speed percentiles) instead of one speed; bar search at the median 12.9 m/s (context FS2027_ctx_v2c) | unchanged | v2b -> v2c: MR002F 668.949 -> 666.916 / 575; MR002G 579.456 -> 572.406 / 559.726 -> 555.595 | logged |

| L-S6-launchClamp | 16 Nov | KNOWN MODEL LIMIT, not changed before the 19 Nov CAD freeze: the QSS launch branch (clutch slip at the launch rpm) runs at every full-throttle point below 1st gear's launch speed, not only the standing start | n/a | unchanged (documented, not fixed) | open |
| L-S7-rcEndStep | 16 Nov | SUSPECTED ARTEFACT: ranking v2c's RC sweeps step up at the end points (bar bounds); the Step 7 RC targets are clamped into the kinematicTargets bands | n/a | unchanged | open |
| L-S7-aeroMapP1 | 16 Nov | Aero map interface P1 / P2.1-2.2 (aero chat): a supplied map stays on in aeroConfig ('wings' config, Undertray mass row), pitch sensitivity off with a real map, the CoP clamp only on the scalar placeholder, itemised maps as the exact equivalent CoP (cfd on lift only); ride height drops by suspension + tyre deflection (code) | unchanged | unchanged for every car without a map (scoring switches maps off unless car.aero.maps is set) | staged |

## L-2026-11-14-mmmDiff: the differential acts on the yaw-moment diagram
- **Change.** `steadyStateTurn` held speed with an unmodelled force on free-rolling wheels, so every diff produced the
  open-diff diagram. Now the speed-holding force (aero drag + rolling resistance + induced drag of the slip angles,
  `F = 0.5 rho V^2 CdA + Crr sum Fz - sum Fx_body - m v r`) is split by the driven axle's diff with the QSS diff law
  (`lsdQssAxle`), each tyre limited to its friction-ellipse remainder; the diff yaw moment is added to N
  (`lapsim/transient/mmdDiffYawMoment.m`, commit a265d03). First-order superposition.
- **Why.** Locked or preloaded diffs push at low lateral acceleration (Milliken RCVD ch 8; Gadola et al. 2021; Smith,
  Tune to Win ch 13 on the spool). The stability gate, setup optimiser, ARB search (`bestArbMMM`) and grip calibration
  (`ayCalibration`) all read the MMM, so without it the diff setup had no stability consequence anywhere.
- **Effect on MR002F (TBR 2.5 default diff).** Trimmed ay at 10 m/s 1.370 -> 1.314 g; understeer gradient +0.167 ->
  +0.236 deg/g. qss score on FSAA26 CV: uncapped 665.828 -> 665.384 (skid +1.4 ms, AX +11 ms, END +12 ms per lap),
  ayScale 1.042 -> 1.041, bars unchanged [700 500], capped 575 both.
- **Legacy kept exact.** `car.transient.mmmDiff = false` in `fsScoreCar` 'legacy' and in
  `tests/baseline/legacy_chain/mr003FsDirect.m` / `mr005fScore.m`; STEP3 368.266106 bit-for-bit (verified 15 Nov).
  `yawMomentDiagram` copies the flag to the model struct, `steadyStateTurn` strips it before the MEX call.
- **Found by.** The Step 2 verification: the legacy score had moved to 367.897 after a265d03 (the 14 Nov commit message
  wrongly said the score was unaffected). Isolated by shadowing the pre-change `steadyStateTurn`: Step 2's own changes
  were bit-for-bit neutral.

## Step 5, first batch (15 Nov 2026): MR002F -> MR002G
Decided by the user in chat (15 Nov): CFD discount as a distribution with its most likely value; frame FE re-run;
built-up unsprung model; driver skill 0.95. MR002G is generated by `tools/specs/makeMR002G.m` through
`tools/specs/writeChildSpec.m` (41 leaves, each source tag citing its ledger id); MR002F stays frozen.
Attribution: `fsScoreCar(..., 'qss')` on FS2027_ctx_v2, one correction added at a time (tests/results/s5_attr.txt).

| step | uncapped | capped | acc / skid / AX lap / END lap (s) | ayScale | bars (N m/deg) |
|---|---|---|---|---|---|
| MR002F | 665.384 | 575.000 | 3.8248 / 4.6263 / 67.189 / 65.124 | 1.0411 | 700 / 500 |
| + cfdFactor 0.80 | 641.939 (-23.4) | 575.000 | 3.8252 / 4.6692 / 67.901 / 65.904 | 1.0425 | 656 / 500 |
| + torsion 749 | 639.798 (-2.1) | 575.000 | 3.8252 / 4.6752 / 67.961 / 65.967 | 1.0420 | 569 / 250 |
| + unsprung | 630.212 (-9.6) | 572.877 | 3.8712 / 4.6862 / 68.206 / 66.212 | 1.0400 | 613 / 250 |
| + driver 0.95 = **MR002G** | **579.698** (-50.5) | **559.215** | 3.8712 / 4.8153 / 69.823 / 67.794 | 1.0400 | 613 / 250 |

Reading it: the driver is the biggest single term (a 5 % shortfall in usable grip costs ~0.13 s on the skidpad and
~1.6 s per autocross lap); the aero discount costs ~0.7 s per lap; the extra 4.2 kg (mostly unsprung) costs 0.046 s
in acceleration - the first event to drop below its maximum. MR002G still beats the transferred FSAA CV winner time
in skidpad and on most AX courses, so the remaining optimism sits in the tyre (no TTC data; the physical tyre box)
and in the correlation of the whole lap sim - the next items. The ARB optimum moved (rear bar 500 -> 250 with the
softer frame): the softer chassis carries less of the rear roll stiffness, so the search unloads the rear bar.
`buildCar('MR002G')` scored directly = the attribution chain end (579.697699), and STEP3 legacy stays 368.266106.

### L-S5-flatMap (code: aero/aeroMap.m)
The default ride-height map is flat and was frozen at the 2.2 / 1.0 / 0.45 placeholders, while MR002F's CL / CD / CoP
moved to 5.447 / 2.106 / 0.35. `aeroMap` used the map whenever the vehicle had wheel rates (every derived car), so
every NON-scoring analysis (setup optimiser, stability gate, transient 7-DOF, MMM studies, track laps outside the
scorer) ran at ClA 2.2, while the scorer (aeroConfig 'full' switches the map off) used 5.447: two different aero cars
in one suite. A map labelled flat now means the constants, as aeroMap's header always said. Effect: MR002F non-scoring
ClA 2.2 -> 5.447, CdA 1.0 -> 2.106, CoP 0.45 -> 0.35; scored numbers unchanged. Results reported before 15 Nov from
those analyses (the 14 Nov MMM table, the ASE lap time) used the placeholder aero and should be re-run.
Regression after the fix (15 Nov, tests/results/s5_full.txt + s5_scoring.txt): 420 of 424 pass; the two failures were
caused by editing files during the run (a registry test updated for the new stage, the scorer's repo-snapshot check) and
the two incompletes are desktop-only app tests. No test expectation moved, which also says no test pinned the
non-scoring aero level - the gap that let the placeholder survive. `test_buildCar_MR002G/testCfdFactorReachesTheAero`
now checks the aero a derived car actually sees.
Re-run 15 Nov (tests/results/s5_rerun.txt; 14 Nov values in brackets, placeholder aero). MR002F yaw-moment
diagram, trimmed ay: 10 m/s open 1.408 (1.370) / TBR 1.347 (1.314) / clutch-pack 1.324 (1.290) / spool 1.154 (1.122) g;
20 m/s open 1.793 (1.244) / TBR 1.721 (1.397) / clutch-pack 1.721 (1.572) / spool 1.721 (1.571) g. The 14 Nov finding
"the open car is yaw-balance-limited at 20 m/s" was the placeholder: with the car's own aero the 20 m/s limit is above
the 10 m/s one, as downforce should make it. Laps: ASE endurance 76.08 s (78.47), FSAE-J 2019 endurance 64.14
(66.31), FSG 2023 75.84 (78.91). MR002G (CFD factor 0.80, skill 0.95): ASE 78.81, FSAE-J 2019 66.62, FSG 2023 78.91 s;
its 20 m/s TBR trim 1.750 g (skill acts in the G-G-V, not in the yaw-moment diagram). stabilityIndexAtLimit still
jumps sign between neighbouring cases (e.g. clutch-pack 10 m/s -2632 vs +488): the known FD-step lock-state flip -
read it as unreliable until that metric is reworked.

### L-S5-trimRobust (code: lapsim/transient/yawMomentDiagram.m, found by the low-grip "cliff" investigation)
Both trimmed-limit extractors stopped at the FIRST steer step without a trim: the grid tracker (`if isempty(ks), break`)
and the direct solver used by scoring (`trimLimitDirect`: `if ~isfinite(A(i)), break`). Near the limit the trim
sideslip can jump (MR002G 20 m/s: 1.7 -> 3.5 deg between 4 and 5 deg of steer), the local bracket misses it, and the
"limit" was the last point before the jump. Measured (bars [612.5 250], s5_ksplit.txt): muY x 1.00, 20 m/s direct
1.538 g -> 1.666 g robust; muY x 1.05, 10 m/s 1.222 -> 1.395 g (the full grid found 1.392); default grid at 0.95,
20 m/s 1.352 g while the branch continues to 1.654 g. The objective of the bar search (min over speeds of the trimmed
limit) and the grip calibration ayScale (MMM / QSS) were therefore jagged: the source of the bar-search jumps and of the
apparent collapse of k above nominal grip. Robust mode (car.transient.trimRobust, default true): the local bracket is
unchanged; only when it fails, a +-15 deg sideslip sweep takes the crossing nearest the extrapolated branch; the scan
tolerates two consecutive misses; the grid tracker bridges NaN gaps and steps over a line without a crossing. With no
failure the result is identical (MR002F / MR002G nominal scores bit-equal, s5_trim.txt). Legacy keeps the old search
(fsScoreCar 'legacy', tests/baseline/legacy_chain set trimRobust = false): STEP3 368.266106.
What remains below muY x 0.90 is physics: MR002G sweep with bars re-optimised 0.80: 352.1, 0.85: 408.3, 0.90: 487.7,
0.95: 535.5, 1.00: 579.7, 1.04: 610.7 uncapped; ayScale falls 1.04 -> 1.01 below 0.90 - the car becomes balance-limited
(it cannot use all four tyres at their peaks) and the bar box recovers only part. A chassis input: keep a wide ARB range.

### L-S5-aeroCop (code: scoring/scoringCop.m, scoring/private/fsApplyScoringConventions.m, buildScoringContext)
Found by the 15 Nov sensitivity run (tests/results/s5_sens.txt): the aero-balance row was exactly 0 and the
weight-forward row +39 pts per 20 mm. Cause: `fsApplyScoringConventions` called `aeroConfig(car, 'full')`, whose
default CoP is the car's static front weight fraction (the mr005Score 'neutral balance' convention, Milliken ch. 15).
Every scored car was therefore given a perfectly weight-matched aero balance: the scorer could not see
`aero.CoP_front_frac` (a design variable in the plan) and every weight-distribution change dragged the aero balance
with it. Correction: `ctx.scoringCar.aeroCop = 'car'` scores the car's own CoP (scoringCop; a car without a finite
value falls back to the weight fraction). New context **FS2027_ctx_v2b** (hash e640e8ad3be7f677), now the default of
stages score / monteCarlo / sensitivities; the Tmin reference car keeps the neutral balance (its CoP is the 0.45
placeholder), so every Tmin and course Tmin is identical to v2. FS2027_ctx_v2 is kept: `buildScoringContext(struct(
'aeroCop', 'staticWeight'))` rebuilds it to its old hash d27a56708b74ac21 (no aeroCop field is written), so every
earlier run record still verifies. Legacy: the legacy source refuses 'car'; STEP3 368.266106 unchanged.
Effect (s5_cop.txt, bars re-optimised): MR002F (CoP 0.35 vs weight 0.386) 665.384 -> 652.298 uncapped (skidpad -3.6,
AX -2.7, END -6.9), capped 575 unchanged (at the caps); MR002G 579.698 -> 577.719 uncapped, 559.215 -> 558.120 capped.
Both cars' bars land on a box corner (MR002F [0 0], MR002G [700 500]; decision D4: the optimum sits outside the box
or the objective is flat across it) - an input to the setup box (Step 9); the CoP is now a lever (scan in s5_cop.txt).
Remaining: the CoP still does not MIGRATE in scoring (the ride-height map is off in aeroConfig and flat by default):
step 2 of the migrating-CoP plan (aeroBalanceEnvelope report exists; the map switch comes with a real map).

### L-S5-trimBand (code: lapsim/transient/yawMomentDiagram.m trimLimitBand; decision: user, 15 Nov 2026, option A)
Found by the CoP scan on v2b (s5_cop.txt: 580 -> 559 -> 584 pts between CoP 0.42 / 0.45 / 0.48, the bars on different
box corners) and the bar-grid map (s6_bargrid.txt): the bar-search objective (MMM trimmed limit, min over the
calibration speed) was RUGGED - neighbouring bar pairs read 1.43 .. 1.65 g. Probe (s6_trimprobe.txt, MR002G CoP 0.42,
front bar 233): the origin trim branch folds at ~delta 5 deg / 1.41 g; beyond it N(beta) GRAZES zero over a plateau
(beta ~ 1.5 .. 5 deg, all four tyres near peak together), so whether exact trim roots exist there (1.62 g) is decided by
a few N m - rear bar 0 / 100 / 200 read 1.62 / 1.44 / 1.57 g, and the L-S5-trimRobust fallback could take a drift state
at beta ~ -11.7 / +10.5 deg. The bar choice AND the grip calibration (ayScale) inherited the knife edge: the ~20-pt
jumps of the CoP scan and most of the tyre Monte Carlo's LOO failure. Definition now (car.transient.trimMethod 'band',
default): the trimmed limit is the largest |ay| over states with |CN| = |N| / (m g L) <= trimTolCN (0.01, ~48 N m on
MR002G: the residual yaw moment a driver trims out at the limit), -1 <= beta <= trimBetaMax_deg (8: no drift states),
|delta| <= dmax; global within that window (a branch-following variant still read 1.45 / 1.64 g on neighbouring bars).
Result: the same bar sweep reads 1.644 / 1.626 / 1.617 / 1.609 / 1.597 g for rear 0 / 100 / 200 / 300 / 500 (monotone),
the grid is smooth and the bar search lands on the grid optimum (s6_bandgrid.txt: 1.6524 g at [700 125] vs grid best
1.6524 at [700 100]). The limit state sits at beta ~ 4.8 deg with a negative stability index: MR002G's best grip comes
with the rear slightly loose and the driver holding it - a property of the setup, now visible. The front bar sits on
the box bound (700): the setup box (Step 9) must widen it. Cost per limit ~4-6 s (as the scan). Legacy: fsScoreCar
'legacy' and tests/baseline/legacy_chain set trimMethod 'scan' (STEP3 368.266106 unchanged); test_fsScoreCar's
qss == legacy-coarse check runs with 'scan'. Effect (s6_band.txt, v2b, bars re-optimised): MR002F 652.298 -> 668.949
uncapped (skidpad +5.7, AX +2.2, END +8.7), capped 575; MR002G 577.719 -> 579.456 / 558.120 -> 559.726.

CoP scan after the change (s6_band.txt, MR002G, v2b, bars re-optimised): 0.33 578.077 | 0.36 579.873 | 0.39 582.101 |
0.42 583.783 | 0.45 584.854 | 0.48 585.288 | 0.51 579.859 uncapped - smooth, one peak at ~0.46-0.48 front (weight 0.3875):
MR002G is rear-limited at the limit (limit state beta ~ 4.8 deg, negative stability index; the bar search maxes the front
bar), so a forward aero balance pays. Design input to the aero target (no car change here).

### L-S6-vcCurve (context FS2027_ctx_v2c, hash 34b7499049819456; user: "calibrate at smaller increments")
The QSS lateral limit is scaled to the MMM trimmed limit (ayCalibration). v2 / v2b did it at ONE speed, Vc = 15.76 m/s
(stage 1i: the MR002E bench car's 90 % cornering speed). Measured on MR002G's own laps over every scoring course
(tests/results/s6_vc_job.m; cornering = |lat g| above half its lap maximum, time-weighted, AX 100 : END 250):
percentiles 5/20/35/50/65/80/95 = 8.7 / 10.8 / 11.9 / 12.9 / 14.4 / 16.4 / 20.4 m/s - the single Vc sat at the ~73rd
percentile. k(V) = MMM / QSS limit = 0.997 / 1.015 / 1.020 / 1.024 / 1.027 / 1.030 / 1.035: the single k (~1.029)
over-stated low-speed grip by ~3 %. v2c calibrates on the 7-point curve (build_ggv interpolates k(V), flat outside)
and runs the bar search at the median 12.9 m/s (ctx.barSearch.V_mps, read by fsScoreCar only when present, so v2 /
v2b and legacy are unchanged; v2b rebuilds to its hash). Tmin identical (the reference car is lapped without a
calibration). Effect: MR002F 668.949 -> 666.916 uncapped (575 capped); MR002G 579.456 -> 572.406 / 559.726 -> 555.595
(skidpad -2.3, AX -1.8, END -3.0): low-speed grip honestly lower. +~30 s per score for the curve; the bar warm start
(fsScoreCar opts.barStart) more than pays it back in surface builds (MR002G 144 -> 78 s).

### L-S5-tyreGrip (decision: user, 15 Nov 2026)
`tires.gripUncertainty` states the tyre grip uncertainty as car data (no TTC data for the R35B): muY x prior,
truncated normal mean 1.00, sd 0.06, on [0.85, 1.08] (tirePhysicalBox's judgement box; the prior is the most likely
value; the heavier tail is the downside). The nominal car is unchanged; stageMonteCarlo samples it as a
'tirePhysical' factor (muY scaled, MF set refitted; the round trip at 1.00 moves coefficients by <= 8e-6 relative and
the score by 0). The force model never sees the field (transientBuildModel>forceModelTire strips *Uncertainty).
Replace with TTC or on-car identification when it exists.

### L-S5-cfdFactor
`aero.cfdFactor` multiplies downforce (not drag) in `aeroMap` / `aero_forces`. Distribution for robustness runs
(`aero.cfdFactorUncertainty`): truncated normal, mean 0.80, sd 0.10, on [0.60, 1.00]; CdA keeps a +-15 % numerical
band. Evidence: TU Wien undertray taps 0.91, UNI Maribor 0.78 (50 km/h), Monash 2003 0.65; isolated wings within 1-7 %
of CFD. Use: the mean for prediction; the distribution for design robustness; the UPPER end (raw CFD or above) for
structural loads on wings, mounts and uprights.

### L-S5-torsion
Team 3-D beam FE on the MR002F CAD wireframe (`reports/MR002F/CAD/MR002F_tabs_team.csv`, tools bundle fe/): frame
between the front and rear pickup sets 749.5 N m/deg; wheel to wheel (with arms, links, tabs) 299.8 N m/deg. The suite's
own station FE gave 917 and the chain carried MR002E's 2302. Rigid joints: the real frame is softer. Strain energy in
torsion: rear damper struts 9.8 %, Front Hoop 7.7 %, upper SIS 6.6 %, FBHS lower rear 5.4 %.

### L-S5-unsprung
`applyUnsprungModel`: 13.63 kg front / 14.68 kg rear per corner (tyre 5.44, wheel 3.90, rotor + hat 1.51, upright,
hub, bearings, caliper, outboard link halves; rear adds CV + half-shaft outboard half 1.2 kg) vs the 12.5 kg
placeholder. The sprung 'Half shafts' row drops 3.0 -> 0.6 kg so the outboard halves are not counted twice. Car
313.8 -> 318.0 kg; unsprung 14.15 kg mean per corner. REPLACE the wheel (13x7 median) and upright estimates with
weighed parts.

### L-S5-driver
`car.driver.skill` 0.95 scales the G-G-V lateral and braking limits (lapsim/applyDriverSkill, applied in build_ggv
after the MMM calibration, so the calibration does not undo it: skidpad 4.686 -> 4.815 s). Robustness band 0.90-1.00;
calibrate from logged laps once the car runs.

## Queued corrections (Step 5): found in the Step 3 single-assignment audit, not yet applied
The old setup chain wrote 187 fields more than once (85 changed value). `buildCar('MR002F')` reproduces the chain car
exactly on purpose; each item below becomes an entry when it is corrected, with its score delta.

| id (planned) | finding | evidence |
|---|---|---|
| L-S5-diffMass | diff mass 7 -> 8 kg | Step 3 overwrite report |
| L-S5-rearUpper | rear upper leg Z 250 mm sits below the half-shaft (straddle dropped) | Step 3 overwrite report |
| L-S5-gearbox | non-PC37 gearbox in carDefault | Step 3 overwrite report |
| L-S5-postx | the POSTX environment flag never took effect in the chain | Step 3 overwrite report |
| L-S5-optimism | after MR002G (559.2 capped) the car still beats the transferred FSAA CV winner in skidpad / most AX courses: tyre (no TTC data) and whole-lap correlation remain | tyre box in scoring (E stage), then logged laps |

### Queue triage (15 Nov 2026, investigated against the MR002F / MR002G data; no car change, no score delta)
- **L-S5-gearbox: closed, MR002F is right.** MR002F carries the 2003-06 CBR600RR (PC37) set: primary 2.111 (76/36),
  32/12, 31/16, 29/18, 31/22, 29/23, 28/24 (APE Race Parts 2005 spec sheet; a 2005 owner on fsae.com cites the same
  2.111 primary and 2.666 / 1.937 / 1.409 / 28-24 ratios). The non-PC37 set (primary 1.968, top 1.083: neither PC37 nor
  the 2007+ PC40's 2.750 ... 1.208) lives only in `powertrain/driveline/driveline_params_default.m`, which MR002F
  overrides. Done 15 Nov: the default now carries the PC37 set (76/36; 32/12 ... 28/24), so a new spec cannot inherit
  the wrong one; MR002F / MR002G and the legacy score are unaffected (they set their own ratios).
- **L-S5-postx: closed, obsolete.** `MR002_POSTX` was a 26 Oct knob for rear-only re-solves (`getenv` in carMR002);
  rev D (b) fixes the rear post at X 1720, which MR002F records. MRSolve reads no environment in library code
  (`test_runSolveline/testNoGetenvInLibrary`); a different post X is a new spec.
- **L-S5-diffMass: closed, keep 8 kg.** The final 8 kg row ('Differential, sprockets, mounts') is the CAD value; the
  7 kg it replaced was the pre-CAD estimate.
- **L-S5-rearUpper: re-scoped.** Measured on the MR002F rear corner (data/car/MR002F/hpRear_r78.csv), static ride,
  half-shaft centreline to member centreline: upper front leg 84 mm, upper rear leg 93, lower front 86, lower rear
  100, pushrod 97, tie rod 68 mm (closest near the outboard CV, shaft Y ~ 560). After radii (boot ~45, tube ~10) that is
  ~30 mm at the CV, ~47 mm to the tie rod. The rear post sits 170 mm behind the shaft line, so the old "rear post legs
  straddle the shaft" constraint no longer applies. NEW OPEN QUESTION for the team: the kinematics put the inboard CV
  at Z 155.8 mm (10.4 deg static shaft angle), while `chassis.halfShaftZ_mm` and the diff mass row say 255.8 (level
  shaft). One of them is wrong; it sets the CV operating angle (plunge joints ~22-26 deg max, minus bump) and the
  clearances above. Needs the diff mounting height from CAD; then a bump / droop sweep of these clearances.

## Model limits and staged code, 16 Nov 2026 (Step 6 / Step 7, before the MR003 CAD freeze)

### L-S6-launchClamp (code: powertrain/driveline/wheel_force_at_speed.m launch branch; found by the intake chat's D3)
- **What.** The branch holds the engine at the launch rpm (auto: peak restricted torque, 11 101 rpm on MR002G) by clutch
  slip below the speed where 1st gear's natural rpm reaches it (overall ratio 22.519, r 0.2558 m: 13.2 m/s). Written for
  the standing start, but the QSS lap applies it at every full-throttle point below 13.2 m/s, so every hairpin exit is
  logged at 11 101 rpm in 1st: 60 % of Autocross and 34 % of Endurance full-throttle time sit in the 11 000-11 250 bin.
- **Effect.** Torque sensitivity below 10 000 rpm is under-priced (D4's zeros are a lower bound) and slow exits use the
  11.1k torque instead of the natural-rpm torque (optimistic). Every lap time moves when it is fixed.
- **Fix (after the freeze).** Clutch slip only from a standing start (V = 0 at the start of the event); natural rpm
  (with the slip clutch only below the stall speed) elsewhere. Re-run D3 / D4 and the scorer baselines.

### L-S7-rcEndStep (opt/rankingStudyV2, reports/ranking/ranking_v2c.mat)
- **What.** Rear RC height 0.01 m prices at 577.23 against 572.44 at the next point; front 0.10 m at 574.04 against
  572.72. Every interior step is 0.1-0.3 pts. The jumps sit where the re-optimised bars hit their bounds.
- **Handling.** `rankedTargets` clamps the RC bands into the `kinematicTargets` bands (front 25-50, rear 50-75 mm), so
  Step 7 aims at 50 / 50 and never chases an end point. Investigate (bar bounds widened, finer sweep) after the freeze.

### L-S7-aeroMapP1 (aero/aeroConfig, aeroMap, aero_forces, aero_converged, aeroHasRealMap, aeroMapFamily, aeroMapSelect;
car/carVehicleParams; tests/aero/test_aeroMapFamily.m, 9 tests)
- **Why.** Handoffs/MR003_aero_MRSolve_map_interface_r0.md (aero chat, 16 Nov): P1 (needed before rev A maps can be
  used at all), P2.1 (itemised loads), P2.2 (CoP clamp), and its F4 question (ride-height reference).
- **Changes.** aeroConfig installs a supplied map (opts.map.<config> or car.aero.maps.<config>) and keeps it enabled,
  ignores opts.cop (the map owns the balance), zeroes the pitch sensitivities and sets CL / CD / CoP to the RAW map at
  the static heights; adds the 'wings' configuration and zeroes an exact 'Undertray' mass row for none / front / wings.
  aero_forces / aero_converged skip the scalar pitch sensitivity whenever a real map is evaluated (it used to REPLACE
  the map value with the constant CL). aeroMap keeps the 0.05-0.95 CoP clamp for the scalar placeholder only, and turns
  an itemised map into the exact equivalent CoP: front / q = cfd ClA_F - CdA z_drag / WB, total / q = cfd ClA (exact
  wherever ClA > 0; a pure pitch couple at ClA = 0 cannot be a CoP). aero_converged lowers the ride height by the
  suspension travel x (1 + wheelRate / tyreRate): the tyre deflects under the same axle load (veh.kin.tyreRate_Npmm,
  from car.tires.verticalRate_Npmm).
- **Score effect.** None for MR002F / MR002G: scoring switches the map off (aeroConfig) unless car.aero.maps is set.
- **Status.** Staged in runs/_dev/aeroP1 while the Step 6 run (lmopt15) uses the aero files; copied in after it ends.

### L-S7-cockpitCoupling (found 17 Nov 2026, Step 7 run 20261116T194915_aab417 on the lmopt15 stations)
- **What.** Step 6 prices the stations on mass / CG / inertia only. lmopt15 moved the cockpit 143 mm and the Front
  Hoop 268 mm forward (FH X 146). Step 7 then had to pin the front wishbones' rear legs to that FH (FLRAI at the hoop
  base: front RC -61 mm, roll camber 0.86) and put the rack above the master cylinders ~475 mm ahead of the front axle
  (Ackermann -100 %, caster -5 deg). The direct score fell 575.42 / 557.81 -> 568.51 / 552.94.
- **Split.** About 2.9 pts was the wheel rate (L-S7-wheelRateTarget). The rest (~4.0) is the front geometry the
  coupling forced. The Step 7 REAR corner with MR002G's front scores 575.25 / 557.69 (= the station pick).
- **Handling.** MR002G's front corner passes every Step 7 corner / actuation row at the new stations except the rack box
  and the FH coupling, which follow the cockpit. Step 6 re-run with the cockpit and FH held at the MR002G positions
  (lmopt18: dxD = dFH = 0, vertical main hoop), front = MR002G corner, rear = Step 7b (rear only).
- **Model gap (after the freeze).** Step 6 needs a front-suspension coupling term: rack box and FH-coupled pickups
  priced through the ranked front corner, or Step 6 / Step 7 iterated.

### L-S7-wheelRateTarget (solveline/stages/stageCorners optimize mode)
- **What.** Without `car.design.wheelRateTarget_Npmm`, the actuation stage designs the motion ratio for the
  ride-frequency target, with the spring unchanged. Step 7 dropped the front motion ratio 0.90 -> 0.615 and the rear
  0.98 -> 0.88, so the wheel rates fell 35.5 / 41.9 -> 16.6 / 33.9 N/mm (-2.9 pts).
- **Fix.** Step 7b sets the parent's wheel rates as the target (carSet design.wheelRateTarget_Npmm [35.46 41.90]).
  Springs are a setup choice; any motion ratio is re-sprung to the same wheel rate.

### L-S7-uprightRmin (opt/ranked/evaluateCornerR, rankedParams: car.geometry.uprightRadiusMin_mm)
- **What.** The upright rows only capped the ball-joint radius (rim - 20). Step 7's rear put the LBJ at r 48.7 mm,
  inside the 32008 bearing housing (r ~40) plus the ball-joint housing (~15), level with the outboard CV.
- **Fix.** A minimum radius row (0 = off, so the reproduce test's row count is unchanged). Step 7b uses 70 mm.

### L-S7-rackTieRod (opt/ranked/evaluateCornerR, rankedParams: car.steering.tieRodAngleMax_deg)
- **What.** No row limited the tie-rod angle to the rack axis. The team's rack is the NARRco Mk II 11.4 T15 (user,
  17 Nov 2026; datasheet 191221): tie rod <= 10 deg to the rack axis (0 +- 5 recommended), off-axis <= 934 N per side,
  101.65 mm/rev, design input +-120 deg = +-33.84 mm, kinematic length 289.56 (inner points Y +-144.78).
  MR002G's front corner sits at 59.2 deg (rack 300 mm ahead of the steering arm) and reaches only 12.8 deg of outer lock.
- **Fix.** A front row: max over the poses of acosd(|tie-rod unit vector . Y|) <= tieRodAngleMax_deg (inf = off, so the
  reproduce test's row count is unchanged). Step 7f re-solves the front with the T15 box (rackY [143.78 145.78],
  67.68 mm lock to lock, the 10 deg row) on each station candidate; the station pick includes the front corner it allows.
- **Supersedes.** The 16-17 Nov runs that assumed the 14.4 T13 (87.88 mm/rev, Y +-182.88) were not launched.

### L-S7-steerSense (opt/ranked/evaluateCornerR, steer rows; staged as runs/_dev/hosts/evaluateCornerR.m, 17 Nov 2026)
- **What.** The lock rows read the left wheel's toe at the rack's +Y end as the outer lock and at the -Y end as the inner
  lock. That holds for rear steer only (tie rod behind the axle: rack +Y toes the left wheel in). A front-steer arm toes
  it out, so every front-steer corner scored its inner lock as a negative outer lock and failed the hairpin row
  (D.11.1.1.d need 21.8 deg) by ~42 deg. On MR003 the T15 rack box sits >= 126 mm ahead of the axle (between the pedal-box
  rear face and the FS T 4.2.1 template end plane), where rear steer cannot hold the 10 deg tie-rod row: F02B
  (20261116T222818_f067f2) and F02C (20261116T231639_f7a19e) had no feasible point in the box and lexOptimize returned
  their seeds.
- **Fix.** Take the steer sense from the toe slope at the rack centre and mirror the rack axis when it is negative before
  the lock / Ackermann rows (d.steerSense = +1 rear steer, -1 front steer). Rear-steer results are unchanged. The rack's
  direction per steering-wheel turn is a mounting choice (rack end for end, pinion re-clocked), so either sense is
  buildable.
- **Verification.** F02C's corner re-evaluated: sense -1, inner lock 20.77, outer side over centre (3 invalid poses, as
  the geometry really does). A front-steer seed (tie outer (-90, 544, 330), inner (-126, 145.78, 330)) gives outer 23.5 /
  inner 23.3 deg, tie rod 8.3 deg, every pose valid. F02D (20261117T001344_351310) runs with the shadow; merge into
  opt/ranked with a unit test (a front-steer arm and its rear-steer mirror give the same lock magnitudes) once it passes.
