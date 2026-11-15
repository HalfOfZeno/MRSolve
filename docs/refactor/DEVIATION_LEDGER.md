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

## Queued corrections (Step 5): found in the Step 3 single-assignment audit, not yet applied
The old setup chain wrote 187 fields more than once (85 changed value). `buildCar('MR002F')` reproduces the chain car
exactly on purpose; each item below becomes an entry when it is corrected, with its score delta.

| id (planned) | finding | evidence |
|---|---|---|
| L-S5-aeroCL | ClA went 2.2 -> 4.55 -> 5.447 through the chain; the aero map was still enabled at ClA 2.2; raw-CFD ClA with no discount | Step 3 overwrite report; FS aero ranges research (CFD discount 0.65-0.91) |
| L-S5-torsion | chassis torsion 2302 N m/deg (MR002E value) vs 917 reported for MR002F | Step 3 overwrite report |
| L-S5-diffMass | diff mass 7 -> 8 kg | Step 3 overwrite report |
| L-S5-rearUpper | rear upper leg Z 250 mm sits below the half-shaft (straddle dropped) | Step 3 overwrite report |
| L-S5-unsprung | 12.5 kg unsprung placeholder | Step 3 overwrite report |
| L-S5-gearbox | non-PC37 gearbox in carDefault | Step 3 overwrite report |
| L-S5-postx | the POSTX environment flag never took effect in the chain | Step 3 overwrite report |
| L-S5-optimism | MR002F maxes every FSAA26 CV dynamic event (575/575; skid 4.62 s vs winner 5.044 s): raw-CFD ClA, no TTC tyre data, perfect driver | Step 1b; needs CFD discount, driver model, tyre uncertainty in scoring, then correlation |
