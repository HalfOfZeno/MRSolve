# Features VERIFY B5-B8: results on MR002F (14 Nov 2026)

Raw outputs (untracked): tests/results/feat_b56.txt, feat_prof.txt, feat_speed.txt, feat_speed81.txt, feat_b7.txt/.mat.
VERIFY.md asked for MR001; MR002F (the current main car, `buildCar('MR002F')`) was used instead.

## B5 Speed and lap effect of the diff model (QSS)
| diff_type | build_ggv | accel 75 m | skidpad | AX (tier-A course 1) |
|---|---|---|---|---|
| open | 7.2 s (first call, warm-up) | 3.733 | 4.788 | 80.548 |
| lsd (TBR 2.5, default) | 4.3 s | 3.733 | 4.784 | 79.468 |
| clutchpack (45/60 deg, 35 N m) | 26.5 s | 3.733 | 4.762 | 79.406 |
| locked (spool) | 3.0 s | 3.733 | 4.783 | 79.447 |

- The clutch-pack model is 6.2x slower than TBR (the VERIFY limit was 2x). Profile: 80 % of the time is in lsdQssAxle,
  the brute-force locked-state search over the outer-slip grid at every point of every accelOK bisection step.
- Applied: direct-index slip-shape lookup (uniform grid, identical to interp1 'linear' to 1.7e-7 N on 2000 random
  states, same states), a leaner `where`, and 30-step bisection (1.9e-9 normalised slip). No measurable speed gain:
  the cost is array work, not call overhead.
- New parameter `lsd.qssGrid` (lsdParams, default 161). 81 points: build_ggv 18.1 s (1.6x faster), lap times unchanged
  to 1e-4 s, worst-case axle-capacity error 1.5 % (87 N of 5.8 kN). Use 81 in optimiser inner loops, 161 to score.
- A real fix needs an analytic or refined (coarse + local) capacity search; not done.

## B6 Physics checks
- (a) Yaw-moment diagram: identical for all four diffs at 10 and 20 m/s (ayMaxTrim 1.370 / 1.244 g, US gradient
  +0.167 / +0.086 deg/g). yawMomentDiagram / steadyStateTurn hold speed with an unmodelled force (no engine torque),
  so the diff never acts. GAP: the preload understeer at low ay and the coast-ramp entry stability are invisible to
  the MMM and the stability gate. Fix: put the drive force (drag + rolling resistance) through the diff in
  steadyStateTurn.
- (c) Launch, 75 m, MR002F: 7-DOF driver-only (oracle slip limiter) 3.788 s, peak driven slip 0.14; TC + launch
  control 3.855 s, peak slip 0.43 at the start, mean cut 0.03; QSS with tractionUtil 'physics' 3.969 s (QSS without
  TC 3.733 s). The ECU model costs 0.07 s against the oracle and the QSS TC model is pessimistic by a further 0.11 s.
  Both need the MaxxECU loop rate, delay and wheel-speed filter (VERIFY C3) and logged launches before TC numbers
  are trusted. The base car has no car.powertrain.control, so the score is unaffected.
- (d) Rough road, ISO class A (Phi0 1e-6 m^3, assumption), 36-state with the MEX: RMS(Fz,dyn/Fz,stat) front
  0.19-0.26, rear 0.13-0.15 over 10-25 m/s, within 6-20 % of the analytic quarter car (the full car is higher at
  the front); mean grip loss 0.5-1.1 %; no lift. A 25 mm kerb on the left at 15 m/s unloads three wheels to 0 N
  briefly (lift fraction 0.3-0.5 % of samples): lift appears only with the kerb, as expected.

## B7 Tyre box (physical mode)
- nLHS 16: nominal 519.05 pts (relative score, bench = 0.97 x nominal times), mean 507.9, sd 38.0, worst 403.6
  (scenario muY-lo).
- Tornado: muY -115.5 / +44.8 pts; loadSensY -1.4 / +15.7; CgammaPerFz -7.4 / +0.1; camberOptimum -3.8 / +2.7;
  every other factor 0 in the QSS (Calpha, sigma, kappa terms only act in the transient). Peak lateral mu is the
  lever: worth more than any setup change. Data priority 1 (VERIFY C1: two-pressure skidpad, steer sweeps).
- Pressure 69:7:97 kPa: nominal and worst identical at every pressure (519.05 / 403.56); mean falls 511.9 -> 510.0.
  The MF 6.1 pressure terms (ppy*) are zero at the nominal tyre and only act through their uncertainty prior, so the
  model cannot choose a pressure: the 2-point trend is the prior speaking. ("Best 69 kPa" in the raw file is a tie.)
  The hot pressure must come from the two-pressure skidpad test.

## B8 Optimiser wiring
- car/carRegistry.m: rows for lsd.rampDrive_deg / rampCoast_deg (30-80), lsd.preload_Nm (0-170),
  powertrain.control.slipTarget (0.08-0.13), tires.pressure_kPa (69-97), each with its source.
- opt/designVariables.m: the same as 'info' setup rows (add to opts.setup.vars to optimise); the TC slip target and
  tyre pressure rows appear only when the car has TC configured / a set pressure (the catalogue requires every path
  to exist on the car).
- test_lsd 11/11, test_everything 6/6.

## B9 (switch the default diff to clutchpack)
Not done; it needs a decision from the user: it costs 4-6x GGV time, its ramp and preload values are
placeholders, the MMM cannot see it yet, and its lap effect on MR002F is small (-0.02 s skidpad, -0.06 s AX).
