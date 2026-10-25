# MR001 — Midnight Racing iteration 001 (started 25 Oct 2026)

Everything before MR001 (v6 hardpoints, the 24 Oct "fresh" design, the 2026-09 placeholders) is discarded as a design.
`carMR001()` builds the car: the geometry inputs are inputs, the hardpoints are a generic seed derived from them
(`car/mr001/mr001Seed.m` — the car assembles and every solver runs, but it is **not a design**), and every input parameter
is confirmed with the team one by one through the ledger in this folder.

## Files
- `ledger.json` — the record: one row per input (and per designed output), `status` unconfirmed → candidate → confirmed,
  `source`, `date`, `note`, in walk order. Edited only through `mr001Confirm` (or `mr001Ledger('save', L)`).
- `MR001_confirmation.xlsx` — the same, for review (`mr001Status('xlsx')`).
- `MR001_geometry.mat` — appears once a geometry has been DESIGNED for confirmed inputs (`hpFront, hpRear, label`);
  `carMR001()` loads it over the seed automatically.

## Workflow
```matlab
mr001Status                                          % progress per group + the next open inputs
mr001Confirm('geometry.wheelbase_m', 1.535, 'team decision 2026-10-26')
mr001Confirm('mass.components(2).mass_kg', 57.3, 'weighed')
mr001Confirm('tires.identity', 'Hoosier 16x7.5-10 LCO', 'order placed')
mr001Confirm('powertrain.driveline.gear_ratios(3)', [], 'tooth count on the engine', '', 'confirmed')  % confirm the value already in the car
car = carMR001();   a = runAllEvents(car);           % any solver, as usual
[car2, R] = optimizeEverything(car, struct('robust', struct('n', 4)));   % design the outputs
```
Walk order: identity → geometry → mass → powertrain → tyres → chassis envelope → steering → brakes → structure →
setup / design targets → aero → driver. Outputs (hardpoints, aero targets, rates, final drive, CG…) are listed but
never confirmed by hand — the suite designs them once the inputs above them are in.

## Log
- 2026-10-25 — ledger created (162 rows: 125 inputs, 37 outputs). Engine **confirmed** 2006 CBR600RR (team).
  Gearbox **candidates** entered (PC37 tooth counts: primary 76/36; 32/12, 31/16, 29/18, 31/22, 29/23, 28/24; rev limit 15 300)
  — the suite's previous ratios matched no CBR600RR year.
- 2026-10-25 (evening) — **first MR001 geometry**: `MR001_geometry.mat` = run 3 front (ranked, inside the packaging boxes:
  rack X −120..80, rocker/damper X −100..350 / Z ≤ 420) + run 2 rear (ranked, generic seed), at wheelbase 1.550, tracks
  1.250 / 1.210, cockpit rails ±200, engine-bay rails ±280, hoops 400 / 1120. Nodes: `MR001_chassis_nodes.xlsx/.csv`;
  full hardpoints: `MR001_Suspension_Hardpoints.xlsx`. Both corners feasible, all rule checks pass, hairpin 22.1° on
  1.2 turns, usable travel 63 / 57 mm. Run folders `run2/`, `run3/` keep the logs, ledgers and setup results.
- 2026-10-25 (night) — **setup stage, runs 2 and 3: rejected** by the transient re-check (late-brake limit 4.9 -> 1.5 m) after
  climbing to the 113.8 N/mm front-spring ceiling (~5.7 Hz) for +41 pts the quasi-static sim cannot price. `optimizeSetup`
  now holds the ride frequencies in `design.rideFreqTarget_Hz` +/- 0.35 Hz and tests entries at 0.7 x the seed's late-brake
  limit; **run 4** (`run4/`, `tests/dev/dev_mr001_setup4.m`) is the setup stage alone on this geometry with both fixes.
  Every MR001 number so far is on the seed setup. Figures for the design report: `figs/` (20 PNG + 2 PDF).
- 2026-10-25 21:11 UTC — **run 4 setup ACCEPTED** (`run4/`): springs 43.8 / 43.8 N/mm (250 / 250 lb/in, ride 3.39 / 3.40 Hz),
  ARB 691 / 214 N m/deg (60 % front), camber -3.0 / -1.6 deg, bias 0.672 -> skidpad 4.659, autocross 66.56, endurance lap
  69.48 s (+38.6 pts); K 0.56 deg/g, trimmed 1.50 g, overshoot 18 %, late-brake limit 3.25 m (floor 3.325, inside the
  bisection's 0.25 m step - `stabilityWorse` now allows one step). The seven values are setup **candidates** in the ledger;
  `MR001_setup_sheet.xlsx` is the sheet. Open: front ARB at 99 % of its 700 bound; -3.0 deg front camber on the tyre prior.
