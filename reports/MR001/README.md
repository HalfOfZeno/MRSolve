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
