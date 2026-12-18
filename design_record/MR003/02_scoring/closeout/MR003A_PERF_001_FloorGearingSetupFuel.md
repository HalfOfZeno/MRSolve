# MR003A_PERF_001 — Floor study, gearing, setup sheet, fuel (MRSolve jobs e137–e147)

22 Nov 2026. Car (d2) = (d1) + FW r4 hole L, frame r6.3e, 315.71 kg with driver, CG X 896.4 / Z 320.3 [S e146]. FS 2027 v1.0. Scores are capped / uncapped / FSG (capped = FS Alpe Adria 2026 CV Tmin; FSG = FSG 2026 stretch). Tags: [S] sourced, [C] computed, [A] assumed.
Source files (laptop): `FSAE_SimSuite\runs\_dev\mhb\mrq\out\e137…e147.txt`; CSVs in `runs\_dev\dash3\perf\` and `runs\_dev\dash3\deck_figs\`. Queue heartbeat: `stopped 22-Nov-2026 14:34:58` (laptop time), 15 jobs done, `in\` empty.

## 1. Job status

| Job | What | Status | Headline |
|---|---|---|---|
| e137 | figs_d2 (deck figures F01–F09) | done, 45 s | 9 PNGs in `runs\_dev\dash3\deck_figs\` |
| e138 / e143 | stop | no-op | — |
| e139 | d2b = d2 with the ISSUED F05C + variant144 front and RR5 rear points | done | (d2) 572.537 / 604.060 / 412.415 → (d2b) **572.525 / 605.045 / 413.190** (Δ −0.012 / +0.985 / +0.775). Wheel rate F 53.19 → 51.80, R 41.05 → 45.23 N/mm |
| e140 | perf_sweeps (final drive, wing holes) | done, 459 s | §3, §4 |
| e141 | perf_setup (setup sheet, dampers, shift points, fuel, event setups) | done, 30 s | §5, §6 |
| e142 | dashboard import (import3) | **gateFailed** at `frameStructure` (both attempts) | §7: cause found, copy-paste fix below |
| e144 | d2 skirt bound study | done (13:31) | d2 (skirt mid) 572.537 / 604.060 / 412.415; no-skirt 572.417 / 602.259 / 410.984 |
| e145 | Monte Carlo on (d2), 20 000 samples | done (14:08) | capped mean **566.85** (P10 552.17, P50 571.78, P90 573.14); uncapped mean **603.72** sd 27.04 (P10 567.93, P90 639.21). Variance (capped): driver 0.83, CFD downforce 0.17, CdA 0.01. Surrogate LOO error 0.38 pts (gate 3) |
| e146 | d2data (traces, kinematics, mass) | done | MR F 0.888 / R 1.016 at ride; bump steer RMS F 0.321° / R 0.031°; RC F 52.1 / R 48.0 mm |
| e147 | floor_study (rpm floor vs gearing) | done, 958 s | §2 |

No job errored. e142 is a gate failure, not a crash.

## 2. e147 floor study — does 13/52 stay best?

**Theory.** In the QSS solver (`powertrain/driveline/wheel_force_at_speed.m`, launch branch), whenever 1st gear's natural rpm is below `launch_rpm` the engine is held at `launch_rpm` by clutch slip. `build_vehicle.m` sets `launch_rpm_auto = true`, which puts `launch_rpm` at the restricted-torque peak (11 101 rpm on (d2)) [S floor_study.m header]. So every corner slower than the 1st-gear sync speed (47.5 km/h at 13/52) is driven at peak torque, as if the driver slipped the clutch through every hairpin. That is **model A**, and it is what every (d2) score so far used. **Model B** turns the floor off (`launch_rpm_auto = false`, `launch_rpm = 4001` = min usable + 1), so the clutch is engaged except below about 17 km/h. Acceleration keeps model A, because a real standing start is a slip launch.

| Final | 1st-gear sync (km/h) | A capped / uncapped / FSG | **B capped / uncapped / FSG** | AX A → B (s) | EN lap A → B (s) |
|---|---|---|---|---|---|
| 13/48 | 51.5 | 571.387 / 602.735 / 411.541 | 569.877 / 597.163 / 406.681 | 69.176 → 69.616 | 66.881 → 67.036 |
| 13/50 | 49.4 | 572.429 / 603.952 / 412.339 | 571.693 / 599.401 / 408.343 | 69.154 → 69.529 | 66.878 → 66.999 |
| **13/52** | 47.5 | 572.537 / 604.060 / 412.415 | **572.073 / 600.402 / 409.190** | 69.148 → 69.458 | 66.881 → 66.974 |
| 13/54 | 45.8 | 572.210 / 603.164 / 411.732 | 571.889 / 600.378 / 409.234 | 69.182 → 69.447 | 66.903 → 66.963 |
| 13/56 | 44.1 | 571.774 / 602.331 / 411.124 | 571.572 / 600.338 / **409.310** | 69.201 → 69.409 | 66.924 → 66.960 |
| 13/58 | 42.6 | 571.276 / 601.439 / 410.479 | 571.153 / 600.084 / 409.230 | 69.219 → 69.371 | 66.949 → 66.969 |
| 13/60 | 41.2 | 570.981 / 600.846 / 410.061 | 570.910 / 599.958 / 409.228 | 69.227 → 69.336 | 66.961 → 66.971 |

In-corner partial slip at 13/52 [C]: slip rpm 6000 → 572.073 / 600.958 / 409.732; 8000 → 572.164 / 601.691 / 410.409.

**Findings.**
1. **13/52 stays best on capped (572.073, +0.18 over 13/54) and uncapped (600.402, +0.02 over 13/54).** FSG prefers 13/56 by +0.12 (409.310). Under B the uncapped curve is flat from 13/52 to 13/56 (spread 0.06 pts), so ratio choice beyond 13/52 is noise-level. **Keep 13/52** [C]; carry a 54 T sprocket as the spare. It costs 0.18 capped and gains 0.04 FSG.
2. **The headline (d2) score is inflated by the floor artefact:** realistic (B) is 572.07 / 600.40 / 409.19 against the quoted 572.54 / 604.06 / 412.42 (−0.46 / −3.66 / −3.23). Quote B for the mentor deck, or quote both, labelled. The MC (e145) and e139/e140/e141 all ran on model A, so their absolute numbers carry the same offset. Their deltas are still valid.
3. Model A also rewards short gearing artificially, because a higher sync speed puts more corners on the peak-torque floor. That is why A peaks at 13/50–13/52 while B is flat to 13/56.

**Proposed MRSolve change (tracked file, needs lead approval; not applied):** in `build_vehicle.m`, set the default to `launch_rpm_auto = false` with `launch_rpm = min_usable_rpm + 1` for every event except Acceleration. Alternatively, gate the launch branch in `wheel_force_at_speed.m` on `v < v_launch_end` (standing start only). Test: re-score (d2) and expect 572.07 / 600.40 / 409.19.

Figure: `figs/MR003A_PERF_001_fig1_floor_gearing.png`.

## 3. e140 final-drive sweep (model A, ARB 262 / 500)
Best single ratio 13/52: 572.537 / 604.060 / 412.415. Top speed at redline: 149.8 km/h at 13/52, 169.3 at 13/46 [C]. §2 supersedes this ranking for the realistic model.

## 4. e140 wing-hole sweep at 13/52 (model A)

| FW / RW | capped | uncapped | FSG |
|---|---|---|---|
| **L / M (lead pick)** | 572.537 | 604.060 | 412.415 |
| L / H | **572.544** | 603.701 | 412.077 |
| M / M | 572.020 | **605.691** | **413.736** |
| M / H | 572.151 | 603.641 | 412.051 |
| H / M | 571.732 | 605.667 | 413.725 |
| H / H | 571.876 | 604.145 | 412.481 |

The lead's L / M is within 0.007 of the capped best. M / M gains +1.63 uncapped / +1.32 FSG for −0.52 capped. **Decision for the lead (reversible, a bolt hole):** keep L / M (capped scale) or run M / M (uncapped / FSG). Recommendation: keep L / M as the baseline, since the capped scale is the team's main benchmark, and use the event table below. Figure `figs/MR003A_PERF_001_fig4_wing_holes.png`.

## 5. e141 setup sheet (baseline r0)

| Item | Value |
|---|---|
| Springs F / R | 65.7 / 43.8 N/mm (375 / 250 lb/in) [S] |
| MR (damper/wheel) at ride | 0.888 F05C / 1.016 RR5 [C] |
| Wheel rate F / R | 51.8 / 45.2 N/mm [C] |
| Ride rate (tyre 135 N/mm) / frequency | 37.4 / 33.9 N/mm; **4.25 / 3.34 Hz** [C] |
| Spring roll stiffness F / R | 706 / 578 N·m/deg [C] |
| ARB optimum F / R | 262 / 500 N·m/deg. **The rear sits on its 500 box bound** (bound-active warning in e142): the rear-bar range should be widened in the next ARB study (ARB workstream) |
| Ride height | front +10 over the map reference (floor front 45.0, FW r4 low point 80.4 true static); packers at 25 mm wheel travel, all corners [S] |
| Camber / toe static | F −3.03° / R −1.58°; toe 0 / 0 [S] |
| Brake bias | 67.2 % model; hard stop 69 % [S] |
| Tyre pressure | 12 psi hot, tune 10–14 [A, FSAE practice; not modelled] |
| Dampers (Öhlins TTX25 C12/R12; LS clicks from closed / HS turns from open) | front LS 4 / HS 0.5 (rebound HS 3.5); rear LS 5 / HS 0 (rebound LS 4 / HS 2.5). Targets ζ LS 0.675, HS 0.35 [C, dyno curves digitised ±15 %] |
| Final drive / wing holes | 13/52; FW L / RW M |
| Shift points | upshifts at 13 500–14 400 rpm (1→2 mean 14 215 AX / 14 210 EN) [C]: the QSS shifts close to the rev limit, as expected for a choked-restrictor engine past its torque peak |

**Event setups (additive deltas [A]):** accel 13/52 + FW L / RW H (+0.04 uncapped); skid 13/46 + FW H / RW M (+0.84); AX 13/52 + FW H / RW M (+0.52); EN 13/50 + FW M / RW M (+1.15). The capped gains are about 0, because the capped score sits at its ceiling. Figure `figs/MR003A_PERF_001_fig2_setup_sheet.png`.

## 6. e141 endurance fuel estimate
- Model: `fuelModelSI`, BSFC field **400 g/kWh [A, uncalibrated until MaxxECU logs]**, 0.745 kg/L. Endurance length about 22 km [S FS 2027 D 7.1.3].
- Weighted over 11 courses: **2.89 kg = 3.87 L**; race time 1443 s.
- Per course: from 3.42 L (fsaen2012) to **4.20 L worst (stage1i_gen2, 22 laps)**. The FSG 2023 layout gives 3.80 L.
- Fuel scales linearly with BSFC, so the tank sizing (FUEL_001) uses the worst course and gives the BSFC break-even.
- Efficiency: not scored (EFmin not supplied). Points vs EFmin/EF_team: 0.8 → 56.3 / 100, 0.9 → 79.0.
- Figure: `figs/MR003A_PERF_001_fig3_fuel.png`.

## 7. e142 dashboard import: gate failure and fix
**Symptom.** `frameStructure gateFailed`: `cross-check failed: tube mass: frame record against the skeleton META row tube_kg (2 decimals) (NaN kg)`. The cornersPack, cadPackage, lapTraces, designRecords and monteCarlo stages never ran.

**Cause.** `solveline/slSkeletonRead.m` line 43 splits on commas and re-joins, so a quoted META value keeps its leading `"`. The r6.3e skeleton row is `META,tube_kg,"29.93 (r6.3d 29.64 + 0.294: DLa-DHb 25.4 x 1.245, 395.7 mm)"`, which contains a comma. `leadingNumber` in `stageFrameStructure.m` then runs `sscanf('"29.93 …','%f',1)`, gets nothing, returns NaN, and the gate fails.

**Fix (tracked file, needs approval; copy-paste).** In `solveline/stages/stageFrameStructure.m`, replace lines 247–249:
```matlab
function v = leadingNumber(t)
t = regexprep(char(t), '^[\s"'']+', '');   % META text keeps the CSV quote when the value holds a comma
v = sscanf(t, '%f', 1); if isempty(v), v = NaN; end
end
```
A more general alternative is in `solveline/slSkeletonRead.m` line 43: use `'text', strip(strjoin(c(3:end), ','), '"')`. That also cleans the quoted `frame` text shown in banners.

**Non-blocking warnings to fix in the same pass:**
- `viewFrameStructure.m` line 73 reads `T.F_design_N`, which the r6.3e pickup-loads CSV doesn't have. Guard it: `if ismember('F_design_N', T.Properties.VariableNames), Fd(ip(k), ic(k)) = T.F_design_N(k); else, Fd(ip(k), ic(k)) = NaN; end`.
- `aeroPackage` view: `Unrecognized field name "fw_elements"` (FW r4 record lacks it).
- The IntakeExhaust page imports **rev H capsules + rev G plenum**, not H2 / plenum r1: point the import at `MR003_ie_capsules_revH2.csv`.
- MASS MISMATCH 315.72 / 320.76 kg between sources: the page uses the scored 315.72. The 320.76 source should be traced in the next mass roll-up.

Re-run after the fix: `cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup; addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash3\code','-begin'); run('runs\_dev\dash3\imp3.m')`. This is a light job; don't start it while RAM is tight.

## 8. Decisions for the lead
1. Which score to quote: realistic model B (572.07 / 600.40 / 409.19, recommended) or A.
2. Approve the two tracked-file fixes (QSS floor default; e142 `leadingNumber`).
3. Wing holes: L / M (capped, recommended) vs M / M (uncapped / FSG).
