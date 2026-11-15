# Real FS / FSAE track library

Built 8 Nov 2026 from user-supplied OptimumLap tracks (.OLTra), the FSG 2006 autocross pylon files, a digitised
FSG 2023 layout plot, and open datasets (OptimumLap-VMS, OpenLAP GPL-3.0, fsd_racetrack_dataset LGPL-3.0, FSAE-J
simulator). Each `<source>/<slug>.csv` holds `s_m, kappa_1pm, x_m, y_m[, kappa_raw_1pm]` on a ~1 m mesh (+kappa =
left turn, build_track convention); the `.json` beside it carries provenance, licence, method, validation, confidence
and the FS 2027 D 6.1 / D 7.1 checks. `index.csv` lists every track with its scoring tier and pool weight.

Load in MATLAB: `[tracks, w] = real_track_set(fullfile(root,'data','tracks'), 'endurance')` (track/real/).
Parsers and the Python port of generateRuleTrack used for the comparison: tools/tracks/.

## Tiers
- A (scoring ensemble, all pass every checked FS 2027 limit): endurance fsg2023_layout (weight 2), fsaen2012,
  fsg2010, fsaem2014, fsaea2011; autocross fsg2012, fsaen2013, fsg2023_layout run open.
- B (half weight or sensitivity runs): fsa2012, fsg2012_endurance, fsaen2019 (two digitisations), fsc2011,
  fsg2006_autocross, fsaej2019 (racing line).
- X (not for scoring): FSD driverless test loops, non-FS courses, the unusable 2019 Michigan AX file.

## FSAE Japan (added 15 Nov 2026, tools/tracks/build_fsaej_v2.py, FSAEJ-simulator v2.1.0)
- fsaej2024_ase_endurance_ailine (tier B, 0.5): Aichi Sky Expo, the FSAE-J venue since 2024. AI racing line, 1022 m,
  passes every checked FS 2027 D 7.1 limit (57 m longest straight, 10.7 m outside turning diameter at 3 m width,
  2 slaloms 8.8-10.8 m); very tight: 12 hairpins, 37 corners/km, 82 % of the lap in corners; proxy 13.6 m/s.
- Ecopa endurance in v2.1.0 is bit-identical to fsaej2019_endurance_ailine (not added twice).
- fsaej_ecopa_acceleration_ailine / fsaej_ecopa_skidpad_ailine (tier X): the AI lines include the run-up and return
  roads (open paths, 1.46 / 0.91 km) - visualisation only; scored acceleration / skidpad use the rule geometry.
- The AI side distances (0-100 m) run to the car-park walls, not cones: no width information.

## Validation
- OLTra format reverse-engineered (.NET header; three int32 N + float64 blocks: length, radius (0 = straight),
  direction (+1 = left)); matches stored statistics to 1e-6 where present; metres.
- FSG 2023 digitised per axis (plot not axis-equal), ~0.35 m 1-sigma.
- Logged OptimumLap laps do not close: their s/kappa is reliable, their x/y is a closure-corrected reconstruction.

## Generator comparison (Python port of generateRuleTrack, proxy car; see generator_stats.csv)
1. No hairpins: drawCourse rejects vertex turns > 140 deg; real courses have 13.5 % (END) / 22 % (AX) of corners
   >= 135 deg (3-5 per km, apex R 4-16 m). Add a 150-200 deg turnaround feature.
2. Too many slaloms: 7-8 per generated course vs 0-2 real (Michigan 2024 maps: 2). Cap at 2.
3. FSAE straight limits (45/60, 61/77 m) and average-speed bands make generated courses ~14 % slower than real ones;
   use FS 2027 80 m straights and calibrate speed to MRSolve's own lap time on the tier-A courses.
4. Lap length: keep the FS ~1 km endurance target. (FSAA 2026 ran more than 23 laps, so its lap was at most ~0.95 km;
   the 18-lap / 1222 m figure applies to FSG 2026, not FSAA.)
5. Minor: width 3.0 m; AX slalom 7.5-12 m; cite FS 2027 D 6.1 / D 7.1 instead of FSAE D.11 / D.12.

## Tmin transfer (speed_transfer.csv)
FSAA26 CV endurance winner: 22 km / 1346.5 s = 16.34 m/s; proxy median on real endurance courses 17.34 m/s
(winner/proxy 0.942, +-10 % across courses). Autocross/endurance speed: FSG26 (same layout) median 0.99; across
separate layouts in the library 0.86 (older FSAE AX layouts tighter).
