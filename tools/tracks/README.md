# Track-library parsers (MRSolve)

Python 3 (numpy, scipy, scikit-image, opencv, matplotlib, openpyxl). Run from this folder, in this order
(`-I` keeps the downloaded data out of the import path):

```
python3 -I build_segment_tracks.py   # OptimumLap .OLTra + OpenLAP shape sheets -> data/optimumlap, data/openlap
python3 -I build_fsg2006.py          # FSG 2006 AX boundaries/ideal line          -> data/fsg2006
python3 -I digitise_plot.py          # FSG 2023 plot image                         -> data/fsg2023 (+ overlay png)
python3 -I build_conemaps.py         # fsd_racetrack_dataset cone maps             -> data/fsd_conemaps
python3 -I build_fsaej.py            # FSAE-J 2019 Assetto Corsa AI line           -> data/fsaej
python3 -I analyze.py                # stats.csv, generator_stats.csv, speed_transfer.csv, figs/, analysis_summary.json
python3 -I make_index.py             # index.csv (ensemble tiers/weights)
```
External repos are expected under `../ext/` (git clones of podhrmic/OptimumLap-VMS, caltech-fsae/OpenLap,
iv461/fsd_racetrack_dataset, JSAE-ARCHIVES/FSAEJ-simulator).

| file | what |
|---|---|
| `oltra.py` | OptimumLap `.OLTra` reader. .NET BinaryWriter layout: version/dates/GUID/name/config strings, then three `int32 N + N float64` blocks (segment length, radius with 0 = straight, direction +1/-1/0), then (v1.0.5) named statistics (`key,key,label,unit,True/False, 2 bytes, float64`). Blocks are found by the N / N / N self-consistency, so header variants do not matter. `validate()` compares with the stored `totallength`, `mincornerradius`, `averagecornerradius`, `percentstraight`, `percentleft/right`, `longeststraight` (= longest *single* straight segment). Direction +1 = LEFT (from percentleft/right). Units: metres. |
| `geom.py` | shared geometry: exact heading integration of segment lists, spline fit of x,y (s = N noise²) with uniform-arc-length resampling, 1 m node mesh with segment-averaged curvature (build_track.m convention), heading-preserving curvature floor R >= 3 m (= import_gps_track.m `min_radius_m`), minimum-norm closure correction (Gauss-Newton on heading + x + y), CSV/JSON writer. |
| `trackstats.py` | feature segmentation (straight = R >= 60 m, corner runs, hairpins >= 135 deg, slalom detector), FS 2027 D 6.1 / D 7.1 rule check, speed proxies A (v = min(sqrt(mu g/abs(kappa)), 30), mu = 1.6) and B (QSS point mass: +0.9 g / 214 W/kg drive, -1.5 g brake, friction ellipse, 30 m/s cap). |
| `build_segment_tracks.py` | OLTra + OpenLAP builder; validation against own or OptimumLap-VMS twin metadata. |
| `build_fsg2006.py` | centreline = midline of the pylon boundaries (normals of the ideal line intersected with both polylines, iterated), plus the generator slalom weave superposed at the 4 pylons; ideal line kept separately. |
| `digitise_plot.py` | axis-calibrated plot digitiser (axes box + major grids -> per-axis linear fit, colour mask, skeleton, spur prune, ordered loop walk, spline). |
| `build_conemaps.py` | cone map (YAML) + annotated boundary IDs -> centreline. |
| `build_fsaej.py` | Assetto Corsa `fast_lane.ai` (v7) reader -> racing line. |
| `gen_rule_track.py` | faithful Python port of `track/generateRuleTrack.m` feature sampling (for comparison only). |
| `analyze.py`, `make_index.py` | library statistics, generator comparison, speed transfer, ensemble index. |

MATLAB side: `../matlab/load_real_track.m` (CSV+JSON -> build_track schema) and `../matlab/real_track_set.m`
(tier-filtered set + weights from `index.csv`).
