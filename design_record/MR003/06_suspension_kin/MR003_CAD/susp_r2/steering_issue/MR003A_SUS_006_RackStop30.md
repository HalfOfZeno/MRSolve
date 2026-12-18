# MR003A_SUS_006_RackStop30 — rack travel stop ±30.0 mm (22 Nov 2026)

Lead decision 22 Nov (provisional, reversible): positive rack stops at ±30.0 mm (was design ±33.84, NARRco maximum ±36.63). TRO stays at the r1c location (−104.819, ±554.834, 340.328). Car frame X rearward, Y left, Z up, mm; FS Rules 2027 v1.0. [S] sourced, [C] computed, [A] assumed.

## Stop specification
- Travel ±30.0 mm from rack centre, both directions, each stop a positive steel-to-steel stop on the rack (T 2.8.3), set ±0.25 mm [A tolerance]; rack ratio 101.65 mm/rev [S NARRco] → steering-wheel lock ±106.2° (was ±120°).
- Implementation [A, to confirm on NARRco's drawing]: stop collars / spacers on each rack bar inside the boots, or shimmed housing-end stops; locked per T 10.2 (no thread adhesive as the only locking).

## Wheel angles at full lock, ride height [C, r6.3e + r1c kinematics]
| | rack ±30.0 (new) | rack ±33.84 (old) |
|---|---|---|
| outside wheel | 20.63° | 23.36° |
| inside wheel | 21.44° | ≈ 24.5° |
| Ackermann | 10 % (near parallel) | — |

## Clearance (front left, rack −30…+30 × travel −25…+32.7, 407 poses) [C]
- Tie rod (r1c) to the rim inboard lip: **2.93 mm** min (outside wheel, rack −30, full droop −23.5); 5.33 at rack 25, 7.73 at 20, 13.66 centre / inside wheel.
- Pushrod 12.8 to rim; upper wishbone 18.5; lower wishbone 32.0; pushrod mount 38.4; tyre to all parts ≥ 10.6.
- **T 2.6.4 (≥ 5 mm radial, non-rotating part to rim, static, any steer and ride height): NOT met at rack 30 (2.93 mm).** 5.0 mm is reached at rack ≈ ±25.7 mm (outside wheel ≈ 18°). The ±30 stop alone does not make the car legal unless the real Keizer inboard lip is ≥ 2.1 mm further out than the model (barrel r 159 [A from the uprights basis], lip face 108.1 mm inboard [A, 8.0 in bead width + 6.5 flange]). Measure the lip (radius and axial face position) before scrutineering; if it does not recover ≥ 2.1 mm, the options are a stop at ±25.7 or a TRO change (excluded by the lead for r2).

## Turning radius and the 9 m hairpin [C]
D 6.1.1 / D 7.1.1: minimum turning diameter on the track 9 m (D 1.1.10) → 4.5 m radius.
Turn centre from the outside front wheel's axle line on the rear-axle line (zero slip; most favourable of the two front wheels, the near-parallel steering puts the inside wheel's centre 0.9 m further out):
| | rack ±30 | rack ±33.84 |
|---|---|---|
| outside front contact-patch radius | 4.47 m | 3.99 m |
| outside tyre outer edge radius (kerb-to-kerb) | **4.59 m** (diameter 9.19) | 4.11 m (8.21) |
| FW endplate outer corner radius (wall-to-wall) | 4.97 m | 4.52 m |
**Hairpin check: kerb-to-kerb 4.59 m > 4.5 m by 0.09 m → the car cannot take a 9 m hairpin on geometric steer alone at ±30;** it relies on slip / a 3-point line, and the wing corner needs ≈ 5.0 m. At ±33.84 it was 4.11 m (pass). Low-speed slip angles of 1–2° reduce the path radius, but this is not a margin to design on.

## Consequence
±30 trades T 2.6.4 from 1.1 → 2.9 mm (still short) for hairpin capability (pass → marginal fail). Recommend the lead re-decide with the measured Keizer lip: if the lip gives ≥ 2.1 mm, ±30 is T 2.6.4-legal but the hairpin is marginal; a slimmer outer tie-rod end / TRO move recovers both.

Files: lock.py, lock_rack30.json, clr_front_sweep_rack30.csv, clr_front_rack30.json.
