# MR003A_HUB_002 — Hubs r2 (front / rear), Midnight Racing RIT Dubai — 22 Nov 2026

**Status: PROVISIONAL.** Hand-checked; a 3D FE of the hub is scripted (`fe_hub.py`) but was not run in this session. Car frame X rearward, Y left, Z up, mm.
Tags [S]/[C]/[A] as in UPR_002. Live spindles in 7075-T6, turned and milled. Each hub sits on the cambered bore axis of its upright.

## 1. Geometry
| Feature | Front | Rear | Note |
|---|---|---|---|
| Journal | Ø65 k5, 2 × 71813 ACD DB (seats dy 0–10 / 35–45), bore Ø50 | Ø80 k5, 2 × 71816 ACD DB (5–15 / 55–65), bore Ø62 | [S r1 1.2] |
| Bearing retention (T 10.2.2 / T 10.2.3) | hub shoulder + ground inner spacer + ring nut M60×1.5 (OD 72) + tab washer | ring nut M76×1.5 (OD 92) + tab washer | no circlips |
| Flange | HF0 at **20 mm outboard** of the wheel plane (r1: 10), web 8 mm at r 60, 12 mm at r ≤ 46 | same | moved so pressed studs get a 12 mm knurl and a head counterbore clear of the bearing-housing face (3 mm labyrinth gap). Rims need a mounting face X ≥ 20; spacer t = X − 20 |
| Wheel interface | 4 × 100 PCD, **Ø57.1 g6 spigot** × 8 (brief / wheels r2) | same | r0/r1 read 56.0 from the Keizer drawing text: turn to 56.0 g6 if the Keizer CAD confirms (B2) |
| Studs (T 2.6.2) | 4 × M12×1.5 class 10.9 solid steel, knurled press-fit (Ø12.2 [A]), steel 60° nuts | same | calc below |
| Disc mount | integral bell r 85–88 with 6 windows, carrier ring r 85–92 in the disc plane (dy 31.8–38.2), 6 floating bobbins M6 at r 89 [A] | same | disc 254 × 6.35 [S r1]; T 10.2.7 OEM floaters |
| Drive (rear) | – | internal spline **W55×2×26 DIN 5480** [A], dy 34–74, for the stub of the outboard tripod housing (drivetrain r1 envelope Ø79 at dy 74–151); stub nut M24×1.5 castellated + cotter pin on an internal web | drivetrain owner to confirm the RCV / Drexler housing variant |
| Mass [C] | 0.779 kg | 0.980 kg | r0 estimate 0.40 / 0.69 + disc bell |

## 2. Wheel studs: T 2.6.2 calculation [C]
- Stress area: At = π/4 (d − 0.9382 p)² = 88.1 mm².
- Preload: Fi = 0.75 At Sp = 54.9 kN (Sp 830 MPa [S Shigley via r0]); torque K d Fi = 132 N m (K 0.20).
- Slip torque: 4 μ Fi r = 1646 N m (μ 0.15 [A], r 50).
- Front: brake torque 729 N m raw (BRK). Slip factor on the **design** torque (×1.5) = **1.51**.
- Rear: drive 513 N m raw; slip factor 2.14.
- Overturning 694 N m F / 964 N m R (LAT20): extra stud tension 7.4 / 10.2 kN design = 13 / 19 % of the preload. No separation.
- Studs in shear only if the joint slips: 67 MPa against 451 MPa.
- The studs are solid steel (T 2.6.2: no hollow studs, so the RCV titanium studs are excluded).

## 3. Journal, flange and spline [C]
- **Journal at the flange-side shoulder.** The bending reverses once per revolution. Goodman with Kf 2.0 [A] against Se 200 [S] and Su 530:
  - F: worst static FoS 11.8 (LAT20, M 668 N m), n 2.62;
  - R: worst static FoS 15.6, n 3.46.
- **Flange-web root** (stud-circle line load, 14 mm lever, 12 mm web):
  - F: σ 52 MPa (LAT20), static FoS 8.7; Goodman n 1.94 at LAT20, 2.65 at LAT_R.
  - R: σ 72 MPa, static FoS 6.3; Goodman n 1.40 at LAT20 (extreme, not a fatigue case), 1.91 at LAT_R.
  - The web root was thickened from 8 to 12 mm in this session because the 8 mm web gave n ≈ 1.3 at LAT_R.
- **Spline W55×2×26** [A], L 40, flank height 0.9 m, load-sharing factor 0.75:
  - flank pressure 21 MPa at the design drive torque 770 N m;
  - allowable 0.3 Sy = 135 MPa [A] for a fixed spline in 7075, so utilisation 0.16.

## 4. Rules table
| Rule | How met |
|---|---|
| T 2.6.1 | Not applicable: 4 studs + 4 nuts, no single centre nut. The hub ring nut has a tab washer (positive locking). |
| T 2.6.2 | Solid steel studs, class 10.9, calculation in section 2 ✓ |
| T 2.6.3 | Steel nuts; aluminium only if hard-anodised and in pristine condition. |
| T 2.6.4 | The hub rotates with the rim. Disc / bell r ≤ 92 against the caliper r ≥ 92.5 (bell r 88: 4.5 mm). |
| T 10.2.2 / T 10.2.3 | Tab washers on both ring nuts, cotter pin on the rear stub nut. No load-bearing circlips. |
| T 10.2.7 | Disc floaters: OEM bobbins as installed by the manufacturer. |

## 5. Open items
- H1. Run the hub FE (`fe_hub.py`: seats fixed; tyre force through the studs and flange; disc force at the bobbins; drive torque on the spline).
- H2. Keizer bore 57.1 or 56.0, and the mounting-face X ≥ 20 against the chosen Keizer offset (spacer t = X − 20).
- H3. Spline / stub interface with the drivetrain owner.
- H4. Disc inner geometry and bobbin count (6 at r 89 [A]).
- H5. Bearing preload and fits from the SKF pages (r1 B3).
- H6. Mass reduction: thinner bell and spokes after the FE.

## 6. Files
`MR003A_HUB_002_HUB_{FL,FR,RL,RR}[_rh].step`, `MR003A_HUB_002_hub_*L_views.png`, `hub.py`, `fe_hub.py`.
