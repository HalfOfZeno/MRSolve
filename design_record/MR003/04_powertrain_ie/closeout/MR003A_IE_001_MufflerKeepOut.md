# MR003A_IE_001 — Muffler / tail vs the T 2.1.3 rear keep-out and the rear suspension (H2 → H2a)

22 Nov 2026. FS 2027 v1.0 (`/home/claude/rules/FS_Rules_2027_v1.0.txt`, copy of the Project doc). Car frame: X rearward from the front axle, Y left, Z up, mm. Tags: [S] sourced, [C] computed, [A] assumed.
Inputs: frame r6.3e skeleton; IE **rev H2** STEP `C:\MR003_CAD\ie\MR003_intake_exhaust_revH2_rh.step` and capsules `ie\plenum_r1\MR003_ie_capsules_revH2.csv`; wishbones r1; RR5 release `MR003A_SUS_003_RearActuationRR5.step` (pushrod, mount, TTX25); rear rocker **r2** (`MR003_susp_r2/rocker/`); real tyre Hoosier 43167 on 13×8 (`MR003_susp_r2/wheels/`).

## 0. The brief's premise is out of date
The rev G problem in the brief (muffler Ø125 × 300 on axis X 1640–1940, Y −355, Z 480, 20–25 mm inside the T 2.1.3 zone) was already solved in **rev H2**, which is the issued IE geometry in master handoff r1 §5A. H2 is the brief's candidate (c): a transverse can behind the rear bay. Two gaps were still open on H2:
- it had only been checked on frame r6.3d;
- three moving-part gaps were below the 40 mm IE design constraint ("40 mm to suspension links over ±30 mm travel" [S `MR003_ie_revH_status.md` §2]): tail to upper wishbone 32.4, rocker r1 34.5, damper eye 35.3.

This note re-checks H2 on r6.3e with the real tyre and RR5 / rocker r2, then fixes it as **H2a**. **The SolidWorks assembly still holds rev H1** (handoff §5); H1 is the version that sits inside the zone, so the swap to H2a must go in the final batch.

## 1. T 2.1.3 rear keep-out (rule text, FS 2027 T 2.1.3)
- Zone A: within 75 mm fore and aft of the rear tyre OD, laterally outboard of the inboard tyre plane, ground to 700 mm.
- Zone B: from the rear-tyre top up to 700 mm, from the inboard plane 150 mm inboard, bounded longitudinally by zone A.
- Real tyre [S wheels r2]: R 261.6, centre Z 255.832, so the loaded top is Z **517.4**. Inboard face |Y| **485.4**.
- Band X 1550 ± 336.6 = **1213.4–1886.6**. Zone B spans |Y| **335.4–485.4**, Z 517.4–700 [C].

## 2. Candidates (same can, 125 × 300 = 3.68 L gross, so the acoustic basis is unchanged)

| Candidate | Result [C] | Verdict |
|---|---|---|
| (a) rev G can moved inboard to outer edge |Y| ≤ 335.4 (axis |Y| ≤ 272.9, X 1640–1940, Z 480 ± 62.5) | Can bottom Z 417.5 sits over rocker r2 (|Y| 201–349, Z up to 382 at droop): about 35 mm vertical, under 40. It also lands on node PM (|Y| 255, Z 349) and the S1 swan-neck clevis tabs on PM (Z ≈ 401) and the pylon rising from them: hard clash | Rejected |
| (b) oval can at the rev F height Z 450, outboard | Rev F crossed the upper-wishbone rear leg. H2 study: the outboard, below-tyre-top cans were at best −9 mm short of the requirements [S handoff §5A.3] | Rejected |
| (c) transverse can behind the rear bay = **H2** | Passes every rule (below). Moving-part gaps 33.0 / 39.5 / 40.2 under 40 | Needs the H2a lift |
| **(c′) H2a** = H2 with the frame-hung tail and can lifted | All rules pass; every hot surface ≥ 40.9 mm from the suspension over the physical travel | **Recommended** |

**H2a definition** (`scripts/h2a.py`). Vertical lift dz(X), piecewise linear on the tail stations:
- C1 (X 1316.2): +0
- C2 (1358.0): **+5**
- C3 (1770.6): **+10**
- C4 (1849.1): **+5**
- can and outlet: **+5** (can axis Z 458.75 → **463.75**, outlet tip (1931.6, −46.5, 463.8))
- the shields follow the tail

Engine-fixed headers, collector and slip joint (1240.9, −178.0, 227.0) are unchanged. Bends stay R 76.2: the slope changes by at most 10 mm over 412 mm. Mass is unchanged. Gross can volume unchanged, 3.68 L [C].

## 3. Results, H2 vs H2a (r6.3e, real tyre, rear-left suspension with the exhaust mirrored; 1.5 mm point sampling, ±1.5 mm)

**Travel:** sweep −29.7 to +31.2 mm, 38 poses. The physical range is **−20.5 / +31.2**:
- droop: the TTX25 tops out at 200 mm eye to eye [S Öhlins via rocker r2 note], about −20.5 mm wheel travel (damper length in the sweep is 203.8 at −24.75);
- bump: packers at +25 in normal running [S handoff §5].

| Gap (hot surface to moving part) | H2 at −20.5 / +25 | H2 at −20.5 / +31.2 | **H2a at −20.5 / +25** | **H2a at −20.5 / +31.2** | Need |
|---|---|---|---|---|---|
| tail – upper wishbone (rear leg, near (1625, ±380, 374)) | 35.3 | 33.0 | **43.3** | **40.9** | ≥ 40 |
| can – damper rod-end / eye at droop | 39.5 | 39.5 | **43.9** | **43.9** | ≥ 40 |
| can – rocker r2 at droop | 40.2 | 40.2 | **44.4** | **44.4** | ≥ 40 |
| tail – upper wishbone inner rod ends | 44.7 | 44.5 | 46.6 | 46.4 | ≥ 40 |
| tail – rocker / pushrod / damper body | ≥ 68 | ≥ 68 | ≥ 75.9 | ≥ 75.9 | ≥ 40 |
| lower wishbone, toe link, pushrod mount | ≥ 96 | | ≥ 96 | | ≥ 40 |
| vented guard (44 °C, not a hot surface) – upper wishbone front leg | 18.2 | | **20.5** | | ≥ 15 + 4 mechanical [A, same basis as the frame-tube rule] |

At the non-physical −29.7 mm droop, H2a can–damper is 34.8: unreachable because of the damper top-out. **Keep the TTX25 as the droop stop.** If a longer damper is ever fitted, add a droop strap at −20 mm.

**Rules and static checks (H2a):**

| Check | H2 (r6.3e) | **H2a** | Limit / note |
|---|---|---|---|
| T 2.1.3 zone B, tail (C4 top, (1842.6, −333.8, 488.5)) | 34.2 | **28.9** | > 0. Worst H2a point |
| T 2.1.3 zone B, can (lateral, |Y| 301.5 vs 335.4) | 33.9 | **33.9** | > 0 |
| T 2.1.3 zone B, guard (1569.8, −360, 484.5) | 40.5 | **33.0** | > 0 |
| T 2.1.3 zone A (|Y| ≥ 485.4) | nothing outboard of |Y| 410 | same | PASS |
| CV 3.1.2 outlet rearward | X 1931.6 = 381.6 behind the axle | same | ≤ 450: **margin 68.4** |
| CV 3.1.2 outlet height | top Z 484.2 | **489.2** | ≤ 600: **margin 110.8** |
| CV 3.1.1 outlet aim | straight rearward at Y −46.5, behind the driver (head X ≈ 1007) | same | rear-exiting: PASS |
| CV 3.1.3 shield | guard X 1233–1581 covers the tail outboard of the chassis side ahead of the axle | same | PASS, only if the guard ends are vented (44 °C vented, 100–107 °C sealed [S handoff §5A.3]) |
| CV 3.1.4 | rigid sheet shields, no wrap | same | PASS |
| CV 2.2.3 fuel ≥ 50 mm | tank r3 ≥ 50 to every exhaust part (no hit inside 50 [C ie3 parts check]); rail ≥ 198 (centreline 212.4 − 14.1 half-diagonal) | same | PASS |
| Frame tubes ≥ 15 + 4 | tail 26.6 (M8_R-CU_R / main hoop); can 54.5 (DHb-PM_R) | tail 26.6; can 55.9 | PASS |
| Guard notch to tube | 6.0 | **5.3** (M8_R-CU_R) | Cool part. Fit the notch grommet (silicone edge trim, 3 mm) so it is a support, not a rub point |
| S1 pylon / RW clevis (static) | 33.7 / 34.9 | ≥ 33.7 (lift moves away) | PASS. Reflective patch on the S1 rear edge if CFRP (handoff §5A.7) |
| T 2.2.1 static ground clearance | lowest IE Z 105.2 | same | ≥ 30 |
| CV 3.2 noise | can 125 × 300 = 3.68 L gross; internals not designed | same | **OPEN** until a sound test; volume basis unchanged |

## 4. Decision for the lead
**Adopt H2a** (recommended): +5 / +10 / +5 mm lift on the frame-hung tail and can. This gives ≥ 40 mm hot gap to every suspension part over the real travel, keeps T 2.1.3 at 28.9 mm, and keeps CV 3.1.2 at 68.4 / 110.8 mm. The alternative is H2 as issued with a reflective heat shield on the upper-wishbone rear leg, which accepts a 33 mm gap. This is reversible: the hanger heights set it.

## 5. Files
- `MR003A_IE_001_capsules_revH2a.csv`: revH2 capsule CSV with the H2a rows (tail, shields, can, outlet lifted; status `deliver H2a`).
- `figs/MR003A_IE_001_KeepOut_side_plan.png`: side and plan views with the T 2.1.3 zones and CV 3.1.2 limits.
- `MR003A_IE_001_sweep_H2.csv` / `_H2a.csv`: per-pose gaps (columns body|exhaust part).
- `scripts/` (`h2a.py`, `sweep_rear.py`, `static_h2.py`, `out_h2a.py`).
- STEP: H2a = H2 STEP with the frame-hung bodies translated per dz(X). Build it in the swap batch from the capsule CSV; the tail is regenerated by the H2 builder in `/home/claude/ieH2b/` (not present in this container).
