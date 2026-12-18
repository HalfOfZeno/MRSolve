# MR003 steering issue r1 (22 Nov 2026): geometry variant144 + column/mount r1c

**Status:** ISSUED for the geometry (tie-rod points, rack position, column joint points). **PROVISIONAL:** the rack clamps and their foot clearance, pending NARRco rack measurements (housing OD and section, clamp outline, pinion tower). Lead approval 22 Nov: "issue now, clamps provisional".

**Conventions:**
- Car frame: X rearward from the front axle, Y left, Z up, mm. `_rh` = SolidWorks copy (Y_sw = −Y).
- Tags: [S] sourced, [C] computed, [A] assumed.

## 1. Geometry (variant144, adopted 21 Nov, J 69.25)

| Point | X | Y | Z | Change from r6.3e as issued |
|---|---|---|---|---|
| TRI_L / R | −122.72 | ±144.75 | 309.141 | rack +3.251 X, +1.074 Z |
| TRO_L / R | −104.819 | ±554.834 | 340.328 | upright steering arm |
| Rack axis centre | −122.72 | 0 | 309.141 | RK / RS frame nodes follow the rack |

**Consequence for the frame:**
- The RK / RS nodes move with the rack (+3.25 X, +1.07 Z).
- The frame FE re-run (`st_issue_report`) gives 0 FAIL and K 925.3 / 839.6 unchanged. Rack members: PU-RK 0.217, RK-RS 0.327 utilisation. [C]
- **The skeleton must be amended**: the r6.3e CSV still holds the as-issued TRI / TRO / RK / RS rows. File: `MR003_steering_issue_r1_hardpoints.csv`.

**Kinematics (corner solve, MRSolve `evaluateCornerR`, e083 / st_issue):** [C]

| Quantity | Value | Basis |
|---|---|---|
| Ackermann, FL (outer / inner) | 10.0 % (mean 10.9 %) | lead target about 10 % |
| Bump steer RMS (heave ±30) | 0.281° | toe at +30 mm: −0.748° |
| Tie-rod angle | 10.0° | NARRco end 10° |
| Outer wheel at full rack (±33.84 mm) | 23.51° | hairpin needs 21.77°, reached at 62.67 mm of rack travel |
| Rack c-factor | 101.65 mm/rev [S NARRco Mk II 11.4 T15] | hairpin at about ±111° of handwheel; full lock ±119.8° |
| Overall ratio (handwheel / mean road wheel at full lock) | about 5.0 : 1 | |
| Frame / link clearance | 3.11 mm (PU_L-RK_L); rocker and links 7.88 mm (upper wishbone front leg) | |

**Tie rods:**
- 15.875 × 0.889 4130 tube, AM-M8T rod ends; 411.7 mm centre to centre.
- Euler, pinned: P_cr = π²EI/L² = 9.87 × 205,000 × 1,179 / 411.7² ≈ **14.1 kN**.
- Maximum design TRO load is 1,283 N (combined braking + lateral), so **SF ≈ 11**. [C]

**Upright loads (front, variant144):** `MR003_front_upright_loads_r6p3e_steer.csv` (70 rows, 14 cases; statics closure 4e−10 N). Peak design loads:
- contact patch 4,761 N
- upper ball joint 4,676 N
- lower ball joint 8,571 N
- TRO 1,283 N

## 2. Column and mount r1c (wheel centre X 290)

**Layout:** the wheel centre moves to (290, 0, 605). The rim plane is tilted 20° (top rearward) and the D220 wheel is unchanged. Wheel, QR and upper column are the r1b parts shifted **+50 mm in X** along the same 20° axis.

| Joint | Point | Angle | Type |
|---|---|---|---|
| U1 | (100.0, 0, 674.15) | 28.0° | single, 3/4 in DD |
| U2 | (−77.32, 0, 649.23) | 54.0° (27 + 27) | double Cardan, 3/4 in DD |
| U3 | (−140.72, 0, 530.0) | 28.0° | single; lower shaft vertical, coaxial with the shifted pinion |

**Shaft lengths:** U1–U2 179.1 mm; U2–U3 135.0 mm; U3 to the pinion coupling 178.3 mm. Upper column from the QR boss to U1 is 25 × 2.5 4130.

**Constant velocity:**
- All joints lie in the XZ plane. U1 = U3 = 28° cancel, and the double Cardan cancels itself.
- With yokes in phase, the theoretical output error is **0.000° p-p**; one uncancelled 28° single would give 7.13° p-p. [C, `cv.py`]
- U-joint working angles are inside the usual catalogue limits for steel 3/4 DD joints (about 35° single, about 70° double) [A: catalogue class; confirm on the chosen supplier's sheet].

**B1c mount:**
- Two 6005-2RS (25 × 47 × 12) in a 6061 housing tube (OD 58, bores 47 H7), at axial stations 70–82 and 122–134 mm from the wheel centre (span 52 mm).
- Two 19.05 × 1.245 4130 struts from housing ears to 3 mm 4130 tabs on the FB nodes (144.72, ±108.07, 689.95).

**Clearances (CAD):** [C]
- to the front-hoop top tube: housing 21.3 mm, column 15.8 mm, U1 9.6 mm, cover 9.8 mm, bearing 26.4 mm
- 95th male knee to rim: 43 mm (compliance r3b)

**Rules at X 290 (compliance r3b):**
- T 2.8.6: wheel ≤ 250 mm behind the FH rear surface, margin 80.7 mm. PASS
- T 2.8.8: rim top below the FH top, margin 10.6 mm. PASS
- With the 30 mm hub spacer for small drivers (compliance r3b): T 2.8.6 108.8 mm behind the FH; T 2.8.8 20.9 mm below the FH top.

**T 5.9.1 cover (concept):**
- 5052 1.5 mm shell around U1 → U3 with a 32.5 mm inner radius, cut at X 120 ahead of the front hoop.
- Split top / bottom, 4 × M5 to the B1c housing and the bulkhead-support tubes.
- It shields the moving column parts between the front hoop and 100 mm behind the pedals.
- Body `STR_cover_T591_5052_1p5`.

## 3. Files
- `MR003_steering_r1c.step` / `_rh.step`: 82 bodies. Wheel and QR (r1b, +50 X), upper column, 2 × 6005, B1c housing, struts, ears, FB tabs, U1, U2, U3, shafts, variant144 tie rods with rod ends, T 5.9.1 cover.
- `MR003_steering_issue_r1_hardpoints.csv` / `_rh.csv`.
- `r1c_bodies.json` (volume, material, bounding box per body).
- Scripts: `col.py` (layout), `cv.py` (phasing), `build_r1c.py` (CAD).

## 4. Still provisional / open
1. **Rack clamps:** top-hung clamps on the RS stubs. Foot clearance is 28 mm (95th male) and 6 mm (5th female) on the r3b drivers. Re-check on the measured NARRco housing.
2. **Rack placeholder solid:** move it +3.25 X / +1.07 Z in the assembly.
3. **U-joint supplier:** pick it and confirm the envelopes (modelled as Ø38 × 56 single, Ø44 × 98 double [A]) and the DD shaft sizes.
4. **FS rules question:** T 2.8.9 (rack on front-bulkhead-support tubes), already in the compliance list.
