# MR003A_FRM_007 — Independent beam FE cross-check of the r6.3e frame (torsion + member stresses)

Midnight Racing, RIT Dubai — MR003, FS 2027. 22 Nov 2026. This cross-check was run instead of a SolidWorks beam study.
Ran in the cloud container (Python 3.13, numpy 2.5 / scipy 1.18). Nothing was run on the laptop.
Car frame: X rearward, Y left, Z up, mm.
Tags: **[S]** sourced (file or reference given), **[C]** computed by this check, **[A]** assumed.

Files (in `C:\MR003_CAD\closeout\` and `/mnt/user-data/outputs/MR003_closeout/`):
- `MR003A_FRM_007_IndependentBeamFE.py`: the script. It reads the skeleton CSV and `e062_r63e_final.mat` and writes everything below.
- `MR003A_FRM_007_deformed_utilization.png`: 1920 × 1080, iso and side views.
- `MR003A_FRM_007_members.csv`: utilization for every member, from this FE and from MRSolve.
- `MR003A_FRM_007_results.json`: the full results.
- `MR003A_FRM_007_console.txt`: the run log.

---

## 1. Verdict

| Quantity | MRSolve e062 [S] | This FE, MRSolve definitions [C] | Difference [C] |
|---|---|---|---|
| K, engine in (N·m/deg) | 925.3 | 925.6 | +0.02 % |
| K, engine out (N·m/deg) | 839.6 | 839.8 | +0.03 % |
| Worst static U (F1_R–FL1_R) | 0.959 | 0.959 | −0.0003 |
| Worst buckling U (F1_L–F1_R) | 0.239 | 0.239 | 0.0000 |
| Members with U > 1 at the gusset tip | 0 | 0 | — |

**The MRSolve r6.3e torsion and strength results are confirmed.** No difference is above 5 %, so there is nothing to explain at the baseline.

The new code was written separately from MRSolve: its own element, assembly, release condensation, inertia relief and stress recovery. It shares only MRSolve's *definitions*: the boundary conditions, the engine stand-in and the load vectors.
- Over all 110 tube elements and all 14 cases, the utilization agrees with MRSolve to within 2.4 × 10⁻⁴ (mean 8 × 10⁻⁵) [C].
- In torsion, the largest difference in the displacement field is 0.0015 mm out of a peak of 7.54 mm [C].

Five things this check does **not** clear. They are explained in §6:
1. The weld allowable basis is still open. On the FS T 3.2.4 welded value of 180 MPa [S skeleton PARAM SY_WELD], **21 tube members are over 1**. The worst is F1_R–FL1_R at 1.63 [C]. The pass depends on the 305 MPa assumption.
2. The **removable (bolted) main-hoop braces are not in K**. Modelled as ball-jointed MB–CT braces, K drops to **873.8 / 799.0 N·m/deg (−5.6 % / −4.8 %)** [C].
3. MRSolve has a lumped-mass bug: **53.1 kg of phantom engine stand-in tube mass** sits in the inertia relief. Fixed, it raises F1_R–FL1_R from **0.959 to 0.970** [C]. It is still below 1. A copy-paste fix is in §6.3.
4. The loads are MRSolve's own (frameLoadCasesFE). They were re-solved here, not re-derived.
5. Both models use rigid, centre-line beam joints. A physical twist test is the only real check of the absolute K.

---

## 2. MRSolve torsion and strength definitions (read from the laptop, read-only)

| Item | MRSolve definition [S] | Source |
|---|---|---|
| Solver | Direct stiffness, 12-DOF Euler–Bernoulli beams (`bfeElement`), round tube, J = 2I | `structure/bfe/bfeElement.m`, `runs/_dev/mhb/mhbTorsion.m` |
| Torsion load | 1000 N·m. A vertical couple on each pickup-host node pair, equal force per node: +Fz on the left (+Y) node, −Fz on the right. Front set PL, PU, F7, F8; rear set CL, CU, PB, PM with the opposite couple (free-free, self-balanced) | `mhbTorsion.m` `couple()`, e062 `F.M.loads` |
| Supports | 3-2-1 against rigid-body motion only: M1_L (ux uy uz), M1_R (ux uz), PB_L (uz). Reactions ≈ 0 | `mhbTorsion.m` STEP 6 |
| K | Energy definition K = T²/(2U) = T / Δθ, where Δθ is the force-weighted mean of (front − rear) pair rolls. A pair roll is (uz_L − uz_R)/(y_L − y_R). Also `Kpair` = the plain mean of the pair rolls | `mhbTorsion.m` STEP 8 |
| Material | Torsion: E 200 GPa, ν 0.3 → G 76.9 GPa (the comment cites FS T 3.2.4). Static: E 200 GPa, G 77 GPa | `mhbTorsion.m`, `mhbFrameFE.m` |
| Joints | Rigid (welded), with end releases by static condensation, k' = k − kC(CᵀkC)⁻¹Cᵀk | `mhbRelease.m` |
| Engine-in releases | Front boss links M8_R–EA, ME_R–EA, M8_L–EB, ME_L–EB: a ball joint plus a hinge about the member axis at the boss end. Together these free all three rotations (pinned front bosses). Rack housing RS_L–RS_R: ball at both ends plus a torsion release at RS_L (a pin-pin bar) | `r6p3e_final.mat` `r63e.rel` (11 entries) |
| Engine model | 15 members, 80 × 6 tube, joining every pair of the 6 bosses EA EB EC ED ELa ELb. Boss links are solid rods: LNKB 12.4 (M8–EB, M8_R–EA) and LNK 12 (ME–EB, ME_R–EA). The diff-carrier plates are 6 LNK rods (DHa–EC, DLa–ELa, DHa–ELa, DHb–ED, DLb–ELb, DHb–ELb) | e062 `res(2).F` |
| Engine-out | The 15 `engine` members are deleted. Links and plates stay. Only the rack releases are kept (`E.rel(end-2:end)`), so the front boss links become welded stubs | `mhbR63e2.m` line 18 |
| Static cases | 14 cases: 6 lap-sim ggv peaks plus 8 one-wheel 3 g bump / 3 g + 2 g curb design cases. Pickup forces are applied at the host nodes with the tab-offset moment, plus the chain pull. Inertia relief uses lumped masses (313.1 kg total) | `frameLoadCasesFE.m`, `mhbStrength.m`, e062 `Q.LC`, `Q.nodeMass` |
| Strength model | The torsion model (engine in) plus an engine CG node (ENG_COM 1316.25, 0, 267.59) tied to EA EB EC ED by 60 × 6 massless members | `mhbStrength.m` |
| Allowable | Sy 305 MPa (the weld basis: "305 assumed; T 3.2.4 180 MPa open"). SF 1.5 on recurring ggv cases → 203.3 MPa. SF 1.15 on rare design cases → 265.2 MPa | `mhbR63e2.m` `so.Sy = 305`, `mhbStrength.m`, e062 `Q.allow` |
| Stress | σ_VM = √((\|N\|/A + M·c/I)² + 3τ²), with τ = T·c/J and c = D/2. No transverse shear term | `mhbStrength.m`, `bfeGussetCredit.m` |
| U_STATIC | `utilG`: σ_VM at the gusset tip. The bending moment is interpolated linearly between the end moments at min(80 mm, L/2) from each end. This is applied to *every* member, whether its end is "hot" or not. The node-end value is reported as `util` and marks the hot ends | `bfeGussetCredit.m` |
| Buckling | Euler, K 0.8, SF 2 on the unfactored compression. Effective length = the run between brace points (collinear 2-element nodes merged) | `mhbStrength.m`, `mhbFrameFE.m` `bucklingLengths` |

---

## 3. Method of this check

**Element.** The local stiffness is the 12-DOF 3-D beam (axial EA/L, torsion GJ/L, two Hermite bending planes), with an optional Timoshenko shear term Φ = 12EI/(κGAL²). The shear coefficient κ comes from Cowper (1966): 2(1+ν)/(4+3ν) for a thin tube, 6(1+ν)/(7+6ν) for a solid rod [S]. It is rotated to global axes with T = diag(λ, λ, λ, λ). For a round tube any choice of local y and z is valid. Section properties are A = π/4(D² − d²), I = π/64(D⁴ − d⁴), J = 2I.

**Releases.** End releases use static condensation of the released local rotation directions. The "spherical" release (all three rotations) is the same as MRSolve's ball + member-axis hinge pair.

**Material.**
- 4130: E 205 GPa, G 80 GPa [S AISI 4130 normalized datasheet: "205 GPa … typical for steel", "80.0 GPa"], ν 0.29 [A] (used only in κ).
- The MRSolve-matched runs use MRSolve's E 200 / G 76.9 (torsion) and E 200 / G 77 (static) [S].
- Both sets are reported.

**Model built from the issued skeleton** `C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv` [S]:
- Nodes: every `POINT … NODE` row. The rear bosses EC, ED, ELa, ELb come from `META engine_boss_points`, which gives one decimal.
- Members: every `MEMBER` row (OD/wall from columns 7–8). There are two exceptions:
  - The four tab-face members (M8_L–EB_TAB_STUB, ME_L–EB_TAB_STRUT, ME_R–EA_TAB_STRUT, M8_R–EA_TAB_STUB) are left out. The skeleton notes say "the FE keeps the link to the boss". They are replaced by the MRSolve boss links.
  - The MRSolve engine, link and plate stand-ins are added, because the skeleton does not carry them.
- Front hoop: built from its `HOOP` row. The R150 bend is generated by the script: tangent point at Z 554, centre (Y 44.675, Z 554). The arc between nodes is split into 3 equal-angle chords: FA → FB is 3 × 21.67°, FB → FT is 3 × 8.33° [C]. This reproduces MRSolve's FA…FA4 nodes to within 6 × 10⁻⁵ mm [C].
- Main hoop: its nodes (M3 at the taper kink, MT at Y 150) sit on the sharp polyline, not on the bent centre line. The code therefore chains it straight through M1–ME–M8–M3–HR–MB–MT–MT_R, as MRSolve does. Neither model has the main-hoop bends.
- Result: **73 nodes and 136 elements. All 136 match MRSolve's elements by end positions and section** [C]. The largest node difference is 0.043 mm, at EC/ED, from the one-decimal META rounding [C].

**Torsion.** MRSolve's definition is used exactly (table in §4).

**Statics.**
- The MRSolve load vectors and lumped node masses are read from e062 (`Q.LC.F`, `Q.nodeMass`, mapped by position) [S].
- Inertia relief is this check's own: solve the 6×6 rigid-body equations [M, −m·c×; m·c×, J_O] for (a, α), then add −mᵢ(a + α × rᵢ) at every node.
- Supports are 3-2-1 at BB_L, PB_L and PB_R. They carry at most 7 × 10⁻⁹ N [C].
- Stress recovery uses MRSolve's formula at both node ends and at the 80 mm gusset tips. A version with the thin-wall transverse shear peak 2V/A is also given, for information.

---

## 4. Validation of the element (before trusting it) [C]

The test tube is 25.4 × 1.245 mm and 500 mm long [A]. The loads are P = 100 N transverse, N = 1000 N axial and T = 10 N·m, all at the tip, with E 205 / G 80. Results are checked against closed form: δ = PL³/3EI (+ PL/κGA for Timoshenko), θ = TL/GJ and Δ = NL/EA [S standard beam theory].

| Case | Tip deflection FE / closed form (mm) | Error | Twist error | Axial error |
|---|---|---|---|---|
| 1 element, axis-aligned, Euler–Bernoulli | 2.94193 / 2.94193 | 7 × 10⁻¹⁶ | 0 | 0 |
| 4 elements, skewed 3-D axis, Euler–Bernoulli | — | 6 × 10⁻¹⁴ | 5 × 10⁻¹⁵ | 1 × 10⁻¹⁴ |
| 1 element, skewed 3-D axis, Timoshenko | 2.95442 / 2.95442 | 2 × 10⁻¹⁴ | 6 × 10⁻¹⁶ | 6 × 10⁻¹⁵ |
| Propped cantilever: ball release at the prop, midspan load (checks the release code). Closed form: δ_mid = 7PL³/768EI, prop reaction 5P/16 | 0.080443 / 0.080443 | 2 × 10⁻¹⁶ | reaction 31.25 N exact | — |

The tip twist is 0.0045232 rad, exact. The cross-talk into the other bending plane is under 1 × 10⁻¹⁴ mm.

**Element and transformation are exact to machine precision.** A cubic Hermite beam is exact for end loads, so no mesh study is needed for nodal-load frame problems.

---

## 5. Results

### 5.1 Boundary-condition match table (torsion)

| Item | MRSolve [S] | This FE | Match |
|---|---|---|---|
| Front couple nodes / force per node | PL PU F7 F8, ±640.29 N | same, ±640.29 N [C] | identical |
| Rear couple nodes / force per node | CL CU PB PM, ∓490.20 N | same, ∓490.20 N [C] | identical |
| Couple magnitude | 1000 N·m | 1000 N·m | identical |
| Restraints | M1_L xyz, M1_R xz, PB_L z | same; reactions 2.4 × 10⁻⁸ N [C] | identical |
| K definition | T²/(2U) (+ Kpair) | same; energy balance 1.000000 [C] | identical |
| Engine-in releases | pinned front-boss links, pin-pin rack | spherical at the boss end; pin-pin rack | equivalent |
| Engine-out | delete the 15 engine members, keep links, rack releases only | same | identical |
| Joints | rigid, centre-line intersections, no offsets | same | identical |
| Element | Euler–Bernoulli | Euler–Bernoulli (Timoshenko as a variant) | identical |
| E / G | 200 / 76.9 GPa | 200 / 76.9 (match); 205 / 80 (task) | both run |
| Rigid-body modes | "zeroModes 7" engine in | 6 true zero modes. The 7th MRSolve counts is a real 18.2 N/mm global mode, under the 10⁻⁹·λ_max threshold only because the 80 × 6 engine block makes λ_max 1.9 × 10¹⁰ [C] | not a mechanism |

### 5.2 Torsional stiffness

| Variant | K engine in (N·m/deg) | K engine out | Δ vs MRSolve in / out |
|---|---|---|---|
| MRSolve e062 [S] | **925.3** | **839.6** | — |
| This FE, MRSolve BCs, E 200 / G 76.9, Euler–Bernoulli [C] | **925.6** | **839.8** | +0.02 % / +0.03 % |
| This FE, E 205 / G 80 (4130 datasheet), Euler–Bernoulli [C] | 951.3 | 863.6 | +2.8 % / +2.9 % |
| This FE, E 205 / G 80, Timoshenko [C] | 934.8 | 850.9 | +1.0 % / +1.3 % |
| Engine stand-in 10× softer [C] | 920.9 | 839.8 | −0.5 % / — |
| Engine stand-in 10× stiffer [C] | 926.1 | 839.8 | +0.1 % / — |
| Front engine bosses welded, not pinned [C] | 974.1 | 839.8 | +5.3 % / — |
| **Removable main-hoop braces: MB–CT ball-jointed at both ends** [C] | **873.8** | **799.0** | **−5.6 % / −4.8 %** |

- Twist at 1000 N·m is 1.080° with the engine in and 1.190° with it out [C].
- Kpair is 925.8 / 840.0 [C], against MRSolve's 925.6 / 839.8 [S].

**Where the torsional stiffness comes from (engine in).** The strain energy splits 40 % axial, 41 % bending, 19 % torsion [C], the same as MRSolve's 40 / 41 / 19 [S]. The largest shares are:
- side-bay diagonals F8–M1, 8.0 % each;
- front-hoop braces BT–FB, 5.4 % each;
- lower rails F1–FL1, 4.2 % each;
- FBHS BT–F8, 4.1 % each [C].

So the cockpit side bays and the front bulkhead support carry the twist. The engine adds 86 N·m/deg (+10 %) [C]. That gain depends mostly on the boss joints (pinned against welded: ±5 %), much less on how stiff the block is (±0.5 %).

### 5.3 Static strength: the governing case and the top members

The governing case for F1_R–FL1_R is **"Combined braking + lateral (friction ellipse, 45°)", left turn**. It is a ggv case, so the allowable is 305/1.5 = 203.3 MPa [S/C].

Over all tube members, the combined braking + lateral cases (left and right) govern 70 of 110; max braking governs 14 [C].

F1_R–FL1_R (31.75 × 1.245, L 658.7 mm, buckling run F1–M1 1078.9 mm) [C]:
- N = −3806 N (compression), against MRSolve's −3806 [S]. σ_ax = −31.9 MPa.
- M at F1_R = 163.9 N·m (MRSolve 163.9); M at FL1_R = 21.3 N·m (MRSolve 21.3). Torque 9.3 N·m.
- At the node F1_R: σ_b = 187.2 MPa, τ = 5.3 MPa, σ_VM = 219.3 MPa, so **U_node = 1.078**, against MRSolve's 1.079. This is the "hot end" that gets a gusset.
- At the 80 mm gusset tip: σ_VM ≈ 195.0 MPa, so **U = 0.959**, against MRSolve's 0.9594. With E 205 / G 80 it is 0.958.
- Adding the 2V/A transverse shear at the node gives 1.081. Shear adds under 0.3 %.

Top 5 tube members (MRSolve definitions, E 200 / G 77):

| # | Member | Tube | U_STATIC this FE [C] | U_STATIC MRSolve e062 / skeleton col 10 [S] | U at node end [C] (MRSolve [S]) | U_buckling [C] (MRSolve [S]) | Governing case |
|---|---|---|---|---|---|---|---|
| 1 | F1_R–FL1_R | 31.75 × 1.245 | **0.9591** | 0.9594 | 1.078 (1.079), gusseted | 0.207 (0.207) | combined brake + lateral, left |
| 2 | F1_L–FL1_L | 31.75 × 1.245 | 0.9429 | 0.9431 | 1.059 (1.059), gusseted | 0.211 (0.211) | combined brake + lateral, right |
| 3 | PL_L–PX | 25.4 × 1.245 | 0.8553 | 0.8555 | 1.166 (1.166), gusseted | 0.000 | max braking |
| 4 | PL_R–PX | 25.4 × 1.245 | 0.8480 | 0.8482 | 1.156 (1.157), gusseted | 0.000 | max braking |
| 5 | PL_R–F1_R | 25.4 × 1.245 | 0.7497 | 0.7498 | 0.901 (0.901) | 0.113 (0.113) | combined brake + lateral, left |

- Worst buckling is F1_L–F1_R (19.05 × 0.889) at **0.2385**, the same as MRSolve's 0.2385 [C/S]. With E 205 it is 0.233.
- 17 tube members are over 1 at a node end [C]. That is the same set MRSolve marks "gusset", and all of them are ≤ 1 at the gusset tip. 0 FAIL [C].
- The stand-in links are highest at the node: M8_R–EA (LNKB) U_tip 0.897, U_node 1.73 [C], the same as MRSolve's 0.897 / 1.73 [S]. That value is for a 12.4 mm *solid rod* stand-in, not the real 31.75 × 1.245 stub to the tab face. It is not a tube check; the tab and stub need their own check (skeleton col 10 = 0.371 for the real stub).

---

## 6. Differences above 5 % and open findings

No baseline result differs by more than 5 %: K is within +0.03 % and U within 3 × 10⁻⁴. The small K residual comes from the EC/ED coordinates being rounded to 0.1 mm in the skeleton META.

The modelling choices that *can* move the answer by more than 5 % are:

### 6.1 Boundary conditions (torsion test definition)
- MRSolve's free-free couple is the right comparison basis. A rear-pickups-clamped test over-constrains the rear bay; `mhbFrameFE.m` notes +27–37 % on MR004 [S].
- Both models apply the couple at the **host nodes**, not at the pickup points out on the tabs. Tab and bracket compliance is therefore not in K.
- Any test-rig or SolidWorks comparison must use the same node sets, or K will not be comparable.

### 6.2 Joint model and engine model
- **Front engine bosses:** pinned in MRSolve, which is conservative. Welded they give +5.3 % [C]. The real single-bolt tab sits between the two, so 925 is a reasonable lower estimate of the engine-in value.
- **Removable main-hoop braces (bolted):** these are not in the r6.3e K. With MB–CT ball-jointed, K is 873.8 / 799.0 (−5.6 % / −4.8 %) [C]. A clevis or bolted sleeve that keeps some moment will land in between. Report r6.3e as **"925 welded braces / ~874 removable"** until the brace joint is designed.
- **Joint offsets and joint flexibility:** neither model has them. Nodes sit at the centre-line intersections and joints are fully rigid.
  - Real welded joints of thin tubes are locally flexible. Tube ovalization at a node gives a lower K.
  - Finite joint size would make the effective tube lengths shorter, which gives a higher K.
  - This check does not quantify the net effect [A: not quantified]. Treat the absolute K as a beam-model value and correlate it with a twist test when the frame exists.

### 6.3 Lumped mass in the MRSolve inertia relief: a bug, small effect
- In `mhbStrength.m`, the tube mass `elM` is zeroed only for `role == 'engine'`. That covers only the 4 CG ties.
- The 15 `cls == 'engine'` stand-in members (80 × 6 tubes) have role `'tube'`, so their ρAL (**53.1 kg** [C]) is lumped onto the six bosses. The total lumped mass becomes 313.1 kg [S] instead of 260.0 kg [C].
- Inertia relief keeps the resultant fixed, so only the distribution changes. Fixed, the top members become: F1_R–FL1_R **0.970** (from 0.959), F1_L–FL1_L 0.944, PL_L–PX 0.857, PL_R–F1_R 0.753 [C]. It is still 0 FAIL, but the margin on F1_R–FL1_R falls from 4.1 % to 3.0 %.
- Suggested fix in `mhbStrength.m`. Replace

  `elM = rho * A .* Lel; elM(strcmp(role, 'engine')) = 0; mT = ...`

  with

  `elM = rho * A .* Lel; elM(strcmp(role, 'engine') | [strcmp(F.cls(:), 'engine'); false(size(E, 1) - nE0, 1)]) = 0; mT = ...`

  (the rest of the line unchanged). Then re-run e062.

### 6.4 Element type
- Timoshenko against Euler–Bernoulli, both at E 205 / G 80: −1.7 % with the engine in, −1.5 % with it out [C]. The shear term matters only on short, stocky members (stubs, links, hoop-arc chords, the engine block).
- U_STATIC changes by under 0.002 [C].
- E 205 / G 80 against 200 / 77: +2.8 % on K, and a negligible change in U. A uniform modulus change does not move the force distribution; only the E/G ratio changes here (2.60 → 2.56).

### 6.5 Weld allowable basis (open item, outside this check)
- The pass relies on Sy = 305 MPa ("weld basis 305 assumed; T 3.2.4 180 MPa open" [S]).
- U scales by 305/180 = 1.694 on the 180 MPa welded yield of FS T 3.2.4 [S skeleton PARAM SY_WELD]. On that basis **21 tube members exceed 1** [C]: F1_R–FL1_R 1.63, F1_L–FL1_L 1.60, PL–PX 1.45 / 1.44, PL–F1 1.27 / 1.26, CU_L–PM_L 1.22, PX–F1 1.22 / 1.21, CL–PB 1.21 / 1.21, F1_L–F1_R 1.17, and 9 more. The full list is in `MR003A_FRM_007_results.json` under `n_over_at_180`.
- Close this item before CAD release: either a rules answer or a test-backed welded allowable.

### 6.6 Loads are not independent
The 14 load vectors and the masses are MRSolve's (frameLoadCasesFE). This check verifies the structural model, the solver and the stress recovery. It does not check the load derivation (tyre forces → pickup forces → tab moments). The lead's 17 Nov point that the frame loads may be over-assumed is still open.

---

## 7. Teaching notes

- **Why the energy K:** with equal and opposite couples, the work done is W = T·Δθ, so K = T/Δθ = T²/(2U). Δθ is the force-weighted average of the pair rolls, so it uses every loaded node. A single "twist angle" taken at one pickup pair would depend on which pair you picked.
- **Why 3-2-1 supports carry nothing:** the load is self-balanced. Six statically determinate restraints remove only rigid-body motion, which the 10⁻⁸ N reactions confirm. In the static cases the same job is done by inertia relief: the car accelerates under the tyre loads.
- **Why F1–FL1 governs:** it is the lower cockpit rail running back from the front-hoop foot F1. Under combined braking + lateral, its stress at F1 is mostly bending (σ_b 187 MPa against σ_ax 32 MPa) [C]: the side bay has no diagonal in the driver opening, so the rail carries the bay shear as a frame member, not a truss member. That is why the gusset at F1 is load-bearing, not cosmetic.

Sources: MRSolve files listed in §2 (read-only from `C:\Users\yoges\Documents\FSAE_SimSuite`). Skeleton `C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv`. e062 results `runs\_dev\mhb\final\e062_r63e_final.mat` and `runs\_dev\frame2\r6p3e_final.mat`. 4130 E/G from the AISI 4130 normalized datasheet (quickparts.com Steel-4130.pdf). Shear coefficient from Cowper, G. R. (1966), J. Appl. Mech. 33(2).
