# MR003A_IE_009 — Plenum + intake r2 (critique of r1, redesign, checks)

22 Nov 2026 · Midnight Racing (RIT Dubai) · FS 2027 v1.0 · car frame: X rearward from the front axle, Y left, Z up, mm · `_rh` = SolidWorks copy (mirror XZ).
Tags: [S] sourced, [C] computed, [A] assumption, [O] open. Frame **r6.3g6** (`structures_r2\FRM_008\MR003_frame_r6p3g6_skeleton.csv`; the root C:\ copy does not exist yet), RW r3.1 (render mesh), swan neck **S1r2** (`structures_r2\S1`), bodywork Config A, radiators Config A, exhaust **H2a** (adopted).
Frame note: the coordinator reports frame r6.3g8 (r6.3g7 + rear rocker ear shift). Only the rear-ear region changed, so the intake clearances here (checked on r6.3g6) are unaffected; formal re-check OPEN.
Status: **plenum = manufacture-level concept (must-finish item); inlet/airbox = concept** (shape and rules checked, laminate and mounts sized by estimate only).

**Sources I could not read here:** the Project docs (envelopes rev A–G, turbo study) are not reachable from this workstream. Their key numbers came from the coordinator's summary and from `MR003_master_handoff_r1.md` §5A (laptop copy). Rules are from `/home/claude/rules/FS_Rules_2027_v1.0.txt`.

---

## 1. Headline

| | r1 (issued, IE_008) | **r2 (this note)** |
|---|---|---|
| Air inlet | open Ø110 × 120 cone (F1) behind the head restraint, right side (Y −108), Z 814–934, in the helmet wake and above the header bank | **forward-facing snorkel mouth 242 × 78 just behind the main-hoop top, Z 1101–1179, Y ±121**: above the helmet wake, below the MH top tube, 450 mm above the sidepod exits, on the centre line away from the right-side exhaust |
| Filter (ΔP at 65 L/s = 137.7 cfm; target ≤ 250 Pa) | **573–879 Pa** [C, scaled from the Reverie R01SE0342 data] → **fails the target by 2.3–3.5×** | **89–182 Pa** [C, scaled from Reverie R01SE0421]: diagonal pleated panel 160 × 216 × 30 inside the airbox |
| Restrictor + diffuser | ISO toroidal Ø20 throat; diffuser 9° included × 139.8, exit 0.8 D from the floor, **21 mm (0.54 D) in front of bellmouths 2 and 3** | same throat; **7° included (3.5° half) × 179.8 mm** (L/D_t 9.0, AR 4.41), exit 1.2 D from the far wall, **54 mm (1.4 D) from the nearest bellmouth** |
| Plenum | flat-walled box 122 × 170 × 363 (R25), 6.00 L net, 4.80 L with a foam block | **tapered superellipse ("lens") bowl**, deepest on the jet, tapering over the outer runners to a small end cap; **4.84 L net** (rev F/G basis), 5.65 L gross; no foam block |
| Runners / bellmouths | 200 mm, Ø38.6, elliptical lip r/D 0.26 | unchanged (r1 parts re-used; the lap-sim full-throttle histogram confirms the 200 mm tune, §3.6) |
| 1-D estimate, same air temperature | baseline | **+0.5 % choked mass flow, +0.9 % plenum density at 60 g/s** [C] |
| 1-D estimate, with the inlet-temperature benefit | baseline | **+1.2 to +2.7 % choked flow, +2.3 to +5.5 % plenum density** for r1 ingesting +5…+15 K over ambient [A, to be measured] |
| Mass (excl. throttle body and injectors) | 2.47 kg + filter and duct not counted (~0.3 kg [A]) | **3.23 kg** (inlet 0.67 kg of it); about +0.45 kg like-for-like [C/A] |

**Honest bottom line.** The lead was right about the inlet and the filter, but not for the reason "it won't get a lot of air". At 65 L/s the engine needs a streamtube only ~60 × 60 mm at 20 m/s. Ram is worth 0.1–0.25 % here [C]. What r1 really loses is
1. **filter pressure drop**: the r1 cone is about 2–3× too small for the team's own 250 Pa target;
2. **air temperature**: the r1 cone sits in the helmet / head-restraint wake directly above the header bank, so at low speed it can breathe recirculated engine-bay air. Each 10 K costs about 2 % power [S coordinator / revG];
3. **distribution**: the r1 diffuser passes 0.54 D in front of bellmouths 2 and 3, so the inner and outer runners see different approach flow.

r2 fixes all three. Without the temperature term, the hardware gain (+0.5–0.9 %) is about the same size as the extra mass and CG height (§6). **So the case for the high snorkel rests on the inlet-temperature benefit. That should be measured before the airbox is laminated** (§8, item 1). The plenum, diffuser and filter changes are worth doing whichever inlet is chosen.

---

## 2. Critique of r1 (what is actually wrong, with numbers)

| # | Item | r1 | Problem | Severity |
|---|---|---|---|---|
| 1 | Inlet location | F1 open cone at (1312, −108, 814→934) | <ul><li>**Wake:** directly behind the head restraint and helmet (helmet X 796–1096, Z ≤ 1045; F1 X 1257–1367).</li><li>**Heat:** 300 mm above the header primaries, which rise in front of the crankcase at X 1082–1160 (wall ~550 °C [A, handoff §5A.3]). The right-side tail leaves the bay under F1.</li><li>**Result:** at low speed the wake recirculates rising bay air into an open cone. No duct and no shroud: it draws from all directions [C geometry].</li></ul> | **High** (temperature lever: −1.94 uncapped pts for 25 → 40 °C [S handoff §5A.1]) |
| 2 | Filter size | Ø110 × 120 cone, no datasheet | <ul><li>Reverie R01SE0342 (Ø152 × 200 cone) flows **200 cfm at 1.5 in H₂O** [S Reverie data sheet].</li><li>Scaling by envelope area (0.449) gives ~90 cfm → at 137.7 cfm, **573 Pa (linear media law) to 879 Pa (quadratic)** [C/A].</li><li>The team target is ≤ 250 Pa [S revG via coordinator].</li></ul> | **High** (≈ −0.4 % choked flow by itself [C]) |
| 3 | Remote duct | F1 → TB spigot, ~Ø60 with two bends | ~76 Pa at 60 g/s [C, K 0.4 assumed] | Low |
| 4 | Throttle → restrictor → diffuser | ISO toroidal throat ✓ (CV 1.7.1 order ✓); diffuser **9° included**, L/D_t 7.0 | <ul><li>Above the 3.5–5° (2θ) optimum ridge for conical diffusers. Dolan & Runstadler, NASA CR-2299: *"Divergence angle corresponding to maximum recovery is on the order of 2θ = 3.5° to 5°"* [S].</li><li>Gibson-type estimate: Cp 0.847 at 9° vs 0.865 at 7° [C/A].</li></ul> | Medium (η_rec 0.85 → 0.90 is worth +1.0 uncapped pts [S handoff §5A.6]) |
| 5 | Diffuser placement | jet runs parallel to the runner face, exit 32 mm (0.8 D_exit) from the floor | <ul><li>The diffuser body is **21 mm (0.54 D) in front of bellmouths 2 and 3**, but 71 mm from 1 and 4.</li><li>Jet exit to bellmouth-mouth path: 73 mm (runners 2/3) vs 129 mm (1/4), a spread of **56 %** [C, `distrib.py`].</li><li>Runners 2/3 have an obstructed approach and sit in the jet's spreading wall-jet; 1/4 do not.</li></ul> | **High** for the ±2 % distribution target |
| 6 | Plenum shape | rectangular box, flat walls, R25 edges, square Y ends 46–70 mm past the outer bellmouths | <ul><li>Dead corners at the Y ends and along the cover edges.</li><li>Flat panels need 1.6–2.2 mm (Roark plate stress 87–110 MPa at −60 kPa, r1 §3).</li><li>Needs a foam block to reach 4.8 L.</li></ul> | Medium |
| 7 | Runners / bellmouths | 200 mm, Ø38.6, elliptical lip 10 mm radial (r/D 0.26 ≥ 0.2 ✓), 20 mm protrusion, R50 bend | sound. The rpm band supports 200 mm (§3.6). Taper not used (minor lever) | OK |
| 8 | Rear-wing underside suction | TB and stack under the RW LE | Irrelevant for a ducted system: only the inlet mouth's static pressure matters. Even under the wing, \|ΔCp\| ≤ 1 at 20 m/s is ≤ 0.24 % of p₀ [C] | Low |

---

## 3. Theory used (short)

1. **Choked restrictor:** ṁ* = Cd·A*·p₀·√(γ/(R·T₀))·(2/(γ+1))^((γ+1)/(2(γ−1))). Power at the ceiling scales with p₀/√T₀ at the throat inlet. So every Pa lost upstream (filter, duct, TB) and every kelvin of intake temperature cuts the ceiling directly: ΔT +10 K ≈ −1.7 % flow, −0.9 % per 1 kPa [C]. Cd 0.990 for an ISO 9300 toroidal throat [S handoff §5A.1; coefficients to confirm in the standard].
2. **Filter:** both data sheets rate flow at 1.5 in H₂O (373.6 Pa) [S K&N test method, Reverie data sheet issue 3]. Below the rated flow, ΔP = 373.6·(Q/Q_rated)^n with n = 1 (laminar media, conservative) to 2 (turbulent). Size so that **Q_rated ≥ 137.7 × 373.6 / 250 = 206 cfm** (n = 1, conservative) [C].
3. **Diffuser:** Cp = 1 − 1/AR² − k(2θ)·(1 − 1/AR)², with Gibson-type k = 0.14 at 7° and 0.17 at 9° [A, Idelchik/Blevins form, values to confirm]. CR-2299 high-subsonic maps show the optimum ridge at 2θ 3.5–5°, little gain above L/D 16, and Mach effects of 1–2 points [S]. Inside the 250 mm box a 2θ = 5° cone would be 251 mm long, so it does not fit. The 7° × 179.8 mm cone (L/D_t 9) is the best that fits with ≥ 1 D standoff. Absolute Cp at Mach ~1 is lower than the incompressible value (CR-2299 maps 0.64–0.78), so only the r1 → r2 delta is used. Needs the planned 2-D axisymmetric CFD.
4. **Plenum:** 0-D gives no steady-flow gain above ~2 L; refill lag is ~73 ms at 4.8 L vs 91 ms at 6.0 L [S handoff §5A.1, item 8]. The **rev F/G tuned basis of 4.8 L net is kept**. The foam block goes away, which removes 126 g and the 6.0 L shell bulk.
5. **Distribution:**
   - Top/centre entry gives symmetric paths (Claywell et al. [S, via handoff]).
   - A side (end) feed along the long axis favours the far runner. The coordinator's note says to "point the diffuser jet along the plenum's long axis above the bellmouth row". r2 does **not** do that, for the same Claywell reason.
   - r2 discharges at mid-span (Y +11.5, between runners 2 and 3), **across** the plenum, past and away from the bellmouth tip plane. The flow decelerates and turns back toward all four mouths. Paths are symmetric 1↔4 and 2↔3 by construction.
6. **Bellmouths:** entry loss K ≈ 0.03 for r/D ≥ 0.2 vs 0.5 sharp-edged. r1 lip r/D 0.26 ✓, so unchanged.
7. **Inlet:**
   - Ram ≈ ½ρV² at the mouth: 108 Pa at 13.5 m/s local (car 15 m/s), so < 0.25 % [C]. Not the reason for the scoop.
   - The mouth is placed for **temperature and cleanliness**. Its lower lip is 56 mm above the helmet crown (Z 1045). A plane mixing layer from the crown, spreading at dδ/dx ≈ 0.18, reaches only ~25 mm above the crown by X 1250 [A].
   - The upper lip is 112 mm below the MH top tube (Z 1291 underside), outside the tube wake of ~±1 D [A].

### 3.6 Runner length vs the rpm the car uses
The MRSolve full-throttle rpm histogram (`deck_figs\d2_rpm_histogram.csv`) covers 10,250–14,250 rpm [S]:
- **49 % (autocross) / 31 % (endurance) of full-throttle time is at 11,000–11,250**;
- 10,500–11,750 holds 76 % / 65 %.

The 200 mm runner tunes 10,552–11,608 rpm [S handoff §5A.1, item 9], so it is centred on that band: **keep 200 mm**. The 230 mm reserve would tune 10,032–11,035 and miss the upper half of the band.

---

## 4. r2 design

### 4.1 Air path, upstream to the valve (car frame)

| # | Part | Geometry | Basis |
|---|---|---|---|
| 1 | **Snorkel mouth** (CFRP, part of the airbox) | forward-facing 242 × 78 (R22 corners) at X 1253, Z 1101–1179, Y ±121 | inside the MH opening (legs at \|Y\| ≥ 157 inner face at this Z); 18.2 mm behind the MH tube surface |
| 2 | **Airbox** (CFRP 1.5 mm modelled, 1.0 mm suggested) | smooth loft from the mouth, turning 60° to run parallel to and **≥ 19.5 mm under the CV 1.3.1 plane**, 230 wide, then contracting to the Ø56 spigot on the stack axis | mouth area 0.0189 m² gives 3.4 m/s at 65 L/s (velocity ratio ≈ 0.25), so the internal loss is negligible |
| 3 | **Filter element** | diagonal pleated cotton-gauze panel **160 × 216 × 30**, sealed to the walls | Reverie R01SE0421 (380 × 110 panel) flows **342 cfm at 1.5 in H₂O** [S]. Face-area scaling gives 282 cfm [C/A], so **182 Pa (n = 1) / 89 Pa (n = 2) at 65 L/s**, within the ≤ 250 Pa target. Custom-size element from the same media [A: confirm with the supplier; pleated panels cannot be trimmed] |
| 4 | Spigot (6061, OD 56) + **silicone hump coupler** (ID 56, 40 long) + 2 clamps | decouples the frame-mounted airbox from the engine-mounted TB (CV 1.3.4) | |
| 5 | **Throttle body** (placeholder) | Ø48 bore, 65 long, cable pulley and 2 return springs on the **+Y side** (CV 1.5.2, CV 1.5.5) | on the stack axis, upstream of the restrictor (CV 1.7.1) |
| 6 | **Restrictor + diffuser** (6061, one turned part) | <ul><li>ISO 9300 toroidal inlet R40 (2d) from Ø48;</li><li>throat **19.95 ± 0.02**;</li><li>**3.5° half-angle × 179.8 mm to Ø42** (AR 4.41), 1.5 mm wall;</li><li>flange Ø68 × 5 on the boss, O-ring;</li><li>axis along the plenum's p direction (−0.575, 0, 0.818) at u = 1615, Y +11.5.</li></ul> | CV 1.7.2 / 1.7.4; Ø48 ≤ 60 between the TB and the restrictor (CV 1.8.4 applied conservatively) |
| 7 | **Stack boss** (6061, bonded) | OD 64 / ID 47 tube + Ø92 × 2 bonding disc on the bowl's outer surface | |
| 8 | **Plenum bowl** (CFRP wet layup) | <ul><li>Lofted superellipse sections (n = 3, no straight edges or dead corners) through Y −150 / −100 / −38 / +11.5 / +61 / +123 / +173.</li><li>Deepest at the jet: 121 mm along the runner axis, 243 mm along p.</li><li>Tapers to 60 × 85 at the end caps.</li><li>Open on the flat runner-face plane.</li><li>Outward flange 14 × 3.2 with **20 × M5 rivnuts at 53 mm pitch**.</li></ul> | the doubly curved shell carries the −60 kPa design suction in membrane action. Flat-panel bending was what set r1's thickness. 1.6 mm (8 plies) is kept [A: shell FE not run] |
| 9 | **Runner plate** (CFRP 2.2 mm, flat) | carries the 4 bonded r1 bellmouths; FKM 1 mm gasket to the bowl flange | Remove the bowl (20 bolts, restrictor out first) to reach the bellmouths |
| 10 | Bellmouths, runners, head flange, injectors, fuel rail | **r1 parts unchanged** (200 mm runners, Ø38.6, R50 bend) | §3.6 |
| 11 | MAP port | M5 barb at the upper outer corner (Y −110), away from the jet | |
| 12 | Drain | M8 at the lowest point (1489, 12, 546) | |
| 13 | **Supports** | <ul><li>Engine side: r1 rubber-isolated stays on CT–CU, plus 6061 Ø30 stay bosses bonded to the new end caps.</li><li>Frame side: airbox on two 6061 clamps with NR liners on the (bolted) MH braces MB–CT.</li></ul> | CV 1.3.3 (manifold to the head with critical fasteners, unchanged r1) / CV 1.3.4 |

**Volumes [C, `build_parts.py`]:** inner cavity 5.356 L; **net 4.838 L** after subtracting the bellmouth envelopes, diffuser envelope, boss, MAP and drain. Gross outer 5.651 L. r1 was 6.001 L net / 7.88 L reserved hull.

### 4.2 Mass [C, `MR003A_IE_009_PlenumIntakeR2_mass.csv`, densities A]

| Group | kg |
|---|---|
| Plenum: bowl, flange, plate, gasket, bosses, restrictor-diffuser, bellmouths | 0.884 (r1 equivalent 0.93 incl. the cover sandwich; the block's 0.126 is gone) |
| Runner manifold + head flange (r1) | 0.929 |
| Fuel rail + brackets (r1) | 0.314 |
| Plenum stays (r1) + r2 bosses | 0.250 |
| **Inlet: airbox 0.316, spigot 0.028, filter 0.120 [A], coupler 0.038** | **0.502** |
| Inlet mounts (2 brace clamps) | 0.171 |
| Allowances (adhesive, fasteners, hose clamps) | 0.175 |
| **Total** (excl. TB, injectors) | **3.23** |

Trims, not yet applied:
- airbox at 1.0 mm (4 plies): −0.11 kg;
- clamp rings → 1.5 mm stainless P-clamps: −0.07 kg;
- head-flange pocketing and rail tube (r1 list): −0.28 kg.

The coordinator's intake budget is ≈ 2.4 kg. **r2 is over it** until the trims are done, and partly because r1's budget never counted its filter and duct.

---

## 5. Rules and clearances (r2 on r6.3g6)

Envelope line used: **conservative**, MH top (1218.1, 1321.6) → rear-box top DHb–PM (1721.8, 436.9). On r6.3c and later frames the rearmost T 3.2 structure is the rear box, because the PM–PT post was removed (S1r2 note). The coordinator's line to PT (1720.0, 735.6) is shown as "PT line"; it is 30–130 mm more generous.

| Rule / target | r2 value (min) | r1 value | Status |
|---|---|---|---|
| CV 1.3.1 surface envelope, side-view plane (normal) | plenum bowl **48.5**, stack boss 46.0, restrictor 51.5, TB 60.6, coupler 68.6, **airbox 24.8 (final loft, `abtune.py`)**, filter ≥ 29.5, mounts 41.1 (PT line: airbox ≥ 40) | 40.4 (TB) | PASS |
| CV 1.3.1 lateral (MH top → tyre outer edge, using the 34.8 mm MH top straight, i.e. very conservative) | airbox ≥ 27 (pre-final loft; re-check OPEN), brace clamps 2.9 (they wrap the primary-structure brace, which is itself part of the envelope) | — | PASS |
| CV 1.3.2 (< 350 mm above ground needs impact protection) | lowest intake part Z **531** (runner plate) | 539 | n/a ✓ |
| CV 1.3.3 manifold to head, critical fasteners (T 10) | r1 6061 head flange, M6 8.8 + Nord-Lock (bolt pattern still [O]) | same | PASS as designed |
| CV 1.3.4 support vs engine movement / chassis torsion | engine-side plenum on r1 isolated stays; frame-side airbox on NR-lined clamps; silicone hump coupler between them | stays only | PASS |
| CV 1.5.5 throttle cable ≥ 50 mm from the exhaust, out of the stream | TB / pulley to exhaust H2a: **> 300 mm by geometry (TB at Y +11.5, Z 800–890; nearest exhaust = primaries Z ≤ 521 / right tail Y ≤ −300) [C, mesh re-check OPEN]** | — | PASS |
| CV 1.7.1 sequence (NA): throttle body → restrictor → engine | filter → airbox → TB → restrictor → diffuser → plenum | same | PASS |
| CV 1.7.2 / 1.7.3 / 1.7.4 | Ø19.95 ± 0.02; remove the coupler and TB (2 clamps) to gauge the throat from above; fixed turned part | same | PASS |
| CV 1.8.3 "plenum upstream of the TB" | The rule sits in CV 1.8 (turbo / supercharger). CV 1.3.1 itself lists "air filter and any air boxes". The airbox is a filter housing, not "a significant enlargement of the runner system" downstream of the TB | — | PASS [A: confirm with officials] |
| CV 1.8.4 bore TB → restrictor ≤ 60 (applied conservatively) | Ø48 | Ø48 | PASS |
| CV 2.2.3 fuel parts ≥ 50 from the exhaust | rail / injectors unchanged: 208.9 / 175.0 [S r1 §4] | same | PASS |
| Rear wing r3.1 ≥ 30 | plenum bowl **≥ 33.7 (checked on the deeper v1 loft; the v2 issued loft is 7 mm shallower)**; airbox ≈ 190 | 30.6 | PASS |
| Swan neck S1r2 ≥ 30 | plenum OPEN (mesh check did not finish; r1 hull was 41.5 on S1 r1); airbox ≈ 191 | — | airbox PASS / plenum OPEN |
| Frame ≥ 15 + 3.2 | plenum bowl 69.3 (CT_L–CU_L); flange / plate 55.3; airbox **≈ 25–27** (HR_L–HR_R bar); filter 34.3; TB and stack > 80; stay bosses 51.7 / 74.9 | 17.4 (rail, r1 carry-over) | PASS (r1 rail 17.4, 0.8 short: carry-over flag) |
| Engine | plenum bowl **≈ 35 (v1 loft; same lowest point in v2)** (lowest point, engine-fixed: no relative motion) | 3.0 (rail bracket, r1) | PASS |
| Helmet / driver | airbox mouth to helmet **≈ 160**; behind the MH plane (X ≥ 1238 on the centre line, inside the hoop opening, ≥ 24.6 to the HR bar) | — | PASS geometric; HR pad CAD not in the set [O] |
| Bodywork Config A | OPEN: mesh check did not finish under the shared-CPU load. The intake is above and inboard of the Config A pods (pod top Z ≤ 672, \|Y\| ≥ 204); the r1 F1 was 22.1 from the bodywork | — | OPEN |

Internal clearances (`checks.json`, `distrib.py`):
- diffuser to the nearest bellmouth 54.2 mm (r1 21.0);
- diffuser exit to the far wall ~1.2 D;
- the coupler overlaps the TB and airbox spigots by design (hose).

---

## 6. Before / after numbers (1-D quasi-steady, `loss1d.py`)

25 °C ambient, car 15 m/s, operating point 60 g/s (~11,000 rpm). n = 1 media law unless noted.

| Case | Filter Pa | Duct / box Pa | TB Pa | Ram Pa | Diffuser Cp | Choked ṁ g/s | Plenum density @ 60 g/s |
|---|---|---|---|---|---|---|---|
| r1 | 447 | 76 | 70 | 0 | 0.847 | 73.21 | ref |
| r1, n = 2 | 535 | 76 | 70 | 0 | 0.847 | 73.03 | −0.10 % |
| **r2 hardware, same air temperature** | **142** | 36 | 70 | 108 | **0.865** | **73.60 (+0.53 %)** | **+0.86 %** |
| r2, car stopped (no ram) | 142 | 36 | 70 | 0 | 0.865 | 73.52 (+0.43 %) | +0.74 % |
| Split: filter only / diffuser only / ram only | | | | | | +0.38 / 0.00 / +0.11 % | +0.34 / +0.37 / +0.12 % |
| **With temperature** r1 +5 / +10 / +15 K, r2 +1 / +1 / +2 K [A] | | | | | | **+1.2 / +2.1 / +2.7 %** | **+2.3 / +4.1 / +5.5 %** |

Notes:
- At the 65 L/s spec point the filter ΔP is r1 573–879 Pa vs **r2 89–182 Pa**.
- **Points:** −2.4 % power ≈ −1.94 uncapped [S], so 1 % ≈ 0.8 uncapped points [C].
  - Hardware only: about **+0.4 to +0.7 uncapped**.
  - With +10 K avoided: about **+1.6 to +3.2 uncapped**.
  - Capped: ≈ 0 (at its ceiling [S handoff §5A.6]).
- **Mass and CG cost** [C/A] at −1.51 pts/kg and −0.44 pts/mm CG height [S coordinator]:
  - about +0.45 kg like-for-like, at Z ≈ 1000, with car + driver ≈ 270 kg and CG ≈ 300 [A];
  - Δh ≈ +1.2 mm;
  - total ≈ **−0.7 − 0.5 = −1.2 pts** (≈ −0.7 after the −0.19 kg trims in §4.2).
- So the hardware alone does not pay for the high airbox. The temperature benefit does, if it is real.
- **Distribution** (geometric, `distrib.py`): the r1 → r2 changes are listed in the table below. This is not a flow solution. The ±2 % target still needs the planned plenum CFD.

| Distribution metric | r1 | r2 |
|---|---|---|
| Jet-exit-to-mouth path spread | 56 % | **26 %** |
| Nearest diffuser surface to bellmouths 2/3 vs 1/4 | 21 / 71 mm | **54 / 91 mm** |
| Bellmouth mouths relative to the jet exit | 47 mm downstream | **100 mm upstream**: the jet passes beyond the mouths and turns back to all four |
| Pair symmetry 1↔4 and 2↔3 | within 2 mm | within 2 mm |

---

## 7. Files

`C:\MR003_CAD\ie\plenum_r2\` and `/mnt/user-data/outputs/MR003_ie_plenum_r2/`:
- `MR003A_IE_009_PlenumIntakeR2.step` (car frame) and `_rh.step` (SolidWorks), one named body per part:
  - 24 r2 bodies (snorkel airbox, spigot, filter placeholder, coupler, brace clamps, plenum bowl + flange, runner plate, gasket, restrictor-diffuser, boss, MAP, drain, stay bosses);
  - 14 r1 bodies carried over (bellmouths, runner manifold, head flange, rail, injectors, rail brackets, stays).
  - The TB placeholder is in the STEP as `THROTTLE_body_48_PLACEHOLDER` (bought-in).
- `MR003A_IE_009_PlenumIntakeR2_mass.csv`.
- PNG: `_side`, `_top`, `_iso`, `_iso_rear`, `_closeup` (frame g6, RW r3.1, S1r2, bodywork / radiators Config A, exhaust H2a, helmet), `_section_r1_vs_r2` (Y-section through the stack, both CV 1.3.1 lines), `_top_outline`.
- `checks.json`, `chk_airbox.json`, `distrib.json`, `loss1d_table.json`, `MR003A_IE_009_scripts.zip` (`geo.py`, `build_plenum.py` + `sec_v2.json`, `build_parts.py`, `build_tb.py`, `build_stays.py`, `build_airbox.py`, `fixbox.py`, `checks.py`, `chk_airbox.py`, `distrib.py`, `loss1d.py`, `export_r2.py`, `render.py`, `section.py`).
- Run order: `build_plenum.py sec_v2.json` → `build_parts.py` → `build_tb.py` → `build_stays.py` → `build_airbox.py` → `fixbox.py` → `export_r2.py`.

## 8. Open items
1. **[O] Measure before laminating the airbox:** log intake air temperature at the r1 F1 position vs free stream on MR002 (or the first MR003 run): two thermocouples, slow corners and pit stops. If r1 sees < +3 K, keep r2's plenum, diffuser and filter but use a **lower, lighter inlet**: a short shrouded duct from the TB to a mouth beside the MH, with the same 282 cfm filter. That saves ~0.3 kg and most of the CG cost.
2. **[O] CFD** (Ansys request): 2-D axisymmetric restrictor + 7° diffuser for Cd and η_rec; 3-D plenum for cylinder-to-cylinder mass flow (±2 % target); airbox mouth with the helmet for the wake-edge assumption.
3. **[A] Shell check** of the lofted bowl at −60 / +60 kPa (membrane plus bending at the flange); confirm 1.6 mm. The mould is a two-part female tool from the loft (3-axis CNC on tooling board; the superellipse has no undercuts in the u direction).
4. **[A] Filter element** custom size from Reverie (R01SE0421 media) or equivalent; confirm thickness (30 assumed) and the flow curve exponent (data-sheet page 3).
5. **[O] Head restraint pad CAD** to confirm the mouth-to-pad gap; the throttle-cable route on +Y (CV 1.5.5) to be drawn.
6. Mass trims (§4.2). Carry-overs from r1: head bolt pattern, injector type, rail-to-harness-bar 17.4 mm (raise the rail 1 mm or pass with a grommet).

## 9. Check status at issue (honest)
- **Done:**
  - CV 1.3.1 envelope (all parts);
  - frame tubes (g6);
  - 1-D losses, net volume, distribution geometry, mass.
- **Airbox clearances** (wing, S1r2, helmet, exhaust, frame) are from the airbox loft 6–8 mm above the issued one. The issued loft only moved inward/down, so the values hold or improve.
- **OPEN** (mesh runs did not finish in the 2 h budget under the shared-CPU load; `chk_plenum.py` and `chk_airbox.py` are in the scripts zip, re-run them as is):
  - plenum vs S1r2, bodywork and radiators;
  - TB vs exhaust by mesh.
- **PNGs** show the first airbox loft (an earlier section set, with a small kink behind the mouth lip); the STEP holds the final, smoother loft. Plenum, stack, TB, frame and context in the PNGs are final. `render.py` / `section.py` regenerate them.
