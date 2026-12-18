# MR003-IE-PLEN r02b: side (left) filter variant, and the r1 / r2 / r2b comparison

22 Nov 2026 · FS 2027 v1.0 · car frame X rearward, Y left, Z up, mm · `_SW` = SolidWorks copy (Y flipped).
Tags: [S] sourced, [C] computed, [A] assumption, [O] open.
Basis:
- frame r6.3g7 skeleton (`02_cad\current`). r6.3g8 only moves the rear rocker ears (X ≈ 1700–1760, Z ≈ 300), so the intake is unaffected;
- swan neck S1r2 (`MR003-AER-SWAN-CAD-r02` is the same file);
- RW r3.1 render mesh; bodywork and radiators Config A; exhaust H2a; render driver (suit and helmet) as the 95M proxy; tank r3 mesh (r04 only changed the tabs).

**Lead's question: "why can't the plenum lead to an air filter to the right or left of the main hoop?"** It can, and r2b is a clash-free, rule-checked layout on the **left**. The left side was chosen because:
- the H2a tail leaves the right side bay;
- the TB pulley and throttle cable are on +Y (CV 1.5.5).

The cost comes from two fixed constraints:
1. **The throttle-body inlet must face up-forward.** It sits on the r2 restrictor and 7° diffuser axis, which is set by the mid-span, cross-plenum discharge we kept. A duct coming from the side therefore has to turn about 220° in total to reach it.
2. **The duct only fits as Ø60 ID.** Between the main-hoop leg, the CT_L–M8_L brace, the head-restraint support plate and the firewall panel, the left-side window takes nothing bigger. That duct alone costs ~190 Pa.
3. **The filter is capped at a ~0.024 m² panel.** The box is boxed in from three sides:
   - T 2.1.3 (zone B ends at Z 700 for |Y| ≥ 335.5 over the rear tyre);
   - the CV 1.3.1 side plane (rear end of the box);
   - the lateral envelope (outboard).

   That panel area is marginal for 250 Pa.

## 1. r2b geometry (`MR003-IE-PLEN-CAD-r02b.step` / `_SW.step`, 38 named bodies)

Unchanged from r2:
- plenum bowl (4.84 L net), runner plate, gasket, flange;
- restrictor + 7° diffuser, stack boss, MAP / drain bosses;
- TB placeholder, coupler, 6061 spigot;
- r1 runners, bellmouths, head flange, rail, injectors, stays, and the r2 stay bosses.

New r2b parts:

| Part | Geometry | Basis |
|---|---|---|
| Side airbox (CFRP 1.5) | **Prismatic box X 1254–1420.** Rounded trapezoid section: inner wall Y 310, outer wall Y 430, floor Z 715, roof sloping from Z 900 (inboard) to Z 815 (outboard), R20 corners. Front face open: the mouth faces forward, 18 mm behind the MH leg plane | Floor Z 715 is 15 mm above the T 2.1.3 zone B. The roof follows the lateral envelope (≥ 23.7 mm, conservative). The rear end is set by the CV 1.3.1 side plane |
| Filter | **Vertical pleated panel 162 × 145 × 30** in the X–Z plane at Y 345–375. Clean slot inboard (Y 311–345, closed at the front by a web), dirty side outboard | Reverie R01SE0421 media (342 cfm at 1.5 in H₂O for 0.0418 m² [S]) scaled to 0.0235 m² gives **193 cfm** [C/A] |
| Duct (CFRP 1.5, Ø63 OD / Ø60 ID, 421 mm) | Leaves the inner wall at (1290, 310, 828). Runs inboard **under the head-restraint support plate** (Z 874), rises behind it and drops onto the TB along its axis. Bends 50 / 19 / 78 / 75° (Σ 222°). Modelled with ball joints; build it with smooth R ≥ 1 D bends on a mandrel | the left-side window sets Ø63 |
| Reducer (6061) | Ø63 → Ø56 into the r2 spigot / coupler | |
| Mount | NR-lined clamp on CT_L–M8_L at Z 780 + bracket to the box. **A second identical clamp on CT_L–CU_L (vertical tube at X 1386.6) is needed. It is not modelled; its mass is counted** | CV 1.3.4: frame-mounted box, silicone coupler to the engine-side TB |

## 2. Hot-air risk at the r2b mouth (X 1254, |Y| 310–430, Z 715–880)

- **Radiator exits (Config A, `closeout/rad2`), low risk at speed.**
  - Geometry: the pod duct ends in an exit step at X 870 (Y 291–686, Z 204–420). Hot air leaves the pod through the rear face at X 1203–1204 (|Y| 325–686, **Z 48–238**) and a side vent (X 964–1040, |Y| 685, Z 167–230).
  - Why low at speed: the mouth is **≥ 477 mm above the rear outlet** and 50 mm behind it. At speed the exit air is convected rearward, low, into the rear tyre and floor region.
  - Why **medium at walking speed / pit with the fans running**: the buoyant plume rises from directly below the mouth (the outlet overlaps it in Y, 325–430).
  - Confidence: medium. This is geometry and flow direction only, no CFD.
- **Exhaust H2a, low risk.** The tail is on the right. On the left there are only the primaries in front of the crankcase (Z ≤ 521). Everything is > 300 mm from the r2b parts [C].
- **Engine bay, low-to-medium risk.** The box is outboard of the firewall panel (X 1234, |Y| ≤ 284) and of the frame side. The open bay behind the MH is inboard (|Y| < 255). At standstill the bay plume rises inboard of the mouth.
- **Driver shoulder / cockpit rim, not a heat source.**
  - The mouth is outboard of the shoulder (suit |Y| ≤ 271) and of the surround rim (Z 729, |Y| ≤ 326).
  - The inboard ~20 mm and the lowest ~15–40 mm of the mouth sit in the rim wake and the pod-top boundary layer (pod top Z ≤ 672): lower ram, not hotter air.
  - Ram is taken as 0.79 of r2's [A].
- **Estimate.** r2b intake air is ambient **+1 to +5 K** [A]:
  - r2 (mouth above the helmet) is +0 to +2 K;
  - r1 (open cone above the headers, in the head-restraint wake) is +5 to +15 K.

## 3. Clearances and rules (r2b parts, minimum values)

| Item | r2b | Target | Status |
|---|---|---|---|
| CV 1.3.1, side plane (MH top → rear-box top) | box 42.4, duct 67.1, filter 48.5 | inside, margin | PASS |
| CV 1.3.1, lateral (MH top → tyre outer edge; conservative 34.8 mm MH top straight) | box **23.7**; with the coordinator's 745 mm formula 41.6 | inside | PASS |
| T 2.1.3 rear keep-out (zone B to Z 700, inboard − 150) | 0 points inside; box floor **15.0** above 700 | outside | PASS (small margin) |
| CV 1.3.2 (< 350 mm needs protection) | lowest r2b part Z 715 (whole intake: plate Z 531) | — | n/a ✓ |
| CV 1.3.3 manifold to head | unchanged (r1 flange, critical fasteners) | | PASS as designed |
| CV 1.3.4 support | frame-mounted box (2 NR-lined clamps), silicone coupler to the engine-mounted TB | | PASS (second clamp to model) |
| CV 1.5.5 throttle cable ≥ 50 mm from the exhaust | TB pulley +Y; exhaust > 300 mm from all r2b parts; the cable runs on the left | ≥ 50 | PASS |
| CV 1.7.1–1.7.4 | unchanged: filter → box → duct → TB → Ø19.95 restrictor → diffuser → plenum | | PASS |
| CV 2.2.3 | fuel rail / injectors unchanged (175 / 209 mm) | ≥ 50 | PASS |
| Frame tubes (≥ 15 + 3.2) | duct to CT_L–M8_L **23.9**; box to CT_L–M8_L 26.1; filter to MH 49.8; reducer to HR bar 65.7 | 18.2 | PASS |
| MH braces (bolted, MB–CT) | > 80 (the box and duct are below them) | 18.2 | PASS |
| Head-restraint support plate / brackets (LV-elec r3 solids 4, 5, 299 at X 1230–1282, Z 874–935) | duct **15.5**, box 19.9 | ≥ 10 [A] | PASS: confirm what these solids are (HR support or LV tray) |
| Firewall panel (bodywork A solid 21, X 1234) | duct 24.4 | | PASS |
| Bodywork A / radiators A | box 42.2 / > 300 | | PASS |
| Shoulder belts / harness bar | belts run forward from the harness bar (Z 665 at X 1218); r2b is behind the MH plane | | PASS (geometric) |
| Driver (render suit; 95M proxy) / helmet | 185.8 / 174.8 | | PASS. Elbow sweep is forward of the MH and inboard of \|Y\| 326 [geometric; Percy 3D not loaded] |
| Fuel tank r3 (filler unchanged in r04 [A]) | 153.6 | | PASS |
| Swan neck S1r2 (r2k) | box **43.5**, duct 86.9 | ≥ 30 | PASS |
| Rear wing r3.1 | box 70.9 | ≥ 30 | PASS |
| Plenum r2 (incl. stays) / engine | duct 44.7 / 176.7 | | PASS |

## 4. 1-D quasi-steady loss model (`loss1d.py`; 25 °C, car 15 m/s, 60 g/s ≈ 11,000 rpm)

n = 1 media law (conservative below rated flow); n = 2 values in brackets.

| | r1 | r2 (snorkel) | **r2b (side box)** |
|---|---|---|---|
| Filter ΔP at 65 L/s (target ≤ 250) | 573 (879) | 182 (89) | **267 (191): marginal, 7 % over at n = 1** |
| Filter / duct / box / TB at 60 g/s, Pa | 447 / 76 / 0 / 70 | 142 / 34 / 2 / 70 | 208 / **190** / 50 / 70 |
| Upstream total loss / ram, Pa | 593 / 0 | 247 / 108 | 518 / 85 |
| Diffuser Cp | 0.847 | 0.865 | 0.865 |
| Same air temperature: choked flow / plenum density | ref | +0.53 % / **+0.86 %** | +0.13 % / **+0.54 %** |
| With temperature: r1 +10 K, r2 +1 K, r2b +2 K (+5 K) | ref | **+4.05 %** plenum density | **+3.36 %** (+2.30 %) |

## 5. Comparison and points (uncapped)

Conversions: 1 % power ≈ 0.8 pts [C from −1.94 pts for −2.4 %]; −1.51 pts/kg and −0.44 pts/mm CG height [S coordinator]; car + driver 270 kg, CG Z 300 [A].

| | r1 | r2 (snorkel above helmet) | **r2b (left side box)** |
|---|---|---|---|
| Intake mass (excl. TB, injectors) | 2.47 + ~0.3 filter/duct [A] | 3.23 kg (inlet 0.673 kg, CG Z **1027**) | 3.22 kg (inlet 0.670 kg, CG Z **824**, Y +246) |
| Mass Δ vs r1 → points | — | +0.45 kg → −0.68 | +0.45 kg → −0.68 |
| Car CG height Δ → points | — | +1.17 mm → −0.52 | +0.66 mm → **−0.29** |
| Flow, hardware only → points | 0 | +0.69 | +0.43 |
| **Net, hardware only** | 0 | **−0.5** | **−0.5** |
| Flow incl. temperature (r1 +10 / r2 +1 / r2b +2 K) → points | 0 | +3.24 | +2.69 (+1.84 at +5 K) |
| **Net incl. temperature** | 0 | **+2.0** | **+1.7** (+0.9 at +5 K) |
| Temperature risk (confidence) | high (+5–15 K) | low (+0–2 K), medium confidence | low at speed / **medium at low speed and pit** (+1–5 K), medium confidence |
| Filter vs 250 Pa | fails 2.3–3.5× | passes (89–182) | marginal (191–267) |
| Tightest clearances | rail 17.4 (r1) | envelope 24.8, HR bar ~25 | HR support plate 15.5, T 2.1.3 15.0, CT–M8 23.9, lateral 23.7 |
| Build | — | lofted double-curved airbox mould | **prismatic box (simple mould) + mandrel duct**; filter reachable from the side |
| Other | — | part above the driver's head (helmet-wake assumption, scrutineering optics) | lateral CG shift +0.6 mm left (partly offsets the right-side exhaust) |

## 6. Recommendation

**Keep r2 (snorkel) as the baseline. Hold r2b as a fully checked fallback, and let one cheap test decide.**

Why r2 stays ahead:
- r2b's lower CG (+0.23 pts vs r2) does not quite pay for its higher upstream loss: −0.32 % plenum density, about −0.26 pts.
- r2b also has more temperature risk (+1 K → about −0.14 pts; +4 K → about −0.6 pts).
- r2b's filter is marginal against the 250 Pa target.
- The net difference is about **0.3 pts in r2's favour, which is within the uncertainty of the temperature assumption.**

The decision test is the same one as in r2 §8: log intake air temperature on MR002 (or the first MR003 run), with three thermocouples at the r1 F1 position, the r2 mouth position and the r2b mouth position, at slow corners and pit stops.
- If the r2b position reads within ~2 K of the r2 position, the two are equal on points. Pick **r2b** for its lower CG, simpler mould, side filter access and nothing above the driver's head.
- Otherwise keep **r2**.

Right-side variant: not built. The H2a tail leaves the right side bay below this region, which raises the hot-air risk. The throttle cable would also have to cross to the exhaust side (CV 1.5.5). It would be worse than r2b on both counts.

## 7. Open
1. Second side-box clamp on CT_L–CU_L (mass counted, not modelled).
2. Identify LV-elec r3 solids 4, 5 and 299 (head-restraint support vs LV tray); the duct passes them at 15.5 mm.
3. Filter element: custom 162 × 145 × 30 panel; supplier flow curve to settle n.
4. Standstill plume: CFD or test.
5. Percy 3D / 95M elbow sweep not loaded (render driver used); no interaction is expected because r2b is behind the MH plane.

Files (`C:\MR003_CAD\ie\plenum_r2\` and `C:\MR003_CAD\MR003\02_cad\wip\`):
- `MR003-IE-PLEN-CAD-r02b.step`, `_SW.step`;
- `MR003-IE-PLEN-MASS-r02b.csv`;
- `MR003-IE-PLEN-NOTE-r02b.md` (this note);
- `MR003-IE-PLEN-IMG-r02b_side / _top / _iso / _iso_rear / _closeup.png`;
- `MR003-IE-PLEN-SCRIPTS-r02b.zip` (`build_r2b.py`, `chk_r2b.py`, `export_r2b.py`, `render_b.py` + the r2 scripts it uses);
- `MR003-IE-PLEN-CHK-r02b.json`.
