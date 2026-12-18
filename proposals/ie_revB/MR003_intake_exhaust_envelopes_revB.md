# MR003 intake and exhaust envelopes, rev B (16 Nov 2026)

Midnight Racing, CBR600RR PC37, FS 2027 v1.0. **Supersedes rev A.** Built from the team's engine solid model and from
MRSolve's reply (`MR003/inputs/MRSolve_reply_IE_revB_r0.md`, D1–D3).

**Axes.** Car frame, origin at the front-axle centre on the ground, **X rearward, Y LEFT, Z up**, mm. Chain = left,
exhaust = right.

**Pose.** Every number is at the **MR002E base pose**: the engine placed exactly as `partGeometry` places the CAD cloud
(engineShift 0, pitch 0, dz 0) and the r1 frame stations from the member-logic kickoff. MRSolve moves everything with its
own pose.

## Files
| File | Where | What |
|---|---|---|
| `ieEnvelopesRevB.m` | repo `proposals/ie_revB/` and project `MR003/` (as `.m.txt`) | drop-in for `chassis/engineEnvelopes.m`: same output struct (`name, kind, P, r, clr`) and the same pose transform |
| `MR003_ie_capsules_revB.csv` | same two places | 204 rows: sparse waypoints per capsule (`name, kind, group, rides, status, r_mm, clr_frame_mm, clr_heat_shielded_mm, clr_fuel_mm, i, x, y, z`). The loader resamples every ≤ 10 mm. The plenum is a convex hull (16 corners) |
| `MR002F/MR002F_tools_bundle_part4.py.txt` | project | the STEP parser, design, clearance check and export scripts |

**Status column:**
- `deliver`: the keep-out to enforce.
- `alt`: the alternate exhaust route R1s.
- `info`: the nominal 200 mm runners, which sit inside the delivered 270 mm reserve.

---

## 0. What changed from rev A, and why

| | Rev A | Rev B | Source |
|---|---|---|---|
| Engine geometry | guessed anchors (±50 mm) | measured on the B-rep solid `CBR600RR_2006.stp`: flange faces, port bores, oil filter, sprocket bolt circle, sump | §1 |
| Intake flange | X 1257, Z 585, tilt 20° | **head face X 1332.5, Z 548.5, port axis 9.2° rearward of vertical, Ø38.6**, about 75 mm further back | STEP |
| Exhaust flange | X 1152, Z 455 | **X 1248, Z 423, facing forward-down 56° below horizontal, Ø39** | STEP |
| Tuning band | 8 800–10 400 rpm (gearing estimate) | **10 750–13 000 rpm** where the engine limits (MRSolve D3, sim shifts near the limiter). A 13 000 shift drops it to about 9 500–13 000 | D3 |
| Runners | 300 nominal / 340 reserve | **200 nominal / 270 reserve**. The reserve covers both shift cases until D11 prices them | §2 |
| Primaries | 380 / 480 to 2-1 | **345 / 425 to 2-1, equal length** | §2 |
| Exhaust rear route | low, under the half shaft, muffler behind the frame | **R2: out through the side bay and outboard, muffler beside the rear box above the wishbones.** It's compatible with the planned undertray | §3.3 |
| Intake upstream | side entry, filter outboard | **top entry: a compact throttle stack on the plenum, the diffuser inside the plenum, the filter beside it above the plenum (right)** | §3.1 |
| MRSolve clash list on rev A | runners −6.5 mm into the harness bar; filter outside the surface envelope; tail through PB x | **all clear at the base pose** (§4) | check |
| New rule check | — | **FS T 2.1.3 rear-tyre keep-outs**: rev A's outboard filter, and every side-mounted filter tried, would have broken them | §3.1 |

**Finding for MRSolve.** The engine model includes the **stock throttle bodies** (the region X 1316–1425, Z > 550). They
come off in our intake (CV 1.7.1 allows only one throttle, upstream of the restrictor). With them gone, the space above
the head opens up: the runners now clear the shoulder-harness bar by 42 mm. MRSolve's `CBR600RR_engine_frame.csv`
still contains them, so `checkFrameRules` will see phantom metal there. Delete the points inside that box (6, D8).

## 1. Engine anchors (measured)

| Anchor | Car frame, base pose | Engine frame (countershaft origin (1527, 0, 360)) | Note |
|---|---|---|---|
| Cylinder Y (1 = LEFT … 4) | Y +123, +48, −25, −100 | same Y | pitch ~74 mm; bank centre Y **+12** (not 0) |
| Intake head face, per port | (1332.5, Y, 548.5) | (−194.5, Y, +188.5) | port Ø38.6; axis 9.2° rearward of +Z. The stock insulator top is 35 mm higher (Z 583) |
| Exhaust flange face, per port | (1248, Y, 423) | (−279, Y, +63) | port Ø39 (spigot Ø48); outward normal (−0.56, 0, −0.83) |
| Oil filter | centre (1317, −20, 239), Ø65 | (−210, −20, −121) | axis forward and 11° down: access is from the front |
| Sprocket bolt circle | (1527, +121, 360) | (0, +121, 0) | MRSolve chain plane +115.8 (hub face vs chain line) |
| Sump lowest point | Z 79, X 1375–1584 | Z −281 | oil pan solid |
| Cam cover top / front | Z 638 at X ~1230; front X 1141 | — | |
| Stock throttle bodies (remove) | X 1316–1425, Z 550–629, Y −158…+182 | — | delete them from the engine cloud |

**Where these come from.** The SolidWorks `.STEP` export is edges only: 12 979 curves, no faces. The **Inventor `.stp`
(22 Jun)** is a full solid: 8 bodies, 5 420 faces. It sits in the same part frame (bounding boxes agree to 1 mm), so
`partGeometry`'s transform applies unchanged.

**Still unknown (no internal ports in the model):**
- the intake port length from valve to head face, assumed **70 ± 20 mm**;
- the valve timing, still the 2007 manual page (EVO 40° BBDC).

Neither moves an envelope by more than ±20 mm.

## 2. Tuning (analytic, weighted by D3)

- **D3 weighting.**
  - Engine-limited time is 13.4 s per Autocross + Endurance lap pair.
  - The weighted median is 11 125 rpm.
  - **47 % of all that time sits in one bin (11 000–11 250 rpm, 1st gear).** That looks like a QSS artefact, for example a
    held-gear or launch rpm clamp. Without it, the median is 11 625 and the mean 11 776. **MRSolve: please check that bin.**
- **Runners** (Helmholtz/Engelman, K 2.0–2.2, c at 40 °C, V_eff 88.5 cc, ID 38.6, port 70 ± 20 mm):

  | Physical runner (head face → bellmouth) | Tuned peak |
  |---|---|
  | 150 mm | 11 600 – 12 800 rpm |
  | **200 mm (nominal)** | **10 550 – 11 600 rpm** ← the sim's band |
  | 240 mm | 9 900 – 10 900 rpm |
  | **270 mm (reserve)** | **9 450 – 10 400 rpm** ← the 13 000-shift case |

  **D11 decides the nominal.** The envelope already holds 270 mm.
- **Plenum:** reserved at **6.0 L net**. The outer box is 140 × 170 × 330 mm, about 6.4 L net after the walls, fillets,
  bellmouths and the inner diffuser. Hamilton & Lee found power still rising up to 10 × Vd. The hull covers the plenum's
  position for both runner lengths.
- **Primaries:** **345 mm, equal length** (port face → 4-2 merge). Bell (k = 2) puts that at **11 280 rpm**.
  - **Port → 2-1: 425 mm, which puts it at 9 480 rpm.** That is the second reflection, covering the 13 000-shift case.
  - Firing order 1-2-4-3, so the pairs are **1-4 and 2-3**.
- **Diameters.**
  - Runner ID **38.6**, matched to the port.
  - Primaries **38.1 × 0.9 (ID 36.3)**, with a short cone from the Ø39 port. That keeps the gas speed up at restricted
    flow without a sharp step.
  - Secondaries **44.5**. Collector and tail **50.8**.
  - Muffler **Ø125 × 300** plus a quarter-wave branch of about 330 mm, tuned to 366.7 Hz (the 11 000 rpm sound test).
- **Throttle and restrictor:** a 48 mm cable butterfly and a 20.0 mm throat, as in rev A. The diffuser becomes **4.0° half-angle, 20 → 42 mm, 157 mm**, so it fits
  entirely inside the plenum's 170 mm depth (area ratio 4.4, against 5.8 in rev A).
  - 4° is inside the 3–6° range the FS studies favour.
  - The cost is a little pressure recovery. Check it in the planned 2-D axisymmetric CFD sweep.

## 3. The layout

### 3.1 Intake
**Runners.** They leave the head face along the port axis, bend rearward on a 50 mm centreline radius to **55° from
vertical**, and run straight into the plenum. That arc lets them pass **under and behind the shoulder-harness bar M3 x**
(X 1325, Z 660).
- The manifold flange bolts to the head (CV 1.3.3): no rubber-only mounting, and the stock insulators are replaced.
- The injectors and fuel rail sit on the runners near the flange.

**Plenum.** Its long axis runs along Y (Y −153 … +177), behind the bar and above the crankcase rear:
- runner 200: centre about X 1484, Z 673;
- runner 270: centre about X 1542, Z 713.

**Upstream chain: top entry, compact.**
- The diffuser sits inside the plenum.
- Only the **throat and nozzle (52 mm) and the throttle body (65 mm)** stand on the plenum's upper face. They sit at
  mid-depth on the cylinder-bank centre (Y +12), tilted 15° forward of vertical, then a 30 mm duct spigot.
- **Filter F1:** Ø130 × 120, horizontal along X, centred at **(1480, −120, 900)**, above the plenum on the right. It's
  fed by a ~140 mm duct from the throttle inlet.
- Top entry also gives the most even cylinder-to-cylinder distribution (Claywell et al.).
- **Why not side entry.**
  - Rev A's outboard filter, and every side-mounted filter (out, rearward, up-forward, up), break either **FS T 2.1.3**
    or the surface envelope. T 2.1.3 bars any part between the rear-tyre top (Z 523) and 700 mm that sits more than
    150 mm inboard of the tyre's inboard face (|Y| > 359.75) inside X 1213.5–1886.5.
  - **Filter A was 169 mm into that zone.**
  - A filter carried straight on the stack breaks the surface envelope at the 270 mm runner position, or hits the
    head-restraint bars if it's tilted forward.
- **F1 is the tightest intake part:** 5.2 mm over the required clearance to the MR002F head-restraint bar at Z 830,
  12.2 mm inside the surface envelope, and 3.8 mm from the plenum.
- **Fallback:** a remote filter in a cool-air box with a Ø70 duct. At 64.5 L/s the duct runs at about 17 m/s and costs
  about 0.1 % power over 0.7 m with bends.
- **Inlet air:** shroud F1 to a scoop on the engine cover. It sits over the engine, so hot under-cover air is the risk
  (2.4 % power at 40 °C vs 25 °C).

### 3.2 Exhaust, engine-fixed part (rides on the engine, rigid at the head)
- **Primaries** leave forward-down, drop in front of the crankcase (X ~1208), and are equal at 345 mm.
- **Merges** sit low and central under the crankcase front, above the main-hoop base lateral M1 x:
  - 4-2: 1-4 at (1245, +15, 136) and 2-3 at (1262, −62, 146);
  - 2-1: (1320, −20, 126).
- **Collector** runs right and rearward along the right of the sump to a **slip joint at (1400, −195, 150)**.
- Every point is ≥ 100 mm above the ground (pipe surface).

### 3.3 Exhaust, frame-hung part (route **R2**, preferred; rides with the rear post X, like the stopgap's muffler)
- **Tail.** From the slip joint the tail crosses **outboard through the side bay**, between the rear lower rail M1-PB and
  the bracing support M8-PB. It then rises **outboard of the frame**: at Y −365 it clears the rear wishbones, toe link
  and pushrod.
- **Muffler.** Ø125 × 300, at Y −355, Z 450, X 1640–1940:
  - inboard of the rear tyre, and below its top (Z 513 ≤ 523, so it stays outside the T 2.1.3 rear inboard keep-out);
  - outboard of the right rocker and damper.
- **Outlet.** (1995, −370, 452), aimed rearward and outboard. That is 445 mm behind the rear axle (limit 450) and Z 478
  at the pipe top (limit 600) (CV 3.1.2).
- **Why R2.** It crosses about 150 mm **over** the right half shaft wherever the diff sits (checked at 162 and 38.7 mm
  behind the axle), and it keeps clear of the planned undertray and diffuser.
- **Cost.** The part ahead of the rear axle sticks out sideways from the chassis, so it **needs a shield (CV 3.1.3)**:
  the sidepod or bodywork panel does that job.
- **R1s (alternate, low).** It fails at the base pose: the tail goes through PB x and the post base, and the muffler sits
  inside the inboard CV boot's clearance. It also needs a hole in the diffuser. Only use it if R2 fails at MRSolve's pose.

## 4. Clearances at the base pose (`check.py`; same tolerance as MRSolve: ISO 13920 B, 3.2 mm)
The margin is the gap minus what's needed: frame 15 + 3.2 mm, heat-sensitive parts 25 + 3.2 (shielded), engine 5 mm.

| Envelope | Tightest item | Gap / need | Margin | Engine | Surface env. | Z min |
|---|---|---|---|---|---|---|
| Runners (270 reserve) | shoulder-harness bar M3 x | 42.1 / 18.2 | **+23.9** | 13.2 | +137.7 | 526 (≥ 350 ✓) |
| Plenum hull | PT x (rear top lateral) | 23.5 / 18.2 | +5.3 | 57.9 | +29.5 | 592 |
| Throat + throttle stack (both plenum positions) | MR002F head-restraint bar | ≥ 51.9 / 18.2 | +33.7 | ≥ 190 | ≥ +52 | 740 |
| Filter F1 | MR002F head-restraint bar Z830 | 23.4 / 18.2 | **+5.2** | 226 | **+12.2** | 835 |
| Primaries 1 / 4 | M1 x (MH base lateral) | — | +5.6 | 13.4 | — | 116 |
| Secondary 1-4 | M1 x | — | **+2.6** | 50.9 | — | 103 |
| Collector to slip joint | M1 x | — | +38.0 | 43.1 | — | 100 |
| R2 tail | MH bracing support M8-PB | 23.9 / 18.2 | +5.7 | 62.7 | — | 124 |
| R2 tail | right half shaft (diff 38.7 behind) | 41.2 / 28.2 | +13.0 | | | |
| R2 muffler | rear post | 24.3 / 18.2 | +6.1 | 107.5 | — | 387 |
| R2 muffler | right rocker (shielded) | 43.1 / 28.2 | +14.9 | | | |
| Exhaust to runners (fuel rail and injectors) | — | 108.8 / 50 | +58.8 (CV 2.2.3) | | | |
| Head-restraint bars (MR002F geometry) | plenum and runners | ≥ 67 | > +49 | | | |
| FS T 2.1.3 rear-tyre keep-outs | every delivered part | — | ≥ +91.8 (closest: the R2 muffler) | | | |

**Notes:**
- Rev A's head-restraint clash is gone: with the real flange the plenum sits behind and below the head-restraint bars.
  The open question about re-laying the head-restraint support no longer matters at this pose.
- The moving parts are MR002F proxies (rockers, dampers, wishbones, toe link). Step 7 re-solves them, so MRSolve
  repeats the check.

## 5. Constraints and decisions for MRSolve and the team
1. **Engine cloud.** Delete the stock throttle-body points (box above) before any clash check.
2. **Harness bar M3 x:** a 23.9 mm margin at the base pose. Engine raise, nose-up pitch or a forward harness-bar move
   use it up.
3. **T 7.3.1.** The sump bottom is at Z 79. The line runs from the main hoop's lowest point (M1 tube underside, Z ~67)
   to the lowest triangulated member behind the sump (PB x underside, Z ~73.5), about Z 69–72 under the sump.
   - It **passes by about 7–10 mm** at the base pose. Rev A's fail used MR002F's raised rear rail.
   - Lowering the engine more than ~7 mm needs a skid plate.
4. **Fuel tank, zone A.** It must sit at **X ≤ 1138** (engine frame X ≤ −389) wherever it's below Z 503. That keeps it
   50 mm from every primary (CV 2.2.3), plus a shield on the face toward the engine.
5. **Undertray.** The underside of the header and collector is at Z ~100. Any floor surface under X 1180–1420 must sit
   **≤ Z 72** (25 + 3.2 mm, shielded), or carry a heat-shield patch there.
6. **Oil filter access is blocked** by primaries 2–4: the filter is front-facing at Z 239. **Decision for the team:**
   - a remote oil-filter adapter (~0.3 kg, two hoses);
   - or remove the spring-mounted header to change the filter.
7. **R2:** check at the Step 6/7 pose that the muffler stays outboard of the rocker plus 28 mm and inboard of the tyre;
   that its top stays ≤ the rear tyre top (T 2.1.3); and that the **outlet is ≤ X_axle + 450** (5 mm margin today). The
   loader moves the frame-hung part with the post X, not the axle X, so re-check the outlet whenever the post moves
   relative to the axle.
8. **Tighter spots:** secondary 1-4 vs M1 x (+2.6) and the plenum vs PT x (+5.3). Both are non-primary laterals that the
   member logic lets MRSolve move. **Filter F1 vs the head-restraint support (+5.2)** is the tightest intake item:
   - if the MR003 head-restraint support moves forward or up, it gains margin;
   - if it moves rearward or down, F1 goes to the remote cool-air box.
   - **Lowering the engine** helps every intake item at once (surface envelope, head-restraint bars, harness bar).
     T 7.3.1 allows about 7 mm before a skid plate (~0.4 kg) is needed.
9. **D11** (shift rpm) sets the nominal runner (200 vs 270). **D4** sets whether GT-SUITE is worth building.

## 6. Mass and CG (estimates: replace with CAD masses)
| System | Mass | CG (car frame, base pose) |
|---|---|---|
| Intake (runners + injectors + rail 0.75, plenum 0.6, nozzle 0.15, throttle 0.45, filter + duct 0.3, brackets 0.3) | ≈ 2.55 kg | ≈ (1480, −10, 730) |
| Exhaust, engine-fixed (primaries 1.19, secondaries 0.16, collector and tail 0.14, flanges and merge cones 0.6; 304SS 0.9) | ≈ 2.1 kg | ≈ (1240, −10, 260) |
| Exhaust, frame-hung R2 (tail 0.64, muffler 1.6, hangers 0.2) | ≈ 2.45 kg | ≈ (1700, −355, 430) |

Total ≈ 7.1 kg, about 0.4 kg more than rev A's estimate: the 1.5" primaries and 2" tail are heavier, but the primaries and runners are shorter. Pricing at MRSolve's 1.27–1.5 pts/kg, that is about −9 to −10.5 pts for the whole system.

## 7. How it was checked
- **Engine transform.** The solid's bounding box, mapped with `partGeometry`, matches MRSolve's engine box. The sprocket
  bolt circle lands at (1527, 121, 360), against MRSolve's countershaft at (1527, 360).
- **Waypoints.** Resampling them reproduces the checked polylines exactly (0.0 mm).
- **MATLAB.** `ieEnvelopesRevB.m` passes MATLAB's Code Analyzer with no issues. It hasn't been run inside MRSolve yet:
  the MRSolve chat should run it once against `engineEnvelopes(S)` on the same S.
- **Rules in the check.** FS T 2.1.3 rear-tyre keep-outs, CV 1.3.1 surface envelope, CV 1.3.2 (350 mm), CV 2.2.3
  (50 mm exhaust to fuel), CV 3.1.2 outlet box.
- **Clearance method.** Capsule-to-tube distances use exact segment–segment geometry. Engine clearance uses a KD-tree on
  the CAD cloud. The surface envelope is MRSolve's hull definition, rebuilt from the station table.
