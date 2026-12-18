# MR003 intake and exhaust envelopes, rev C (16 Nov 2026)

**What this is.** Rev C applies MRSolve's reply r1 (`MR003/inputs/MRSolve_reply_IE_revB_r1.md`: D4, D9, D11, D12 and its
rev B integration) to rev B. Everything in `MR003_intake_exhaust_envelopes_revB.md` still stands except the items listed
below.

**Axes.** Car frame, X rearward, Y LEFT, Z up, mm. MR002E base pose.

**Files.**
- `MR003_ie_capsules_revC.csv`: same columns and the same `ieEnvelopesRevB.m` loader as rev B. Point the loader's
  `opts.file` at it, or overwrite MRSolve's `data/car/MR003/` copy.
- Repo copy: `proposals/ie_revC/`.
- Scripts: `MR002F/MR002F_tools_bundle_part4.py.txt`, which now includes `filter_search.py`.

## 1. Decisions taken from the r1 data

| Item | Rev B | Rev C | Why |
|---|---|---|---|
| Runner nominal | 200 mm | **200 mm (kept)** | D11: shifting at the wheel-force crossover keeps the full-throttle band at 10 750–13 000 rpm. 200 mm tunes to 10 550–11 600 rpm |
| Runner reserve | 270 mm (13 000-shift insurance) | **230 mm** = top of the dyno bracket | D11: a 13 000 rpm shift costs **4.47 pts**, so the team won't run it. 230 mm still covers tuning down to ~10 000 rpm (bracket below) |
| Dyno bracket | 220–340 (rev A) | **150 / 200 / 230 mm** → 11 650–12 800 / 10 550–11 600 / 10 050–11 050 rpm | Helmholtz, K 2.2…2.0, port 70 ± 20 mm |
| Secondary merges | Z 136 / 146, 2-1 Z 126 | **Z 142 / 151, 2-1 Z 132** | MRSolve checks exhaust-to-frame at 15 + **4.0** mm. Secondary 1-4 vs M1 x was −1.1 mm; it is now **+7.8** |
| Filter F1 | Ø130 × 120, horizontal, (1480, −120, 900) | **Ø110 × 120 cone, axis vertical, centre (1460, −120, 900)** | MRSolve keeps a **15 mm production margin + 7.2 mm tolerance** inside the surface envelope, and F1 was −4.9 mm. `filter_search.py` finds **no legal place for a Ø130 filter** at that margin. Ø110 has 57 legal positions; this one has the best margin |
| Tuning model | analytic, GT-SUITE decision pending D4 | **Apply for the free GT-SUITE FSAE licence now; build the 1-D model after the CAD freeze** | D4: **+1.30 pts per 1 % torque**. A 1-D-tuned intake and exhaust worth 3–5 % in the 10–12.6k band (where tuning still adds air, below choke) is worth about +2–4 pts
(D4: +1.08 pts per +2 % in 10–12k, plus part of the 12–14.4k band). That is above the price of the work. It doesn't change the envelopes |

**Filter sizing.** At choke the filter flows 64.5 L/s (137 cfm, 40 °C). Pick the Ø110 × 120 cone from the vendor flow
chart so that **ΔP ≤ 250 Pa at 65 L/s**, which costs about 0.25 % of power. If no cone that size meets this, the fallback
is a remote cool-air box: rev B §3.1, a Ø70 duct, about 0.1 % loss.

**The 11 000–11 250 rpm bin.** MRSolve confirms it is a QSS artefact: the launch clutch-slip branch holds every hairpin
exit below 48 km/h at 11 101 rpm.
- The tuning weighting therefore uses the 10.75–13k band **without** that bin: median 11 625, mean 11 776.
- The 200 mm nominal centres a little low, at ~11 050. That is on purpose: real hairpin exits run at 6–11k, and MRSolve
  can't price them until the launch branch is fixed. D4's zeros below 10k are a lower bound.
- The dyno bracket settles it.

## 2. Margins at the MR002E base pose, MRSolve's tolerances
Required: intake 15 + 3.2 mm and exhaust 15 + 4.0 mm to the frame; 25 + 4.0 mm exhaust to heat-sensitive parts
(shielded); 15 + 7.2 mm inside the surface envelope.

| Envelope | Tightest | Margin over the requirement |
|---|---|---|
| Runners (230 reserve) | shoulder-harness bar M3 x | +23.9 |
| Plenum hull (200–230) | PT x | **+44.5** (rev B +5.3: the smaller reserve shrinks the hull) |
| Throttle stack, both positions | MR002F head-restraint bar Z830 | +33.7 |
| **Filter F1 (rev C)** | MR002F head-restraint bar Z1020 | **+18.6**; surface envelope **+47.3**; 10.6 mm to the plenum, 32 mm to the stack |
| Primaries 1 / 4 | M1 x | +10.8 |
| **Secondary 1-4 (rev C)** | M1 x | **+7.8** |
| R2 tail | M8-PB (right) | +4.9 |
| R2 muffler | rear post | +5.3 |
| Exhaust to runners (fuel rail and injectors, CV 2.2.3) | — | gap 108.8 (needs 50) |
| FS T 2.1.3 rear-tyre keep-outs | R2 muffler | +91.8 |

No delivered item has a negative margin. The alternate R1s still fails at the base pose, unchanged.

## 3. Open items carried forward
1. **Rear cage (new member logic).** RUFAI and RLFAI leave the main hoop, and the rear suspension gets its own cage
   around the diff, so the R2 tail's way out (between M1-PB and M8-PB) will change. **What R2 needs from the new rear
   members, at the base pose:**
   - an opening at least **90 mm** across (Ø52 tail + 2 × 19 mm) in the right side bay, at about X 1420–1500,
     Z 140–230;
   - nothing in the muffler zone, **X 1640–1940, Y −290 … −420, Z 387–513** (a frame tube there needs 19 mm to the
     shell).

   If the cage closes that bay, the tail can pass above the cage's lower rail. Send the r2 member logic and I'll
   re-route.
2. **Head-restraint support (D12).** F1 is checked against the MR002F laterals (Z 830 / 1020 on the leaned main-hoop
   plane). Re-check when MR003's head-restraint support is drawn: F1 has +18.6 mm to give.
3. **Fuel tank (D9).** Endurance takes about 2.9 kg ≈ 3.9 L (uncalibrated fuel model). **Zone A must hold ≥ 4.7 L
   usable, about 5.5 L gross** with ullage and the pickup well.
   - Rev B's 50 mm rule to the primaries still applies: tank at X ≤ 1138 wherever it's below Z 503.
   - The tank volume check needs the firewall and seat-back position, from the frame CAD.
4. **Oil filter access** (rev B §5.6): still a team decision, a remote adapter or removing the header.
5. **GT-SUITE.** Apply through Gamma Technologies' FSAE programme (two free seats). I can draft the email.
