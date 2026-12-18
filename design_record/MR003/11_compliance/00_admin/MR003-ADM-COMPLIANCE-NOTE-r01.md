# MR003-ADM-COMPLIANCE-NOTE-r01: method note for MR003-ADM-COMPLIANCE-DATA-r01.xlsx

23 Nov 2026. Midnight Racing MR003, FS 2027 v1.0. Car frame: X rearward from the front axle, Y left, Z up, mm. Tags: [S] sourced, [C] computed in this pack, [A] assumed. Weld basis 305 assumed; T 3.2.4 180 MPa open.

## Basis (assembly state 23 Nov)
- Frame r6.3g8 (bulkhead -6, re-centred RR5 ears, PB-PM 31.75 x 2.108).
- Steering r1e, registered as STR-STEER r05: 6.04 mm exact to the cambered rim [S coordinator].
- Plenum r2b side box: CV 1.3.1 42.4 / 23.7 mm, T 2.1.3 15.0 mm [S MR003-IE-PLEN-NOTE-r02b.md, via the coordinator].
- IA FSAE-IA-12 + welded 1.5 mm AIP B; tank r04; LV battery r02; FL1 sleeve; S1 r2k; exhaust H2a; FW r4 hole L.
- Uprights / hubs r02a PROVISIONAL; ARB r01a; ROCKR r03b.
- Scores: model B, 572.07 / 600.40 / 409.19.

## Method
1. **Rules.** Every clause of T 2–T 13 and CV 1–4 was parsed from `FS_Rules_2027_v1.0.txt` (one row per clause), plus D 6.1.1, IN 7.1.3, IN 10.1.1, A 5 and 4 packaging rows. T 14 / T 15 (DV), CV 5 (hybrid) and EV are one N-A row each.
   - About 170 rows carry evidence from the workstream notes and from this pack's own checks.
   - Rows with no evidence anywhere in the data set are **OPEN, "not verified"**. Their requirement column holds a verbatim excerpt of the rule. There are 261 such rows, mostly T 11 LV electrical, T 6 brakes, T 9 compressed gas, T 13 equipment and CV 1 / CV 2 detail.
   - Nothing is marked PASS without a file and a method.
2. **Geometry [C].** 28 current car-frame STEPs (`_SW` files mirrored) were tessellated in the cloud with OCP. Then:
   - keep-outs, T 8 boxes and ground clearance were measured at true static (0.370° pitch about the rear-axle ground line, front +10);
   - T 3.17.2 was taken from an exact B-rep section of SAF-IA r02;
   - T 2.6.4 from CORNERF / R r02a about the cambered bore axis;
   - T 4.3.1 helmet distances from the r04 drivers against the skeleton;
   - Table 2 sections, the brace angle and the node diff vs r6.3e from the skeleton.
3. **Figures.** 14 annotated renders are in `compliance_figs\`. Each is named `MR003-ADM-COMPLIANCE-FIG-<ruleID>.png` after the lead rule of its group.

## New findings in this pack [C]
- **T 3.17.2:** box top 347.20 true static, a 2.80 mm margin. With the 22.1° IA angle tolerance it is 348.42 (1.58 mm).
  - FRM_008 quotes 3.43 / 2.22, which is 0.6 mm optimistic.
  - The rule passes, but the team's ≥ 2 mm target is not met with tolerance.
- **T 2.6.4, upright:** upright and UBJ bracket 5.50 mm, GP200 12.5 mm to the r 159 barrel. The rim radius is assumed [A], so measure the Keizer.
  - `uprights_r2\t264_static.json` (4.56) is a stale pre-clip value.
- **T 4.3.1** re-measured: 95M 89.1, tallest 68.8, 5F 94.9 mm, which matches r3b.
  - Cockpit, hoop and SIS nodes are unchanged from r6.3e to r6.3g8; only the bulkhead, steering, rear actuation and FW stations moved. The r3b cockpit checks therefore carry over.
- **T 8.2:**
  - FW top 335.0 (15.0 mm margin); RW top 1091.3 (8.7); RW rear 2048.1 (7.7 to the loaded-radius line).
  - RW width margin is 27.9 mm to the real tyre (r3 quoted 3.5 against the old tyre).
  - RW lowest point 706.8 true static: if the rear ride height is lowered more than 6.8 mm, the RW enters the narrower band (T 8.2.4 condition).
- **CV 3.1.2:** 68.4 / 110.8 mm. **CV 1.3.1 on plenum r2:** 24.85 mm (r2b: 23.7 [S]).
- **CV 1.3.3 / T 10.2.2 conflict:** the plenum r2 note still lists Nord-Lock at the head flange. RULES_004 says Nord-Lock is not positive locking.

## Replacing images with SolidWorks screenshots
1. Save the SolidWorks screenshot over `compliance_figs\<same file name>.png`, same view and same annotations.
2. Run `python MR003-ADM-COMPLIANCE-REFRESH-r01.py` in this folder. It remakes `compliance_figs\thumbs\` and re-anchors every thumbnail in Rules column M.
3. Column L holds the hyperlink to the full-size PNG (a relative path), so keep the xlsx and `compliance_figs\` together.

The cloud build scripts are in `MR003-ADM-COMPLIANCE-SCRIPTS-r01.zip`. `rows.py` holds the evidence rows; `build.py` builds the workbook.

## Limits
- Static geometry only: no new kinematic sweeps; swept values are [S] from the workstreams.
- Bodywork r1-A is CONCEPT and is excluded from pass / fail.
- Mesh measurements (1–2 mm chordal deflection) are accurate to ±1 mm on curved surfaces. IA and upright use exact sections or clipped planar faces.
