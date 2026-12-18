# MR003 compliance pack r3b: chassis, restraint, Percy and driver ergonomics (FS 2027 v1.0)

Midnight Racing, MR003, frame **r6.3e** (issued skeleton `C:\MR003_CAD\MR003_frame_r6p3e_skeleton.csv`, FE job e062), tabs r6.3f, systems r3. Car frame: X rearward, Y left, Z up, mm. `_rh` = SolidWorks copy (Y_sw = -Y_car). Tags: [S] sourced, [C] computed, [A] assumed. Weld basis: **305 assumed; T 3.2.4 180 MPa open**. Built 22 Nov 2026 in a fresh session: the r1/r2 ergonomics and audit scripts were lost with the old cloud workspace and were rebuilt here (scripts zip in this folder).

## 0. r3b changes (22 Nov, lead-approved fixes)
1. **Shoulder-harness tabs 5 mm lower**: holes (1194, +-102.5, 673); 4 plates 3 mm 4130 coped to the bar (welded arc 120-235 deg, bottom edge Z 652.3), 0.062 kg. T 5.5.5: Percy +8.0 (centre) / -16.9 (tangent), 95th male -13.0, 1930 mm -18.1 (limit -20), 5th female -1.6. 13 kN per belt: lug a = c = 10.0 mm (EN 1993-1-8 needs 9.9 / 6.1), bearing 192 MPa, weld 152 MPa vs 180 (worst strap angle), bar torsion 70 MPa, bar local collapse 18.3 kN. `MR003_harness_shoulder_tabs_r3b(_rh).step` replaces MR003A_SAF_004_HarnessMountsShoulderTabs. Harness re-exported: `MR003_harness_6pt_95M_r3b`.
2. **Fore-aft adjustable head restraint** (replaces the per-driver spacers): rails 2 x 25.4 x 1.245 4130 on 4 mm tabs on the MH legs at Z 870 (|Y| 252.7, 90 mm outboard of the helmet), 6061 3 mm carriage on 6061 sleeves, M6 8.8 index pins, pad 180 x 200 x 40 SFI 45.2 with a high / low carriage hole row. Positions: **PA** pad face X 1116, centre Z 909 (95th male gap 20.4, 1930 mm 10.5); **PB** X 990, Z 819 (5th female 19.8). Contact 85.6-114.4 mm from the pad edges. 126 mm of travel; add an intermediate hole (X 1053) for mid-size drivers. T 5.7.3: worst 132 MPa (U 0.43 / 0.73 on 180), pins 20 MPa. Clear of the firewall (26.5 mm), belts (35 mm, PB with the 5th female's belts), MH (44 mm); inside the rollover envelope. P0 (the old fixed pad face X 1163.4) is not a position: it fouls the firewall reference. Mass about 1.24 kg (+0.5 kg on the fixed pad). Percy is now placed 25 mm from PA: T 4.3.1 65.2 / 253.9 mm. STEPs: `MR003_head_restraint_adjustable_r3b_PA` and `_PB` (car + _rh).
3. **30 mm steering-wheel hub spacer** (QR to wheel, 6061, D75, 6 x M5 on PCD 70 [A: match the Lifeline QR / wheel drilling], 0.32 kg): wheel adopted at centre X 290; with the spacer the wheel moves +28.2 X / -10.3 Z along its axis (axis from `MR003_steering_wheel_r1`: rim top toward the driver). 5th female elbow 157.5 -> **138.6 deg** (129 deg if her seat is 80 mm forward instead of 60, but then lap 46 deg and PB must move to X 970); knee-to-rim 30 mm. T 2.8.6 108.8 mm, T 2.8.8 +20.9 mm. 95th male without spacer: 135.6 deg, knee-to-rim 43 mm (with it 126 deg but 15 mm knee room: big drivers run without). STEP `MR003_steering_hub_spacer_30mm_r1`.
4. **Seat-buck check sheet**: `MR003_seat_buck_check_sheet_r1.md`.
Updated: `MR003_ergonomics_checks_r3b.json`, `MR003_rules_audit_r3b.csv`, figures `MR003_cockpit_side_drivers_r3c.png` (r3b style), `MR003_driver95M_harness_views_r3b.png`, driver STEPs `*_poseB_r3b` (arms to the X 290 wheel; 5th female to the spacer wheel).

## 1. Result in one screen

**84 rule rows: 34 PASS, 26 PASS with a stated condition, 1 FAIL, 23 OPEN** (part, certificate, test or ruling not yet available). Member table: 49 rule members PASS T 3.2.1 on nominal size (0 FAIL), 9 non-structural by T 3.2.5, 26 non-primary.

**The one FAIL: lap + anti-submarine anchorage (T 4.5.3 / T 4.5.4).** The two tabs per side sit 30 mm apart on the plain 31.75 x 1.245 lower side-impact tube at FL1, so they must carry 19.5 kN together. That tube collapses locally at 13.5 kN (250 mm fixed span, Su 365, plastic modulus) or 6.8 kN (simply supported, the T 4.5.5 test-fixture geometry) [C]. The 20 Nov frame check found the same (about 6x overstress); r6.3b then removed the FL1 cross tube, and a strut to the F8-M1 diagonal does not help (it lands mid-span: T-joint, still 3.8x).
**Fix (recommended):** a 2 mm 4130 full-wrap sleeve, 250 mm long, centred on FL1 on each lower SIS tube: 246 MPa elastic at 19.5 kN (fixed span, below 305), 40 kN collapse; **+0.42 kg per side**. STEP: `MR003_lap_anchor_sleeve_FL1_r3(_rh).step`. Check the sleeve-end weld toes for fatigue in the normal load cases (F1-FL1 is the frame's worst member, U 0.959, at its F1 end).

**Conditions that must be met for the PASS-C rows (the high-risk ones):**
1. **Tube wall as delivered** (T 3.2.1): 31.75 x 1.245 has A = 119.31 vs 119 mm² (+0.26 %); 30 x 2.0 has zero wall margin. Measure every length, or buy 31.75 x 1.5 for the impact class.
2. **Material certificates** (T 3.2.2): if the 0.049 in tube is 4130, T 3.4 alternative-material documentation applies.
3. **Floor closeout on top of (or at the centre of) the lower SIS tubes** (T 3.15.1). An under-slung closeout fails the upper-SIS band by 15.1 mm.
4. **Bulkhead 350.00 high, 399.95 wide** (T 3.17.7): jig to 349 +0/-1, or add the diagonal.
5. **MH brace angle 30.50 deg** (T 3.11.3): move CT 10 mm rearward (31.96 deg) or hold CT to +0/-1 in the jig.
6. **Seat back built <= 29 deg** (T 5.1.3), else the lap window becomes 60-80 deg.
7. **Head restraint set to the driver's position** (PA / PB index, T 5.7.2), checked in the seat buck.
8. **Lap belt on the forward tab** (792.5, +-241.4): 51.9 deg; the aft tab gives 46.8 deg.
9. Rules questions to send: T 2.8.9 (rack on FBHS-class stubs), T 5.4.4 measurement convention (hip centre vs belt segment: 51.9 vs 39.3 deg), T 4.7.3 Nomex floor as "non-brittle", T 4.2.3 knees above the upper SIS in side view (handoff item).

**New action found:** T 5.9.1: the steering column and U-joint U1 (x -41.8) are moving steering parts inside the zone FH -> 100 mm behind the pedals: add a removable cover.

## 2. Rule table (r6.3e, r3b)

| rule | requirement (paraphrased) | MR003 r6.3e value | margin | status | note / action |
|---|---|---|---|---|---|
| T 2.2.1 | Static ground clearance >= 30 mm (frame) | lowest tube underside z 52.8 (DLa-DHa) at design ride height | +22.8 | PASS | frame only; floor / undertray: aero (concept) |
| T 2.5.1 | >= 50 mm usable travel, >= 25 mm jounce | RR5 50.86 mm; F05C with packers at 25 mm wheel travel (corner solves) | - | PASS | from the issued corner solves |
| T 2.5.2 | Suspension mounting points visible | CAD / covers | - | OPEN | inspection item |
| T 2.6.1-2.6.4 | Wheel retention, lug bolts, 5 mm radial to rim | uprights / hubs not designed | - | OPEN | uprights r1 placeholder |
| T 2.8.3 | Positive steering stops on the rack | NARRco rack (vendor) not measured | - | OPEN | rack measurement |
| T 2.8.6 | Wheel <= 250 mm behind the FH rear surface | adopted X 290: 80.7 mm; with the 30 mm hub spacer: 108.8 mm | +141 min | PASS | r3b: wheel X 290 adopted; spacer for small drivers |
| T 2.8.8 | Wheel top not above the FH top surface | X 290: top z 708.4; with spacer 698.1 (vs 719.0) | +10.6 / +20.9 | PASS | D220 outer; tilt from MR003_steering_wheel_r1 (top toward the driver) |
| T 2.8.9 | Rack attached to primary structure; stationary parts inside the rollover envelope | rack clamps on RS-RK stubs 25.4x1.245, PU-RK, PL-PU 25.4x1.245 (FBHS class 1.2/91/6695: A 94.5, I 6909) ending at PL | A +3.8 %, I +3.2 % | PASS-C | declared front-bulkhead-support members (T 1.1.12): confirm the reading with an FS rules question |
| T 2.9.1/2.9.2 | Wheelbase >= 1525; track ratio >= 75 % | 1550; 96.8 % | +25 mm | PASS |  |
| T 2.1.3/2.1.4 | Keep-outs ahead/behind tyres | FW r4 true static >= 80 (>= 75); IE H2 tail 28.4 mm (on r6.3d) | - | PASS-C | aero / IE are concept-level; H2 re-check on r6.3e open (IE stream) |
| T 3.1.1 | Two braced hoops, bulkhead + support + IA, SIS | all present as tubes; IA / AIP parts not in the data | - | PASS-C | IA / AIP: T 3.17 rows |
| T 3.2.1 (hoops) | Hoops + harness bar 2.0 / 173 / 11320 | 30 x 2.0: A 175.9, I 17329 | wall 0.0 %, A +1.7 % | PASS-C | ZERO wall margin: any negative wall tolerance fails; measure every length |
| T 3.2.1 (impact class) | Bulkhead, bracing, SIS, harness attach 1.2 / 119 / 8509 | 31.75 x 1.245: A 119.31, I 13902 on 18 primary members | A +0.26 % | PASS-C | HIGH RISK: area < 119 below wall 1.242 mm; or buy 31.75 x 1.5 (+19 % A, ~+1.8 kg) |
| T 3.2.1 (support class) | FBHS / MH bracing supports 1.2 / 91 / 6695 | 25.4 x 1.245: A 94.5, I 6909 | I +3.2 % | PASS-C | I < 6695 below wall 1.200 mm |
| T 3.2.2 | Unalloyed carbon steel C <= 0.3 %, Mn <= 1.7 %, other <= 0.6 % | mill certificates not in the data | - | OPEN | HIGH RISK: 0.049 in wall often stocked as 4130 -> T 3.4 alternative-material route |
| T 3.2.3 | Holes in primary members in the SES | hole schedule not in the data (harness, firewall, inspection) | - | OPEN | SES |
| T 3.2.4 | SES steel properties 305 / 365 non-welded; 180 / 300 welded | frame FE on 305 /1.5 /1.15 with gusset credit; 21 members exceed 1.0 if the 180 basis is applied everywhere | - | OPEN | weld basis 305 assumed; T 3.2.4 180 MPa open |
| T 3.2.5 | Wall < 1.2 or I < 6695 = non-structural | 9 members 19.05 x 0.889 (BX braces, HX truss, F1-F1, PL-F7): none in a rule position | - | PASS |  |
| T 3.2.6 | Bent / multi-tube primary member supported | BB-PL-F1 kinked 16 deg at PL, supports BT-PL / PL-F8 (<= 30 deg); lower SIS one uncut tube F1-M1 | - | PASS-C | build the lower SIS as one 1079 mm tube per side |
| T 3.7.1-3.7.5 | SES + SE3D submitted, approved SES at inspection | FS SES (competition website) not yet filled; SE3D = SolidWorks frame r6.3e (being built) + intake, fuel tank, filler neck (CV) | - | OPEN | evidence table in this pack; A 5.7 SESA is monocoque-only |
| T 3.8.1 | Hoops integrated by node-to-node triangulation | side-view primary frame rank 19, 0 mechanisms (r2 audit; r6.3e adds members only) | - | PASS |  |
| T 3.8.2 | Bend CLR >= 3 x OD (90 mm) | FH R150/R150; MH R100/R150/R150/R100 | +10 mm min | PASS | bend section sample at inspection |
| T 3.8.3 | No primary structure > 30 mm below hoop ends | hoop feet z 82.7 = lowest primary level in the hoop planes | - | PASS |  |
| T 3.8.5 | Mounting plates on hoops >= 2 mm steel | pickup tabs 3 mm; shoulder tabs 3 mm 4130; HR tabs 3 mm | +1 mm | PASS | make the five FH gussets 2.0 mm (+0.05 kg) to avoid a debate |
| T 3.8.6 | 4.5 mm inspection hole per hoop | not in the data | - | OPEN | add to the hoop drawings |
| T 3.8.7 | Items outside the envelope on the MH / braces need bracing | RW on S1 necks on PM (not on the MH or braces); harness bar, HR tube inside | - | PASS | keep wing loads off the MH braces |
| T 3.9.1-3.9.4 | MH one piece; < 10 deg; braced bends | one polyline 2702.8 mm; 0.0 deg; planar | 10 deg | PASS |  |
| T 3.10.1-3.10.3 | FH closed, <= 20 deg | one tube, 0.0 deg | 20 deg | PASS |  |
| T 3.11.1-3.11.2 | MH braces each side, opposite side of the top | MB-CT rearward | - | PASS |  |
| T 3.11.3 (height) | Braces attach <= 160 below the MH top | 142.7 mm | +17.3 | PASS |  |
| T 3.11.3 (angle) | Included angle >= 30 deg | 30.50 deg true (31.45 side view) | +0.50 deg | PASS-C | MARGINAL: CT built 3.4 mm forward fails; move CT_L/R 10 mm rearward (-> 31.96 deg) or jig CT to +0/-1 |
| T 3.11.4-3.11.5 | Braces straight; foot triangulated to M8 / M1 | CT-M8, CT-CU-M1 with M8-CU | - | PASS |  |
| T 3.12.1 | FH braced forward, 2 straight tubes >= 100 apart at the hoop | BT-FB each side, 216 mm apart at the hoop | +116 | PASS |  |
| T 3.12.2 | FH brace <= 50 mm below the FH top | FB on the R150 bend (0.0 mm off the centreline): centreline 29.1, lower edge 44.4 below the top surface | +5.6 (edge) | PASS | r6.2 FAIL closed (FB moved onto the bend in r6.3) |
| T 3.12.4 | Extra braces if FH leans back > 10 deg | 0 deg | - | PASS |  |
| T 3.14.1 | Bulkhead support: upper / lower / diagonal per side | BT-F8 (0 mm from top / USIS node), BB-PL-F1, BT-PL + PL-F8 | 50 / 50 | PASS |  |
| T 3.15.1 (layout) | SIS: upper hoop-to-hoop, lower base-to-base, diagonal | F8-M8; F1-M1 (one tube); F8-M1 | - | PASS |  |
| T 3.15.1 (height) | Upper SIS completely 240-320 above the lowest inside point | floor on top of the lower tubes: 271.6-303.3; at tube centre: 287.4-319.2; under-slung: 303.3-335.1 | +16.7 / +0.8 / -15.1 | PASS-C | PASS only if the floor closeout sits on top of (or at the centre of) the lower SIS tubes; an under-slung closeout FAILS by 15.1 mm |
| T 3.15.2 / CV 1.3.2 | Intake < 350 mm needs a rear impact structure | lowest intake part z 526 | +176 | PASS |  |
| T 3.16.1-3.16.5 | Bolted primary joints 30 kN; 1 x M10 8.8 on axis for bracing | removable MH braces: double-lug, one M10 10.9 per end, worst check 0.97 at 30 kN (r6.3 design) | +3 % | PASS-C | tight: include in the SES; backing plates n/a (lug joint) |
| T 3.17.2 | IA 100x200x200 ahead of the bulkhead, <= 350 above ground | bulkhead face spans z 158.1-508.1 | +91.9 | PASS-C | standard IA part not in the data |
| T 3.17.3/3.17.7 | AIP 1.5 mm steel welded; standard IA without diagonal only if bulkhead <= 400 x 350 | 399.95 x 350.00 | 0.05 / 0.00 mm | PASS-C | ZERO margin: jig the bulkhead 349 +0/-1 (skeleton META) or add the diagonal / AIP test |
| T 3.19.4 | FW mount failure <= 25 kN (standard IA) | F1 arms (aero concept) | - | OPEN | aero stream |
| T 3.20.1 | Pedals, MCs behind the bulkhead rear plane and 25 mm behind the AIP | pedal box is a CONCEPT placeholder | - | OPEN | pedal box concept |
| T 4.1.1 | Cockpit opening template passes to below the USIS | inner USIS 357.6 wide at the FH, 576.6 at the MH; length 1043 between hoops | +3.8 / side | PASS-C | indicative: Figure 11 dimensions from the 2026 figure (no 2027 change listed); wheel removed |
| T 4.2.1 | Internal cross-section template to 100 mm behind the rearmost pedal (x -99.7) | FH inner +-179.7; stop plane +-178.3 (BT-F8), +-182.7 (PL-F8); column at z 586 leaves 475 mm below it | +3.3 / side | PASS-C | indicative; adjustable pedals at the most forward position; rack and U2/U3 are ahead of the stop plane |
| T 4.2.3 | Feet and legs inside the primary structure (side + front view) | side: 282 mm below the BT-FB silhouette ahead of the FH (95M); front: leg outer /Y/ ~156 vs 178.8 inner | +282 / +23 | PASS-C | feet at /Y/ 100 assumed (pedal box concept) |
| T 4.3.1 (Percy) | Helmet >= 50 mm from FH-MH top line and MH top - brace foot line | Percy placed 25 mm from the rearmost adjustable-HR pad position PA (face X 1116): 65.2 / 253.9 | +15.2 | PASS | r3b: PA is the rearmost HR position |
| T 4.3.1 (team drivers) | Same, for all team drivers | 95M ANSUR 88.9 / 258.5; tallest 1930 mm 68.7 / 238.9; 5F 94.7 / 403.3 | +18.7 (tallest) | PASS-C | model drivers; check each real driver in the seat buck |
| T 4.3.2-4.3.4 | Percy template, 915 mm hip to pedal, 25 mm from HR | links 490.0 / 280.0; hip to pedal face 921.35 | +6.35 | PASS-C | pedals at their frontmost position must keep >= 915 |
| T 4.4.1 | Shoulder guard under neck-height side members | none alongside the neck (MH braces run rearward) | - | PASS |  |
| T 4.5.2 | Bolted harness brackets 2 x M8 8.8 | tabs welded; harness eye bolts 7/16-20 gr 8 double shear (shoulder) | - | PASS-C | applies to bolted brackets only |
| T 4.5.3 (shoulder) | Shoulder attachments support 13 kN | r3b tabs (holes Z 673): lug a/c 10.0 / 10.0 (req 9.9 / 6.1, EN 1993-1-8); bearing 192 MPa; weld 3 mm fillet 2 x 30 mm per plate 152 MPa (worst strap angle +10) vs 180; bar torsion 162 N m -> 70 MPa; bar local collapse 18.3 kN | weld +15 % | PASS | 4130 Sy 460 assumed: confirm with the cert |
| T 4.5.3/4.5.4 (lap + anti-sub) | 13 kN lap, 6.5 kN anti-sub; 19.5 kN if < 100 mm apart | tabs 30 mm apart -> 19.5 kN on the plain 31.75x1.245 lower SIS at FL1: local collapse 13.5 kN (fixed) / 6.8 kN (T 4.5.5 fixture, simply supported); elastic 2.7 GPa | -31 % | FAIL | FIX: 2 mm 4130 full-wrap sleeve 250 mm at FL1 (+0.42 kg/side): 246 MPa elastic (fixed), 40 kN collapse. STEP in this pack |
| T 4.5.5 | Tabs < 1.6 mm steel need a physical test | tabs 3 mm 4130 | +1.4 mm | PASS | calculation route (SES) |
| T 4.6.1 | Seat lowest point not below the upper face of the lower SIS | 12.8 mm for seat shell + padding | +12.8 | PASS-C | foam seat must keep its lowest point above z 98.6 |
| T 4.6.2 | Touchable surfaces < 60 C (8 mm insulation / 25 mm gap / 0.4 mm shield) | engine cam cover 40.4 mm from the Percy back line | - | OPEN | seat + firewall + insulation must fit in 40 mm |
| T 4.7.1-4.7.4 | Floor closeout bulkhead -> firewall, non-brittle, gaps <= 3 | BA1 floor (Nomex sandwich) is the aero floor | - | OPEN | define the closeout (see T 3.15.1 condition); Nomex sandwich "non-brittle" needs a ruling |
| T 4.8.1-4.8.6 | Firewall to fuel / oil / LV battery covering the tallest driver | firewall reference r1 exists (X 790-1225) | - | OPEN | coverage vs the tallest driver to check in CAD |
| T 4.9.1 | Controls operable inside the SIS outer planes | hands on the wheel /Y/ <= 110; other controls not in the data | - | PASS-C |  |
| T 4.10.1 | Visibility 100 deg each side; forward | 95M eye looks 11.9 deg down over the FH top; nothing above the USIS beside the head | - | PASS-C | cockpit surround (bodywork, concept) must stay below the eye line |
| T 4.11.1 | Egress < 5 s with the wheel connected | knee-to-rim at X 290: 95M 43, tallest 51; 5F with spacer 30 mm | - | OPEN | physical test (seat buck sheet); remove the hub spacer for big drivers |
| T 5.1.3 | Upright (<= 30 deg) vs reclined | Percy torso 29.01 deg -> upright | 0.99 deg | PASS-C | seat back must be built <= 29 deg, else the lap window becomes 60-80 deg |
| T 5.2.1-5.2.2 | Harness SFI 16.1/16.5/16.6 or FIA 8853/2016, labels | purchase item | - | OPEN |  |
| T 5.3.1 | Belts on primary structure meeting T 3.2 | shoulder: 30x2 bar (hoop class); lap/anti-sub: lower SIS 31.75x1.245 (harness class) | - | PASS |  |
| T 5.3.2 | Attachment points on the driver side of the firewall | shoulder holes 40 mm ahead of FIREWALL_UPPER_MH; lap tabs clear of FIREWALL_POCKET_FL1 (13 mm) | - | PASS | systems r3 |
| T 5.3.3 | Approved SES; belts not over the seat sides; seat holes grommeted | seat not designed (foam) | - | OPEN |  |
| T 5.4.3 | Lap belt pivots freely (shouldered / eye bolt) | tab bolts modelled; bolt type not specified | - | OPEN | specify shoulder bolts |
| T 5.4.4 | Lap belt 45-65 deg (upright) | hip-centre convention, lap on the forward tab (792.5, +-241.4): Percy/95M 51.9, tallest 52.8, 5F 49.9 (seat +80 / -60) | +4.9 min | PASS-C | belt-segment reading gives 39-42 deg: get the measurement convention confirmed; lap on the FORWARD tab |
| T 5.5.1-5.5.2 | Shoulder harness behind the driver on primary structure, straight bar | M3-M3 30x2 straight between the MH legs | - | PASS |  |
| T 5.5.3 | Bar strength in the SES tab | section meets Table 2; SES tab to fill | - | OPEN | SES |
| T 5.5.4 | Shoulder mounts 180-230 apart | 205 mm | +25 / -25 | PASS |  |
| T 5.5.5 | Shoulder belt +10 / -20 deg | r3b holes Z 673: Percy +8.0 (centre) / -16.9 (tangent); 95M -13.0; tallest -18.1; 5F -1.6 (seat +80) | +1.9 (tallest) | PASS-C | 5F keeps the +80 mm foam seat raise; the tallest driver is 1.9 deg from -20 |
| T 5.6.1 | Anti-sub option 2: at / near the lap anchors, driver sits on the belts | aft tab (806.6, +-267.9), 30 mm from the lap tab | - | PASS | then T 4.5.4 19.5 kN applies (row above) |
| T 5.7.1-5.7.2 | HR 150x150, 40 mm SFI 45.2 / FIA list 17 pad, <= 25 mm from each helmet, contact >= 50 from edges | r3b fore-aft adjustable HR: pad 180 x 200 x 40; PA (face X 1116, centre Z 909): 95M 20.4, tallest 10.5 mm; PB (X 990, Z 819): 5F 19.8 mm; contact 85.6-114.4 mm from the edges | +4.6 min | PASS | index pins; set per driver (seat-buck sheet) |
| T 5.7.3 | HR + mount withstand 890 N rearward anywhere | r3b rails 25.4x1.245 4130 on the MH legs at Z 870: worst 132 MPa (PA, low, pad corner); M6 8.8 index pins 20 MPa | U 0.43 (305) / 0.73 (180) | PASS | clear of firewall 26.5 mm, belts 35 mm, MH 44 mm |
| T 5.8.1 | 12 mm padding where the helmet can touch | inspection / purchase | - | OPEN |  |
| T 5.9.1-5.9.2 | Shield moving steering parts between the FH and 100 mm behind the pedals | column + U-joint U1 (x -41.8) lie in that zone; rack / rockers ahead of it | - | OPEN | add a removable column / U-joint cover |
| T 6.1.2 | Two hydraulic circuits | dual Tilton 78 MCs 0.70 / 15/16 in | - | PASS |  |
| T 6.1.10 | Pedal + mount 2 kN; mounted to primary structure | pedal box concept | - | OPEN | pedal box concept |
| T 7.3.1 | Sump above the MH low point -> lowest triangulated member line | DLa-DLb triangulated by DLa-DHb (r6.3e): line z 59.9 at the box rear; engine box z 78.0 | +10.3 (box proxy) | PASS-C | check with the real sump surface |
| T 7.3.2-7.3.3 | Chain scatter shield 2 mm steel / 3 mm 6061-T6, 3 x chain width, M6 8.8 | native recipe MR003_DT_chain_guard_r1 exists; not checked here | - | OPEN |  |
| T 10.1.5 | Chassis fasteners not below the envelope | lowest pickup bolt 4.7 mm above (pickups unchanged since r6.2) | +4.7 | PASS-C | marginal |
| T 13.2 | Jacking points / push bar | not in the data | - | OPEN |  |

Rows not repeated from audit r2 (they did not change and stay as in `MR003_frame_r6p2_independent_audit_r1.md`): DFMA node table, open quadrilateral bays of the rear subframe (non-primary), carrier-plate rule reading.

## 3. Load-sized members

`MR003_frame_r6p3e_member_table_r3.csv`: every member with size, FS Table 2 class and margins, length, U static (305 basis, /1.5 recurring, /1.15 rare, gusset credit at hot ends), **U on the 180 MPa welded basis alongside**, U buckling (SF 2, K 0.8), hot ends. Governing case: the envelope of the 14 r6.3e cases (lap-sim peak lateral / braking / traction, combined, 3 g bumps, 3 g + 2 g curb strikes per corner); the per-member governing case is not stored in `r6p3e_final.mat`.
- Worst: F1-FL1 0.959 / 0.943 (L/R), PL-PX 0.86, PL-F1 0.75. Buckling max 0.239. **0 FAIL on the 305 basis; 21 members > 1.0 if 180 MPa is applied to whole members** (weld basis open).
- Torsional stiffness 925.3 N·m/deg engine in, 839.6 engine out (target ~800).
- Frame mass 31.93 kg (tubes 29.93, gussets 2.00); with the recommended sleeves 32.77 kg.
- Figures: `MR003_frame_util_sorted_r3.png`, `MR003_frame_util_3d_r3.png`, `MR003_frame_stiffness_r3.png`.

**Harness and head-restraint FE (new, `fe.py`, 3-D Euler-Bernoulli frame, E 200 / G 80 GPa) [C].** Global model, bulkhead fixed (frontal-crash path): lap 19.5 kN at FL1 gives 2.5 GPa (U 8.2), shoulder 13 kN x 2 gives 1.4 GPa in the bar / MH legs. Both are dominated by the support assumption (the seat and pelvis react the vertical belt components locally), so the rule check uses the local, test-fixture-like criterion above. The shoulder bar passes it (18.3 kN collapse vs 13 kN); the lap anchorage does not without the sleeve. Head restraint 890 N at the pad edge: 141 MPa, U 0.46 (305) / 0.78 (180): PASS.

## 4. SES / structural equivalency (FS 2027)

FS T 3.7.1 requires an **SES and an SE3D model** for every team; the SES template comes from the competition website (T 3.7.2), not the FSAE spreadsheet in the Project, so that file was not filled. A 5.7 SESA (engineer approval form) applies to monocoques only. Evidence ready for the FS SES:
| SES item | Evidence in this pack | Status |
|---|---|---|
| Primary members vs Table 2 (A, I, wall) | member table CSV (49 PASS) | ready; as-delivered wall OPEN |
| Material properties (T 3.2.4) / certificates (T 3.2.2) | 305 / 365 / 180 / 300 used; certificates missing | OPEN |
| Holes in primary members (T 3.2.3) | none designed except inspection holes | to list |
| Shoulder harness bar + tabs (T 5.5.3, T 4.5.3) | 30 x 2 bar; tab calcs (systems r3); local collapse 18.3 kN | ready |
| Lap / anti-sub tabs and tube (T 5.3.3, T 4.5.4) | 19.5 kN case; sleeve fix | after the sleeve |
| Head restraint 890 N (T 5.7.3) | FE 141 MPa | ready |
| Bolted MH-brace joints (T 3.16) | double-lug M10 10.9, 0.97 at 30 kN | ready |
| Front bulkhead / AIP / IA (T 3.17) | 399.95 x 350.00; standard IA + 1.5 mm welded AIP | part OPEN |
| SE3D (T 3.7.3) | SolidWorks frame r6.3e + intake + fuel tank + filler neck | being built |

## 5. Percy and driver ergonomics

Sources [S]: ANSUR II 2012 summary statistics (Gordon et al., NATICK/TR-15/007, DTIC ADA611869): 95th male / 5th female stature 1870 / 1525, sitting height 977 / 803, acromial height sitting 653 / 515, cervicale height sitting 728 / 578, eye height sitting 860 / 698, buttock-knee 669 / 541, knee height sitting 602 / 469, foot 293 / 226, biacromial 447 / 335, hip breadth sitting 431 / 348, shoulder-elbow 394 / 307, forearm-to-grip 379 / 290 mm. Thigh and shank links 0.245 / 0.246 x stature (Winter). [A]: H-point = Percy hip centre for the 95th male, 100 mm above the seat; helmet shell +35 mm; feet on the pedals at |Y| 100; tallest team driver 1930 mm (6 ft 4 in, from audit r1) scaled from the 95th male.

**Pose B reproduces exactly with these links** (95th male: knee 107.2, ankle 118.9, trunk-thigh 80.3 deg), so the lead's 21 Nov pose is consistent with ANSUR II.

| check | 95th male (1870) | tallest team driver (1930 [A]) | 5th female (1525) |
|---|---|---|---|
| knee / ankle / trunk-thigh (deg) | knee 107, ankle 119, trunk_thigh 80 | knee 101, ankle 119, trunk_thigh 77 | knee 101, ankle 119, trunk_thigh 82 |
| seat / pedal setting | Percy seat (reference) | Percy seat (reference) | seat_dx -60, seat_dz 80, pedal_dx 150 |
| elbow at wheel r1b X 240 (deg) | 163.2 | 153.6 | cannot reach |
| elbow at X 300 (deg) | 131.9 | 128.4 | 149.2 |
| knee to rim, r1b (mm) | 93.0 | 99.8 | 107.5 |
| T 4.3.1 helmet to FH-MH line (mm, >= 50) | 88.9 | 68.7 | 94.7 |
| T 4.3.1 helmet to MH-brace line (mm, >= 50) | 258.5 | 238.9 | 403.3 |
| T 5.5.5 shoulder belt (deg, +10/-20) | -11.8 | -16.9 | -0.7 |
| T 5.4.4 lap angle, hip centre (deg, 45-65) | 51.9 | 52.8 | 49.9 |
| lap angle, belt-segment reading (deg) | 39.3 | 40.3 | 42.4 |
| helmet to HR pad (mm, <= 25) | 67.7 | 57.9 | 193.2 |
| HR spacer needed (mm) | 42.7 | 32.9 | 168.2 |
| helmet contact height z (mm) | 894.6 | 923.4 | 817.6 |
| eye-line angle down over the FH top (deg) | 11.9 | 13.4 | 8.9 |
| feet / shins to rack housing (mm) | 28.4 | 26.5 | 6.1 |
| T 4.2.3 legs below the side silhouette (mm) | 282.3 | 282.7 | 340.1 |


**Findings**
1. (r3b: wheel X 290 adopted, 30 mm hub spacer for small drivers, see section 0.) **Steering wheel too far forward for reach.** At r1b (centre X 240) the 95th male's elbows are at 163 deg (almost straight) and the 5th female cannot reach (38 mm short). Recommended **wheel centre X 290** (+50 mm): 95th male 136 deg with 43 mm knee-to-rim; 1930 mm driver 132 deg / 51 mm; 5th female 157 deg with seat insert, and a 25 mm QR spacer [A] gets her below 150. Still T 2.8.6 (81 mm behind the FH, <= 250) and T 2.8.8 (10.6 mm). The cost is knee room for egress (T 4.11.1): 93 -> 43 mm. Seat-buck test before fixing it.
2. **Small drivers need a seat insert and pedals at the rear stop:** 5th female with the foam seat 60 mm forward and **80 mm higher**, pedals +150 mm (the full adjuster). Without the 80 mm raise her shoulder belt is +11.7 deg (FAIL) and her lap angle 24-37 deg (FAIL).
3. (r3b: solved by the adjustable head restraint, section 0.) **Head restraint**: one fixed pad cannot meet T 5.7.2 for all drivers. Use removable spacers (95th male 43 mm, 1930 mm 33 mm) and a 5th-female extension, or an HR plate that slides fore-aft on two clamps on the HR tube.
4. **Feet vs rack**: 28 mm (95th male) and 6 mm (5th female with pedals at the rear stop) to the rack housing, before clamps. The top-hung clamp fix from the cockpit study stands; it needs the measured rack.
5. **Pedal box stays CONCEPT** (placeholder). The team's pedals at ankle 90 deg put the 95th male's forefoot into the rack clamps; pose B (ankle 119) plus adjustable pedals (~150 mm) is the fix carried here.
6. **Visibility**: the 95th male's eye line passes 11.9 deg down over the FH top; nothing primary sits beside the head above the USIS. The cockpit surround (bodywork, concept) must stay below the eye line.

## 6. Files (`C:\MR003_CAD\compliance_r3\` and `/mnt/user-data/outputs/MR003_compliance_r3/`)
- `MR003_rules_audit_r3.md` (this) and `.csv`; `MR003_frame_r6p3e_member_table_r3.csv`.
- CAD (car frame + `_rh`): `MR003_driver_95M_poseB_r3`, `MR003_driver_TALL_poseB_r3`, `MR003_driver_5F_poseB_r3` (5F arms to the X 300 wheel), `MR003_harness_6pt_95M_r3` (shoulder 75 mm, lap and anti-sub 50 mm, 3 mm thick), `MR003_head_restraint_r3` (superseded by the r3b adjustable restraint), `MR003_lap_anchor_sleeve_FL1_r3` (proposal).
- Figures: `MR003_cockpit_side_drivers_r3.png`, `MR003_driver95M_harness_views_r3.png`, frame figures above.
- Data: `MR003_ergonomics_checks_r3.json`, `MR003_harness_angles_r3.json`, `MR003_driver_*_points_r3.json`.
- r3b: `MR003_harness_shoulder_tabs_r3b`, `MR003_head_restraint_adjustable_r3b_PA` / `_PB`, `MR003_steering_hub_spacer_30mm_r1`, `MR003_harness_6pt_95M_r3b`, drivers `*_r3b`, check JSONs `*_r3b_checks.json`, `MR003_wheel_spacer_r1_checks.json`.
- Scripts: `MR003_compliance_r3_scripts.zip` (`frame.py`, `fe.py`, `harness.py`, `lapfix*.py`, `checks.py`, `members.py`, `ergo*.py`, `harness_cad.py`, `final_ergo.py`, `wheel_trade.py`, `sleeve.py`, `audit_rows.py`).

## 7. What still needs a physical check or an official ruling
Measured tube walls and mill certificates; bend section samples; IA / AIP parts; inspection holes; bulkhead as built; seat (foam) shape, belt slots and grommets; harness purchase (SFI / FIA labels); HR pad material (SFI 45.2 / FIA list 17); roll-bar padding; egress test with the wheel connected; each team driver in the seat buck (helmet lines, HR gap, belt angles); NARRco rack and pedal box measurements; rules questions listed in section 1.
