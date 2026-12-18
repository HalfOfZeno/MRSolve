# MR003 seat-buck check sheet r1 (22 Nov 2026), one sheet per driver

Driver: ________  Stature ____ mm  Sitting height ____ mm  Helmet model ____  Date ____  Seat insert / HR position / pedal stop / hub spacer: ____ / PA PB / ____ / 0 30
Car axes: X rearward, Y left, Z up, mm, origin front-axle centre on the ground. Buck at design ride height, driver strapped in tight (T 5.2.3), helmet on, hands at 9 and 3.

**Calibrate this first: head posture.** The model puts the helmet centre 80 mm ahead of C7 with the head upright [A]. That assumption alone drives the head-restraint gaps and the helmet-to-hoop-line margins. Measure the X of the helmet's rearmost point and the Z of its contact point, and enter them in `ergo.py` (`HEAD` offset). Re-run `update_r3b.py`: it re-sets PA / PB and re-checks T 4.3.1 and T 5.7.2.

| # | Measure (how) | Rule limit | Model: 95th M / 1930 mm / 5th F | Feeds back into |
|---|---|---|---|---|
| 1 | Helmet rear to HR pad face, mm (feeler block at the contact point) | <= 25 (T 5.7.2) | 20.4 / 10.5 at PA; 19.8 at PB | HR index position (PA / PB / middle hole); helmet offset in `ergo.py` |
| 2 | Helmet contact point to nearest pad edge, mm | >= 50 (T 5.7.2) | 85.6 / 85.6 (PA high); 98.6 (PB low) | carriage high / low hole row |
| 3 | Helmet to the straight line FH top -> MH top, mm (string line on the tube tops, square to it) | >= 50 (T 4.3.1) | 88.9 / 68.7 / 94.7; Percy 65.2 | seat height insert; frame stations (last resort) |
| 4 | Helmet to the line MH top -> brace lower end, mm | >= 50 (T 4.3.1) | 258 / 239 / 403 | as 3 |
| 5 | Shoulder-belt angle from the shoulder rearward to the tab (digital inclinometer on the strap) | +10 / -20 deg (T 5.5.5) | -13.0 / -18.1 / -1.6; Percy +8.0 | seat height insert; tab Z (now 673) |
| 6 | Lap-belt angle in side view (inclinometer on the strap; also record the H-point to anchor line) | 45-65 deg upright (T 5.4.4) | 51.9 / 52.8 / 49.9 (hip-centre convention) | lap on the forward tab; seat insert fore-aft; ruling on the convention |
| 7 | Anti-sub routing: driver sits on the belts, belts rise around the groin to the buckle; anchor-to-lap-anchor distance | option 2 of T 5.6.1; < 100 mm -> 19.5 kN | aft tab, 30 mm from the lap tab | FL1 sleeve (T 4.5.4) |
| 8 | Seat-back angle (inclinometer along the shoulder blades - hip line) | <= 30 deg upright (T 5.1.3); build <= 29 | 29.0 | foam seat shape |
| 9 | Seat lowest point to the upper face of the lower SIS tube, mm | >= 0 (T 4.6.1) | 12.8 (Percy seat) | foam seat underside |
| 10 | Reach: elbow angle at 9 and 3 o'clock (goniometer, shoulders on the seat back) | comfort target ~130 deg [A] | 135.6 / 131.7 / 138.6 (5th F with 30 mm spacer) | hub spacer 0 / 30; wheel X (now 290) |
| 11 | Knee (top of kneecap) to wheel rim, mm, at full steering lock both ways | > 0, keep >= 25 [A] for egress | 43 / 51 / 30 | wheel X; spacer use |
| 12 | Heel point X, Z and ball of foot on the pedal at rest; knee and ankle angles | pose B: knee ~107, ankle ~119 deg | 107 / 101 / 101 knee; 119 ankle | pedal-box concept: heel cup, adjuster stop (5th F at +150) |
| 13 | Hip (H-point) to rearmost pedal face at the frontmost pedal setting, mm | Percy >= 915 (T 4.3.4) | 921.35 (Percy) | pedal adjuster range |
| 14 | Toe / shin to rack housing and clamps, mm (pedals fully pressed) | > 0 (packaging) | 28 / 27 / 6 to the housing | top-hung rack clamps; measured rack solid |
| 15 | Feet and legs inside the primary structure in side and front view (plumb line) | T 4.2.3 | 282 mm below the silhouette; front 23 mm | pedal Y spacing |
| 16 | Visibility: eye height, forward view over the FH top, head turn to 100 deg each side | T 4.10.1 | eye line 11.9 deg down over the FH top (95th M) | cockpit surround height (bodywork) |
| 17 | Hands and elbows stay inside the SIS outer planes on every control | T 4.9.1 | hands at |Y| <= 110 | control positions |
| 18 | Egress: fully seated, hands on the connected wheel, full gear, to both feet on the ground; 3 runs, each lock position | < 5 s (T 4.11.1) | not modelled | wheel X, spacer (remove for big drivers), HR position |

Enter the results in `MR003_seat_buck_results_<driver>.csv` (columns: item, value, limit, pass). Any item outside its limit changes the CAD in the column "Feeds back into", then re-run `final_ergo.py` / `update_r3b.py` and re-issue the compliance pack.
