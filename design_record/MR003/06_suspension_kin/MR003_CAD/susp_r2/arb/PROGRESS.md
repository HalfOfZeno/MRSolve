# MR003A_SUS_008_ARB — progress log
- 22 Nov 12:10 resumed. Found prior partial work in cloud /home/claude/susp/arb (kinematics arbkin.json, concept arb.py, clearance sweep arbclr.py, layout searches, arbstress.py). No laptop arb/ folder existed; created.
- Prior state: rear layout candidate OK (min 9.1 mm bar-damper, rising rate); front candidate fails (0.3 mm to bodywork, slightly falling rate). Continuing with front layout search incl. bodywork + 5F feet, then sizing/stress/rockers/CAD.
- 12:35 Audit of prior work: rear pivot used in prior arb.py was off-axis by ~3.5 mm (not RBCP) -> rear prior results void; front prior link misalignment at the arm 32-46 deg (rod end limit 23 deg) -> void. Rebuilt core (cloud /home/claude/susp/arb/v2): kin2.json reproduces MR 0.888 F05C / 1.016 RR5 at ride (check vs setup sheet OK). New obstacle set: frame r6.3e tubes from skeleton, tabs r6.3f, wishbones release, bodywork Config A, feet 5F/95M/tall, pedals, brake lines, steering r1d, FW mount; rear engine, plenum r1, IE H2a capsules, drivetrain, diff + carrier, carrier plates, RW swan neck; moving rocker/damper/pushrod per pose.
- 12:40 DE layout search running (both axles, 4 sign combos each): maximise swept clearance subject to transmission >= 45 deg, rod-end misalignment <= 18 deg (HXAM-4T 23 deg [S Pegasus 3064-4]), no falling rate (roll and bump).
- Kinematic roll centres (contact-patch velocity method) F 46.8 / R 51.8 mm [C].
- Mass basis: brief gives d2 315.71 kg / CG 320.3; MRSolve MR003_d2_car.mat holds 320.76 kg / CG 306.7 / front 38.55 %. Using the brief (larger sprung roll moment = conservative); flagged.
- 13:45 Rod-end model refined: pins at each link end set at ride to the projection of the rotation axis (rocker axis / bar axis) onto the plane normal to the link, so static misalignment is zero and only the swing component counts (misalignment = |axis . link| x swing). Limit 18 deg vs HXAM-4T 23 deg. This opens the link-direction space (the strict pin-parallel model left essentially no rear solution: best 0.02 mm).
- Lateral g of the FE ggv max-lateral case from pickup Fy sum / (m_s g) = 1.84 g (above the brief's 1.5 g); stress will be reported at both.
- DE layout searches relaunched (both axles, 4 combos each, ~30 min).

## PAUSED 22 Nov ~14:30 (coordinator: lead near usage limits)
**Done**
- Core model rebuilt (cloud /home/claude/susp/arb/v2; copy in MR003A_SUS_008_ARB_pause_scripts.zip here and in /mnt/user-data/outputs/MR003_susp_r2/arb/):
  - kin2.json: rocker angle, lower-wishbone angle and pushrod point vs wheel dz for F05C (with steering r1d TRO) and RR5. Reproduces MR 0.888 / 1.016 [C, matches the setup sheet].
  - obst2.pkl (cloud only, 31 MB; rebuild with obst2.py): r6.3e tubes, tabs r6.3f, wishbones, bodywork, feet 5F/95M/tall, pedals, brake lines, steering r1d, FW mount, engine, plenum, IE H2a capsules, drivetrain, diff + carrier, carrier plates, RW swan neck. The rocker, damper and pushrod are swept per pose.
  - arbcore.py: geometry, closed-form arm angle, rates_fast (Gt, roll tangent-rate ratio, ARB motion ratio through travel, transmission, rod-end misalignment) and sweep_fast (clearance).
  - arbsize.py (bar + blade series stiffness, compliance form for skewed blades), size_final.py (rate/stress tables), rockerloads.py (bearing split with and without the ARB link per FE case), arbcad.py (CAD: bar, hubs, blades, tip clevis, HXAM-4T links, pillow blocks, rocker lug). Untested end to end.
- Sourced/computed inputs:
  - HXAM-4T drop-link rod ends: 1/4 in bore, 23 deg, 10,789 lb static [S Pegasus 3064-4]. Minimum adjustable link c-c 105 mm [C].
  - Kinematic roll centres F 46.8 / R 51.8 mm [C]. Sprung arm h' 284.5 mm.
  - Roll moment at 1.5 g: 1085 N m [C].
  - FE ggv max-lateral case is 1.84 g (pickup Fy sum / m_s g) [C].
  - 4130 per MMPDS (Fty 517, G 75.8 GPa).
- Trial sizing (Gt ~ 6-7, before the final layout): the 0.5x-1.5x range is reachable with 3/4-1 in 4130 tube and 16-20 x 3 mm blades. At the soft setting the blade stress is high (~370 MPa at 1.5 g), so the blades need spring steel or Q&T 4130.

**Best candidates so far: NONE ACCEPTABLE**
- Rear, best DE (strict pin-parallel rod-end model): 0.02 mm min clearance (lug to tabs). Rejected.
- Front, best: < 1.5 mm, to frame / bodywork / tabs. Rejected.
- Prior agent's layouts are void: the rear used the wrong pivot, and the front had 32-46 deg arm misalignment.
- The obstacle slab plots (results/slab_F.png, slab_R.png) show open space:
  - Front: |y| ~ 160, X -330..-150, Z 380..500 (upper nose, inboard of the rockers, above the dampers). Suggests an inboard pickup, a forward-up link and the bar above.
  - Rear: X 1800..1900, Z 150..390 behind the dampers, below the H2a muffler (bottom Z ~403).

**Resume point**
- cd /home/claude/susp/arb/v2 (rebuild obst2.pkl with `python3 obst2.py` first, if the cloud was reset).
- Then `./runDE.sh F 40 1,1 1,-1 -1,1 -1,-1` and `./runDE.sh R 40 1,1 1,-1 -1,1 -1,-1`.
  - Args: axle, DE iterations, (lu,fa) combos.
  - Uses search2.py: v1 geometry (psi, dlt, eps, rp, sx, Ll 105-240, eta, La) with the relaxed ride-aligned rod-end pin model.
  - About 8-10 min per combo with 2 in parallel. The runs were killed at about 13 min into the first combo, so nothing was lost but time.
- Then size_final.py, rockerloads.analyse/summary, arbcad.py STEPs (+ _rh), new front rocker r2 / rear rocker r3 with a double-shear lug, the md and PNGs.

**Open issues**
1. Packaging is very tight on both axles. If DE still finds < 5 mm, the options are:
   - seed DE in the open regions above;
   - relax bodywork (a local blister);
   - consider a rear bar behind the dampers with a rear-up link;
   - (main's call) move the damper or rocker hardpoints. Not done: no hardpoints moved.
2. Mass basis: the brief says 315.71 kg / CG 320.3, but MR003_d2_car.mat says 320.76 / 306.7 / front 38.55 %. Using the brief.
3. The clearance target of 5 mm is [A] (by analogy to T 2.6.4); there is no FS rule for ARB parts. T 5.9.1 shield is not needed if the front bar stays forward of pedals + 100 mm.
4. Blade-tip design: a rotating tip clevis on a stub, so the rod-end pin stays on the bar-axis plane at any blade angle [A].
5. Tube end-fitting / hub torque path: welded hub or splined plug; to check in fatigue at 1.84 g reversed.
6. The lap-sim ARB box must be widened in the d3 re-score (rear optimum pinned at the 500 bound).

## ISSUED r01a (22 Nov, timeboxed 60 min)
- Seeded "bar-first" DE (search3.py) in the open regions.
  - Obstacle set updated: frame r6.3g6, FW mount F1 r3, IA/AIP B, swan neck S1 r2k, exhaust H2a.
- **Rear meets 5 mm** (min 5.96, link to rocker). The rear blade still fails fatigue/static (see the NOTE), hence the r01a suffix.
- **Front PROVISIONAL:** min 0.14 mm (link to rocker/pushrod). Seven pairs are below 5 mm; each has a listed fix in MR003-SUS-ARB-NOTE-r01a.md §4.
- Rates:
  - Front 128-405 N m/deg (0.49-1.54x).
  - Rear 226-1097 (0.45-2.19x; >= 750 at 75 deg).
- **Open:** blade stress (recommend a multi-hole lever arm, r01b), front re-solve, tabs still r6.3f.
- Resume: `/home/claude/susp/arb/v2`, `python3 search3.py <F|R> <seed> <iters>`, then `issue.py sel_F.json sel_R.json`, `cad_issue.py ...`, `post.py ...`.
