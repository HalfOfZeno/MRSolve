function h11_report()
%H11_REPORT Deliverables of the F04G / R05B actuation re-solve (19 Nov 2026) -> runs/_dev/cadpack/actuation:
% actuation_F04G_R05B.md, hp_F04G_R05B.mat, actuation_points_F04G_R05B.csv, the job / code files and the logs.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; H11 = fullfile(root, 'runs', '_dev', 'hosts11'); OUT = fullfile(root, 'runs', '_dev', 'cadpack', 'actuation');
Z = load(fullfile(H11, 'verify.mat')); VV = Z.VV; res = struct('front', Z.resF, 'rear', Z.resR); Pb = load(fullfile(H11, 'probe_damper_host_span.mat'));
T = strings(0, 1);
    function w(varargin), T(end + 1, 1) = string(sprintf(varargin{:})); end
p3 = @(p) sprintf('%.1f, %.1f, %.1f', p); ax = {'front', 'rear'}; old = {'F04F', 'R05A'}; new = {'F04G', 'R05B'};
skel = {{'FPRO', 'FBCP', 'FBCPR', 'FBCDA', 'FDCP'}, {'RPRO', 'RBCP', 'RBCPR', 'RBCDA', 'RDCP'}};
lk = struct(); for a = 1:2, lk.(ax{a}).old = h11_links(VV.(ax{a}).cornerOld, VV.(ax{a}).rp); lk.(ax{a}).new = h11_links(VV.(ax{a}).cornerNew, VV.(ax{a}).rp); end
Vf = VV.front.new; Vr = VV.rear.new;
w('# MR003 actuation re-solve on frame r6.1: F04G (front) and R05B (rear), 19 Nov 2026'); w('');
w('Scope: pushrod point on the arm, rocker pivot axis, rocker arm points and damper eye of both axles, re-solved against the real r6.1 tubes. Wishbone, toe-link, tie-rod and rack pickups are untouched (largest move of a held point: %.1g mm front, %.1g mm rear). Left side shown; the right side is the mirror image (`actuation_points_F04G_R05B.csv` has both).', VV.front.heldPointsMoved, VV.rear.heldPointsMoved); w('');
w('## 1. Result'); w('');
w('| | front F04G | rear R05B |'); w('|---|---|---|');
w('| run | `%s` | `%s` |', res.front.runId, res.rear.runId);
w('| actuation rows | %s (%d rows, worst %.1g: %s) | %s (%d rows, worst %.1g: %s) |', fz(Vf.feasible), Vf.nRows, Vf.gMax, Vf.worstRow, fz(Vr.feasible), Vr.nRows, Vr.gMax, Vr.worstRow);
w('| old solve on the same rows | %s: %d rows violated, worst %.1f mm (%s) | %s: %d rows violated, worst %.1f mm (%s) |', old{1}, VV.front.old.nViolated, VV.front.old.gMax, VV.front.old.worstRow, old{2}, VV.rear.old.nViolated, VV.rear.old.gMax, VV.rear.old.worstRow);
w('| corner rows (held pickups) | worst %.1g | worst %.1g |', VV.front.cornerGMax, VV.rear.cornerGMax);
w('| rocker pivot moved | %.1f mm | %.1f mm |', norm(Vf.points.pivot - VV.front.old.points.pivot), norm(Vr.points.pivot - VV.rear.old.points.pivot));
w('| damper eye moved | %.1f mm | %.1f mm |', norm(Vf.points.damperEye - VV.front.old.points.damperEye), norm(Vr.points.damperEye - VV.rear.old.points.damperEye));
w('| motion ratio (old -> new) | %.3f -> %.3f | %.3f -> %.3f |', VV.front.old.d.motionRatio, Vf.d.motionRatio, VV.rear.old.d.motionRatio, Vr.d.motionRatio);
w('| pivot load ratio (old -> new) | %.2f -> %.2f | %.2f -> %.2f |', VV.front.old.d.pivotLoadRatio, Vf.d.pivotLoadRatio, VV.rear.old.d.pivotLoadRatio, Vr.d.pivotLoadRatio);
w('| direct lap-sim score of the run | %s | %s |', scoreLine(res.front), scoreLine(res.rear)); w('');
w('Both axles are feasible on every existing row and on the new real-frame rows. The front run scores the car with F04G + R05A, the rear run the car with F04G + R05B (the final car). Section 5 lists what is tight and what the solver does not check.'); w('');
w('Both runs end `gateFailed`. None of the gate lines comes from the actuation: (i) the three Step 6 re-check lines (heel 0.61, exhaust envelope rev B 15.02 / 14.86 vs 15) are the same lines as in every run since R05A; (ii) the front run reports the rear corner infeasible because R05A is evaluated on the new rear rows (12 rows, 27.5 mm: the tab conflicts); (iii) the rear run reports the front corner +10 mm because the job carries one upright-radius floor for both axles (70, the rear value; the front was solved at its own 60), as in the R06A log. With each axle on its own settings the corner rows are at %.1g / %.1g.', VV.front.cornerGMax, VV.rear.cornerGMax); w('');
w('## 2. What was changed in the solver'); w('');
w('**Why the earlier solves missed it.** `evaluateActuationR` took its tubes from `hostNodeModel` (frame r3 node rules, tube-family radii), exempted every tube within r + 30 mm of the pivot or the eye as a "host", and `hostWindowG` only looked at the best tube of the host node. Nothing stopped a pivot from sitting inside another tube of the same node.'); w('');
w('**The "runs without host-tab rows" warning.** It is printed by `cornerConstraints` whenever `cc.hostTubes.front` is empty. `cc.hostTubes.<axle>` (N x 7 `[a b r]`) is the only input that sets `actuationKeepOut<Front|Rear>.frameTubes` and `.hostTab` (= `cc.tab`, default [17.1 23]); `rankedParams` copies every field of `car.chassis.actuationKeepOut<Front|Rear>` into `rp`, and the host-tab block of `evaluateActuationR` runs when `rp.hostTab` and a tube list are both present. In the MR003 jobs it would not have helped: with `rp.hostModel` set the tube list is overwritten by the model tubes (`ft = hT(:, [1:6 8])`), so the host-tab rows would have been evaluated on the r3 model, not on the tubes passed in. `cc.actuationExtra.<axle>.<field>` takes the same route (`cornerConstraints` copies each field into `actuationKeepOut<Axle>`, `rankedParams` into `rp`), for the corner rows and the actuation rows alike. The new data travels that way as `cc.actuationExtra.<axle>.realFrame`. `hostTubes` is still not set, so the warning still prints; the old host-tab block stays off because rows (a), (b) and `hostWindowG` on the real tubes replace it.'); w('');
w('**Real frame (`mr003RealFrame.m`).** Every tube element of `r6p1_final.mat` (`bfeBuild`, classes other than plate / engine) near the axle, both sides, plus the mirror image of each tube that has no mirror twin (PB-DLa / DLb-PB_, PM-DHa / DHb-PM_, DLa-DLb, DHa-DHb, the engine mounts), because the left corner is solved and mirrored. Front %d tubes, rear %d tubes and %d intake / exhaust capsules (rev G, both sides). Host nodes as in the reference jobs: front rocker PU, front damper BX (bracket up to 40 mm); rear rocker PM, rear damper CU / CT / PB (PH and PB0 of the r3 model do not exist in r6.1). A tube can host only if it exists on both sides.', size(VV.front.rp.realFrame.T, 1), size(VV.rear.rp.realFrame.T, 1), numel(VV.rear.rp.realFrame.ie)); w('');
w('**Rows (`runs/_dev/hosts11/evaluateActuationR.m`, formulas in the code comments).** All existing rows are kept; with the real frame present the existing host rows (`hostWindowG` rule B, eye rule, clevis spacing, mirror damper, motion-ratio band, rod-end misalignment) and the old tube row are evaluated on the real tubes and radii. New:'); w('');
w('- (a) rocker axle (ear to ear + 12 mm each end) to EVERY tube axis >= tube radius + 17.1, one row per tube. The upper side of the window is the existing rule B on the real tubes: pivot mid-point 17.1 to 23 mm from the surface of one tube of the host node, bracket foot within one OD of the node.');
w('- (b) damper eye centre to every tube axis >= radius + 17.1; upper side = the existing eye rule (23 mm; 40 mm at BX; host tube behind the eye).');
w('- (c) rocker body (r 20), damper body (r 25, 15 to 85 %% of its length) and pushrod (r 8) clear every non-host tube surface by 15 + 2 mm at droop, ride and bump. Host = only the one tube the bracket stands on.');
w('- (d) the same parts clear the intake capsules by 15 + 2 and the exhaust capsules by 15 + 2 + 25 mm.');
w('- (e) every wishbone / toe-link pickup bolt centre >= 28 mm from the rocker axle between the ears (the existing clevis-spacing row measures to the two ear points only).'); w('');
w('Three choices that are mine and can be changed:'); w('');
w('1. Rocker body in (c) starts 20 mm from the pivot axis. Closer in, the body is the hub on the axle and row (a) applies. A bracket that must be within 23 mm of its host and one OD of the node can never keep 20 + 17 mm to the other tubes of that node at the pivot itself, so the literal rule has no solution at any node.');
w('2. Against its OWN host tube each part keeps the existing rule unchanged: rocker arm points (r 8) and damper body (r 25 over 25 to 75 %%) 5 mm clear. A stricter host rule was tried first (rocker body r 20 and damper 15 to 85 %% at 5 mm): the front was feasible, the rear was not (see 5.2).');
w('3. Row (e) was added after the first R05B result (run `20261119T083730_964ef8`, feasible on (a) to (d)) put the RURAI bolt centre 26.0 mm from the rocker axle between the ears. R05B was solved again with (e); F04G already had %.1f mm and both of its targets met exactly, so it was not re-run.', lk.front.new.axleToPickup); w('');
w('**Solver settings.** As `solve_F04F_job.m` / `R06A_solve_job.m`: the reference job text is executed for the constraint set (layout L04B `20261116T223158_9ca398`), `nStarts` 12, default swarm / polish budget and tolerances, `rankedStages` actuation, seed `car`, `ranking_v2c`, no pivot-load-ratio cap. Start points: `feasSeed` (min of the worst row, SQP) from F04F (34 s) and from R05A (96 s), both feasible; nothing else seeded.'); w('');
for a = 1:2
    Vn = VV.(ax{a}).new; Vo = VV.(ax{a}).old; r = res.(ax{a}); Pn = Vn.points; Po = Vo.points; dn = Vn.d; do = Vo.d; ln = lk.(ax{a}).new; lo = lk.(ax{a}).old;
    w('## %d. %s: %s', a + 2, [upper(ax{a}(1)) ax{a}(2:end)], new{a}); w('');
    w('Run `%s` (%.0f s). Solver: feasible %d, worst row %.1g. Stage 1 motion ratio %.4f (target %.4f), stage 2 progression %.4f (target %.2f). Independent check: %d rows, %d violated, worst %.1g (%s).', r.runId, r.time_s, r.solve.feasible, r.solve.gMax, ...
        r.solve.actuationStages(1).value, r.solve.actuationStages(1).target, r.solve.actuationStages(2).value, r.solve.actuationStages(2).target, Vn.nRows, Vn.nViolated, Vn.gMax, Vn.worstRow); w('');
    w('Score line of the run: `%s`', ['direct fsScoreCar: ' scoreLine(r)]); w('');
    w('### Points (left, mm)'); w(''); w('| point | skeleton | %s | %s | moved |', old{a}, new{a}); w('|---|---|---|---|---|');
    rows = {'pushrod point on the arm', skel{a}{1}, Po.pushrodOuter, Pn.pushrodOuter; 'rocker pivot (bearing mid-point)', skel{a}{2}, Po.pivot, Pn.pivot; 'rocker ear 1', '-', Po.p1, Pn.p1; 'rocker ear 2', '-', Po.p2, Pn.p2; ...
        'rocker pushrod point', skel{a}{3}, Po.rockerPushrod, Pn.rockerPushrod; 'rocker damper point', skel{a}{4}, Po.rockerDamper, Pn.rockerDamper; 'damper eye', skel{a}{5}, Po.damperEye, Pn.damperEye};
    for k = 1:size(rows, 1), w('| %s | %s | %s | %s | %.1f |', rows{k, 1}, rows{k, 2}, p3(rows{k, 3}), p3(rows{k, 4}), norm(rows{k, 4} - rows{k, 3})); end
    w('| pivot axis (unit) | TAB axis | %.4f, %.4f, %.4f | %.4f, %.4f, %.4f | %.1f deg |', Po.axis, Pn.axis, acosd(min(1, abs(Po.axis * Pn.axis.'))));
    w('| bearing half span | - | %.1f | %.1f | |', Po.halfSpan, Pn.halfSpan); w('');
    w('### Kinematics'); w(''); w('| | %s | %s | limit / target |', old{a}, new{a}); w('|---|---|---|---|');
    w('| motion ratio (damper / wheel) | %.3f | %.3f | target %.3f, band 0.9 to 1.3 |', do.motionRatio, dn.motionRatio, r.solve.actuationStages(1).target);
    w('| progression (+25 / -25 mm) | %.3f | %.3f | target 1.05, 1 to 1.15 |', do.progression, dn.progression);
    w('| usable travel (droop / bump) | %.1f (%.1f / %.1f) | %.1f (%.1f / %.1f) | >= 50 (20 / 25) |', do.usableTravel, do.droop, do.bump, dn.usableTravel, dn.droop, dn.bump);
    w('| rocker sweep, deg | %.1f | %.1f | <= 70 |', do.rockerSweep, dn.rockerSweep);
    w('| rocker levers pushrod / damper | %.1f / %.1f | %.1f / %.1f | 30 to 100 |', lev(Po, Po.rockerPushrod), lev(Po, Po.rockerDamper), lev(Pn, Pn.rockerPushrod), lev(Pn, Pn.rockerDamper));
    w('| min transmission angle, deg | %.1f | %.1f | >= 40 |', do.transmissionAngleMin_deg, dn.transmissionAngleMin_deg);
    w('| rod-end misalignment pushrod / damper, deg | %.1f / %.1f | %.1f / %.1f | <= 14 |', do.pushrodOutOfPlane_deg, do.damperOutOfPlane_deg, dn.pushrodOutOfPlane_deg, dn.damperOutOfPlane_deg);
    w('| arm points off the bearing mid-plane | %.1f | %.1f | <= half span |', do.rockerAxialOffset, dn.rockerAxialOffset);
    w('| pivot load ratio, worst pose (ride) | %.2f (%.2f) | %.2f (%.2f) | hosts10 metric, per unit wheel load; no cap set |', do.pivotLoadRatio, do.pivotLoadRatioRide, dn.pivotLoadRatio, dn.pivotLoadRatioRide);
    w('| pushrod / damper force per unit wheel load (ride) | %.2f / %.2f | %.2f / %.2f | |', do.pushrodLoadRatio, do.damperLoadRatio, dn.pushrodLoadRatio, dn.damperLoadRatio);
    w('| tyre clearance of the pushrod | %.1f | %.1f | |', do.tyreClearance, dn.tyreClearance); w('');
    w('### Clearances to the frame (independent check: travel -30 to +30 mm every 1 mm, 41 samples per part, both sides)'); w('');
    w('Surface to surface unless noted; negative = inside the tube. "(mirror image)" = a right-side tube reflected onto the left.'); w('');
    w('| | %s | %s | required |', old{a}, new{a}); w('|---|---|---|---|');
    w('| rocker host tube | %s | %s | |', Vo.hostPivot, Vn.hostPivot);
    w('| pivot mid-point to host surface | %.1f | %.1f | 17.1 to 23 |', Vo.pivotToHost, Vn.pivotToHost);
    w('| axle (ears + 12 mm) to host surface | %.1f | %.1f | >= 17.1 |', Vo.axleToHost, Vn.axleToHost);
    w('| axle to the nearest other tube | %.1f (%s) | %.1f (%s) | >= 17.1 |', Vo.axleToOther, Vo.axleOtherName, Vn.axleToOther, Vn.axleOtherName);
    w('| damper eye host tube | %s | %s | |', Vo.hostDamper, Vn.hostDamper);
    w('| eye to host surface | %.1f | %.1f | 17.1 to %s |', Vo.eyeToHost, Vn.eyeToHost, tern(a == 1, '40 (BX bracket)', '23'));
    w('| eye to the nearest other tube | %.1f (%s) | %.1f (%s) | >= 17.1 |', Vo.eyeToOther, Vo.eyeOtherName, Vn.eyeToOther, Vn.eyeOtherName);
    w('| rocker body r 20 to the nearest non-host tube | %.1f (%s) | %.1f (%s) | >= 17 at droop / ride / bump |', Vo.rockerToOther, Vo.rockerOtherName, Vn.rockerToOther, Vn.rockerOtherName);
    w('| rocker arm points r 8 to the host tube | %.1f | %.1f | >= 5 |', Vo.rockerTipToHost, Vn.rockerTipToHost);
    w('| rocker arm centre lines to the host surface | %.1f | %.1f | no row (see 5) |', Vo.rockerAxisLineToHost, Vn.rockerAxisLineToHost);
    w('| damper body r 25 (15-85 %%) to the nearest non-host tube | %.1f (%s) | %.1f (%s) | >= 17 |', Vo.damperToOther, Vo.damperOtherName, Vn.damperToOther, Vn.damperOtherName);
    w('| damper body r 25 (15-85 %%) to its host tube | %.1f | %.1f | rule: >= 5 over 25-75 %% (see 5) |', Vo.damperToHost, Vn.damperToHost);
    w('| pushrod r 8 to the nearest tube | %.1f (%s) | %.1f (%s) | >= 17 |', Vo.pushrodToTube, Vo.pushrodTubeName, Vn.pushrodToTube, Vn.pushrodTubeName);
    if isfinite(Vn.exhClear)
        w('| parts to the exhaust capsules | %.1f | %.1f | >= 42 (15 + 2 + 25) |', Vo.exhClear, Vn.exhClear); w('| parts to the intake capsules | %.1f | %.1f | >= 17 |', Vo.intClear, Vn.intClear);
        w('| tightest intake / exhaust capsule | %s | %s | |', Vo.ieName, Vn.ieName);
    else
        w('| parts to intake / exhaust capsules | none within reach | none within reach | 17 / 42 |');
    end
    if isfinite(Vn.cloudClear), w('| parts to the engine / diff / sprocket / chain clouds | %.1f (%s) | %.1f (%s) | >= 17 (existing row) |', Vo.cloudClear, Vo.cloudName, Vn.cloudClear, Vn.cloudName); end
    w('| nearest pickup bolt centre to the rocker axle | %.1f (%s) | %.1f (%s) | >= 28 |', lo.axleToPickup, lo.axlePickup, ln.axleToPickup, ln.axlePickup);
    w('| nearest pickup bolt centre to the damper eye | %.1f (%s) | %.1f (%s) | >= 28 on a shared node |', lo.eyeToPickup, lo.eyePickup, ln.eyeToPickup, ln.eyePickup);
    w('| centre lines, no solver row: rocker to nearest link | %.1f (%s) | %.1f (%s) | information |', lo.rocker, lo.rockerLink, ln.rocker, ln.rockerLink);
    w('| centre lines: damper to nearest link | %.1f (%s) | %.1f (%s) | information |', lo.damper, lo.damperLink, ln.damper, ln.damperLink);
    w('| centre lines: pushrod to nearest other link | %.1f (%s) | %.1f (%s) | existing row: >= 10 to the other arm |', lo.pushrod, lo.pushrodLink, ln.pushrod, ln.pushrodLink);
    if a == 2, w('| parts to the diff plate elements of the frame FE (not tubes) | %.1f | %.1f | information |', Vo.plateClear, Vn.plateClear); end
    w('');
end
w('## 5. Remaining conflicts and checks for CAD'); w('');
w('No part is inside a tube any more and every row is met. What is tight:'); w('');
w('1. **Rear rocker next to the RURAI tab.** The rocker stands on the outboard side of the rear post just under PM; the RURAI bolt centre is %.1f mm from the rocker axle (the 28 mm clevis-spacing minimum, active) and the upper rear leg centre line passes %.1f mm from the rocker centre lines. With an MM-5 rod-end head (R 11.1) that leaves about 17 mm for the rocker hub radius including its gap. Check the hub / bearing choice here first.', lk.rear.new.axleToPickup, lk.rear.new.rocker);
w('2. **Rear damper against its host post.** The eye is %.1f mm off the PB-PM post surface (the 23 mm tab maximum) and the damper runs up beside the post. The existing host rule (r 25, 25 to 75 %% of the length, 5 mm) is met exactly; taken over 15 to 85 %% the r 25 envelope is %.1f mm from the post near the eye end. Whether that is real depends on the TTX25 end geometry (which end goes to the chassis, where the spring seat starts): not verified here. With the 5 mm rule extended to 15 to 85 %% the rear has no feasible point near this layout: the search stops %.2f mm short with the tab window (23), the damper lever cap (100), the bearing span (60), the clevis spacing (28) and the PB-DLa clearance all active. What would unblock it: an eye bracket taller than 23 mm on the post (as the 40 mm bracket at BX), or a lever cap above 100 mm. Neither row was relaxed.', Vr.eyeToHost, Vr.damperToHost, Pb.probeHost.gScaled);
w('3. **Rear rocker body to PM-PT.** %.1f mm over the full travel in the dense check against 17 required; the row samples droop, ride and bump and is met there (17.3). A 0.1 mm shortfall between the sampled poses.', Vr.rockerToOther);
w('4. **Front rocker beside its host tube.** The front rocker now stands on BX-PU (the tube the old pivot was inside), axle 17.1 mm off its surface (active). The arm centre lines pass %.1f mm from that surface; an arm plate wider than about 2 x 17 mm there would touch. The host rule only checks the arm points.', Vf.rockerAxisLineToHost);
w('5. **Rear pushrod and toe link.** Centre lines %.1f mm apart at the closest pose (R05A: %.1f). No solver row covers pushrod to toe link.', lk.rear.new.pushrod, lk.rear.old.pushrod);
w('6. **Rear motion ratio %.3f** against the 0.978 target (R05A 0.979): inside the 0.01 stage tolerance, traded for progression 1.05. Pushrod rod-end misalignment %.1f deg of 14.', Vr.d.motionRatio, Vr.d.pushrodOutOfPlane_deg); w('');
w('Follow-on work this creates (not done here):'); w('');
w('- Host tubes changed: front rocker PL-PU -> BX-PU; rear rocker CU-PM -> PB-PM post; rear damper eye CL-PB -> PB-PM post (front damper stays on BX-PU). The tab pack (`cadpack/tabs`), the TAB / POINT rows of the r6.1 skeleton and the frame strength run (pivot loads were applied for F04F + R05A) need re-running with these points. Pivot load ratio: front %.2f -> %.2f, rear %.2f -> %.2f.', VV.front.old.d.pivotLoadRatio, Vf.d.pivotLoadRatio, VV.rear.old.d.pivotLoadRatio, Vr.d.pivotLoadRatio);
w('- Rule B allows one bracket per rocker with the ears free; the rear ears are at X %.0f and X %.0f against a post that spans about X %.0f to %.0f at that height, so the rear ear cannot land on the post directly (tabs.md already asks for a wrapping bracket).', Vr.points.p1(1), Vr.points.p2(1), 1716 - 16, 1716 + 16); w('');
w('Not verified: the TTX25 outline (r 25 over 15 to 85 %% is the suite''s envelope), rocker hub / bearing size, bracket and tab strength, the frame FE with the new load points, anything in CAD. The frame plates (diff plates, links) are not tubes and are only reported. The i/e capsules marked "reserve" (230 mm runner option) were included.'); w('');
w('## 6. Files (this folder)'); w('');
w('- `actuation_F04G_R05B.md` (this file), `hp_F04G_R05B.mat` (`hpFront`, `hpRear` as the corners stage returns them, `points` table, `check`), `actuation_points_F04G_R05B.csv` (both sides).');
w('- Jobs: `F04G_solve_job.m`, `R05B_solve_job.m`, `h11_solve.m`, `h11_setup.m`, `h11_car.m`, `h11_seed.m`, `h11_feasScaled.m`, `h11_check_job.m`, `h11_verify.m`, `h11_links.m`, `h11_report.m`.');
w('- Solver code (active copies stay in `runs/_dev/hosts11`, first on the path): `evaluateActuationR.m` (hosts10 text + the real-frame block), `mr003RealFrame.m`, `h11_patch.m`, `h11_rev3.m`, `rows_*.txt`.');
w('- Logs: `F04G_solve.txt`, `R05B_solve.txt` (final, rows r3), `R05B_r2rows_solve.txt` (first rear run without row (e)), `seed_*.txt` (feasible starts; `seed_R05B.txt` is the abandoned stricter-host attempt), `*_console.log`, `verify.mat`, `probe_damper_host_span.mat`.');
w('- Runs: `runs/%s` (F04G), `runs/%s` (R05B).', res.front.runId, res.rear.runId);
fid = fopen(fullfile(OUT, 'actuation_F04G_R05B.md'), 'w'); fprintf(fid, '%s\n', T); fclose(fid);
% hardpoints + table
hpFront = res.front.hp; hpRear = res.rear.hp; nmP = {}; oldP = zeros(0, 3); newP = zeros(0, 3);
f5 = {'pushrodOuter', 'pivot', 'rockerPushrod', 'rockerDamper', 'damperEye'};
for a = 1:2, for k = 1:5, nmP{end + 1, 1} = skel{a}{k}; oldP(end + 1, :) = VV.(ax{a}).old.points.(f5{k}); newP(end + 1, :) = VV.(ax{a}).new.points.(f5{k}); end, end %#ok<AGROW>
points = table(nmP, oldP, newP, vecnorm(newP - oldP, 2, 2), 'VariableNames', {'name', 'old_F04F_R05A', 'new_F04G_R05B', 'moved_mm'});
axes = table({'FBCP'; 'RBCP'}, [VV.front.old.points.axis; VV.rear.old.points.axis], [Vf.points.axis; Vr.points.axis], [VV.front.old.points.halfSpan; VV.rear.old.points.halfSpan], [Vf.points.halfSpan; Vr.points.halfSpan], ...
    'VariableNames', {'pivot', 'axis_old', 'axis_new', 'halfSpan_old', 'halfSpan_new'});
check = struct('front', rmfield(Vf, 'd'), 'rear', rmfield(Vr, 'd'), 'frontMetrics', Vf.d, 'rearMetrics', Vr.d, 'frontLinks', lk.front.new, 'rearLinks', lk.rear.new);
runs = struct('F04G', res.front.runId, 'R05B', res.rear.runId, 'layout', '20261116T223158_9ca398', 'frame', 'r6.1', 'rows', 'hosts11 r3');
save(fullfile(OUT, 'hp_F04G_R05B.mat'), 'hpFront', 'hpRear', 'points', 'axes', 'check', 'runs');
fid = fopen(fullfile(OUT, 'actuation_points_F04G_R05B.csv'), 'w'); fprintf(fid, '# MR003 actuation points F04G + R05B on frame r6.1 (mm; X rearward, Y left, Z up); AXIS rows = rocker pivot axis unit vector, HALFSPAN = ear to bearing mid-point\n');
for k = 1:numel(nmP), fprintf(fid, 'POINT,%s_L,%.4f,%.4f,%.4f\nPOINT,%s_R,%.4f,%.4f,%.4f\n', nmP{k}, newP(k, :), nmP{k}, newP(k, :) .* [1 -1 1]); end
pv = {'FBCP', Vf.points; 'RBCP', Vr.points};
for k = 1:2, fprintf(fid, 'AXIS,%s_L,%.4f,%.4f,%.4f\nAXIS,%s_R,%.4f,%.4f,%.4f\nHALFSPAN,%s,%.4f\n', pv{k, 1}, pv{k, 2}.axis, pv{k, 1}, pv{k, 2}.axis .* [1 -1 1], pv{k, 1}, pv{k, 2}.halfSpan); end
fclose(fid);
cp = {'F04G_solve_job.m', 'R05B_solve_job.m', 'h11_solve.m', 'h11_setup.m', 'h11_car.m', 'h11_seed.m', 'h11_feasScaled.m', 'h11_check_job.m', 'h11_verify.m', 'h11_links.m', 'h11_report.m', 'h11_show.m', ...
    'evaluateActuationR.m', 'mr003RealFrame.m', 'h11_patch.m', 'h11_rev3.m', 'rows_block_hosts11.txt', 'rows_names_hosts11.txt', 'rows_tail_hosts11.txt', 'F04G_solve.txt', 'R05B_solve.txt', 'R05B_r2rows_solve.txt', ...
    'seed_F04G.txt', 'seed_R05B.txt', 'seed_R05B_r2.txt', 'seed_R05B_r3.txt', 'verify.mat', 'probe_damper_host_span.mat'};
for k = 1:numel(cp), copyfile(fullfile(H11, cp{k}), fullfile(OUT, cp{k})); end
mq = fullfile(root, 'runs', '_dev', 'mex', 'mrq', 'out'); cl = {'a017.txt', 'F04G_console.log'; 'a018.txt', 'R05B_r2rows_console.log'; 'a021.txt', 'R05B_console.log'};
for k = 1:size(cl, 1), if isfile(fullfile(mq, cl{k, 1})), copyfile(fullfile(mq, cl{k, 1}), fullfile(OUT, cl{k, 2})); end, end
disp(points); disp(axes);
end

function s = fz(t), if t, s = 'feasible'; else, s = 'INFEASIBLE'; end, end
function s = tern(c, a, b), if c, s = a; else, s = b; end, end
function l = lev(P, x), v = x - P.pivot; l = norm(v - (v * P.axis.') * P.axis); end
function s = scoreLine(r)
s = sprintf('%.2f uncapped / %.2f capped (Step 6 pick %.2f / %.2f)', r.direct.uncapped, r.direct.capped, r.direct.before.uncapped, r.direct.before.capped);
end
