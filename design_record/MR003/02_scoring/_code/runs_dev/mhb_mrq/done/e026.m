% e026 (front actuation): set-up check. F04G (current pushrod) evaluated on the new rows (r6.3b, FUFAI plates, footwell, mu >= 75, out of plane <= 5); hp fields; pullrod mapping.
clear H11_HPF H11_HPR PR_PULL; A6 = struct(); A6.Z = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\hp_F04G_R05B.mat'); H11_HPF = A6.Z.hpFront; H11_HPR = A6.Z.hpRear;
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_setup.m');
A6.car = h11_car(Lq, S, cs, cc); A6.rp = rankedParams(A6.car, 'front'); A6.c = hpToCorner(A6.car.geometry.hpFront, A6.rp, 'front');
fprintf('rp: minTransmissionAngle_deg %g, rodEndMisalign %g, keepOutClearance %g, clouds %d, boxes %d\n', getfield_or(A6.rp, 'minTransmissionAngle_deg', NaN), getfield_or(A6.rp, 'rodEndMisalign', NaN), getfield_or(A6.rp, 'keepOutClearance', NaN), numel(getfield_or(A6.rp, 'keepOutClouds', [])), numel(getfield_or(A6.rp, 'keepOutBoxes', {})));
[d, g, rn] = evaluateActuationR(A6.c, A6.rp); [gs, o] = sort(g, 'descend'); fprintf('F04G on the new rows: %d of %d rows violated; worst:\n', nnz(g > 1e-6), numel(g)); for j = o(1:min(14, nnz(g > 1e-6)))', fprintf('   %-45s %.2f\n', rn{j}, g(j)); end
u = A6.c.rocker.p2 - A6.c.rocker.p1; u = u / norm(u); lev = @(p) norm((p - A6.c.rocker.p1) - ((p - A6.c.rocker.p1) * u') * u);
fprintf('F04G metrics: MR %.3f prog %.3f | levers %.1f / %.1f (ratio %.2f) | min transmission %.1f deg (tangent %.1f) | out of plane %.1f / %.1f | pivot load ratio %.2f (ride %.2f) | rod / damper force per unit wheel load %.2f / %.2f\n', ...
    d.motionRatio, d.progression, lev(A6.c.rocker.pushrod), lev(A6.c.rocker.damper), lev(A6.c.rocker.damper) / lev(A6.c.rocker.pushrod), d.transmissionAngleMin_deg, 90 - d.transmissionAngleMin_deg, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, d.pivotLoadRatio, d.pivotLoadRatioRide, d.pushrodLoadRatio, d.damperLoadRatio);
fprintf('c.pushrod: %s\nc.rocker fields: %s\nhp.bellcrank: %s\n', jsonencode(A6.c.pushrod), strjoin(fieldnames(A6.c.rocker)', ' '), jsonencode(A6.Z.hpFront.bellcrank));
hp2 = A6.Z.hpFront; hp2.pushrod.attachedTo = 'upper'; c2 = hpToCorner(hp2, A6.rp, 'front'); fprintf('pullrod mapping: c.pushrod.arm = %s\n', char(string(getfield_or(c2.pushrod, 'arm', 'MISSING'))));
t = splitlines(string(fileread(which('hpToCorner')))); h = find(contains(t, {'attachedTo', 'arm'})); for j = h(:)', fprintf('hpToCorner %d: %s\n', j, strtrim(t(j))); end
t = splitlines(string(fileread(which('cornerToHp')))); h = find(contains(t, {'attachedTo', 'arm'})); for j = h(:)', fprintf('cornerToHp %d: %s\n', j, strtrim(t(j))); end
t = splitlines(string(fileread(which('solveTravelR')))); h = find(contains(t, {'arm', 'upper', 'isPull'})); for j = h(:)', fprintf('solveTravelR %d: %s\n', j, extractBefore(strtrim(t(j)) + " ", min(strlength(strtrim(t(j))) + 1, 160))); end
A6.d = d; save('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\e026_before.mat', 'A6');
