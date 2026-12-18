function V = h11_verify(c, rp, label)
%H11_VERIFY Independent check of one actuation against the real frame r6.1 (19 Nov 2026, hosts11): not the constraint
% code - its own dense sampling (wheel travel every 1 mm over rp.travelDesign, 41 samples per part), every tube of
% rp.realFrame.T, the intake / exhaust capsules, the plate elements of the frame FE (not tubes; information only) and
% the keep-out rows the solve already had. Distances in mm; "clear" = surface to surface (part radius and tube radius
% taken off): rocker arms r 20 from 20 mm off the pivot axis, damper r 25 over 15-85 %, pushrod r 8 over 10-90 %.
RF = rp.realFrame; T = RF.T; rT = T(:, 7); nm = RF.names; [d, g, names] = evaluateActuationR(c, rp);
u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1); pm = (c.rocker.p1 + c.rocker.p2) / 2; eye = c.damper.chassis;
jp = RF.hm.tubes(d.hostPivot.tube(1)).iT; jd = RF.hm.tubes(d.hostDamper.tube(1)).iT; oth = @(j) setdiff(1:numel(rT), j);
V.label = label; V.feasible = all(g <= 1e-6); [V.gMax, iw] = max(g); V.worstRow = names{iw}; V.nRows = numel(g); V.nViolated = nnz(g > 1e-6);
V.violated = names(g > 1e-6); V.gViolated = g(g > 1e-6); V.d = d;
V.hostPivot = sprintf('%s on %s', nm{jp}, d.hostPivot.node); V.hostDamper = sprintf('%s on %s', nm{jd}, d.hostDamper.node);
dPm = pdist1(pm, T) - rT; dAx = sseg(c.rocker.p1 - RF.axleExt * u, c.rocker.p2 + RF.axleExt * u, T) - rT; dEy = pdist1(eye, T) - rT;
V.pivotToHost = dPm(jp); V.axleToHost = dAx(jp); [V.axleToOther, k] = min(dAx(oth(jp))); o = oth(jp); V.axleOtherName = nm{o(k)};
V.eyeToHost = dEy(jd); [V.eyeToOther, k] = min(dEy(oth(jd))); o = oth(jd); V.eyeOtherName = nm{o(k)};
z = (rp.travelDesign(1):1:rp.travelDesign(2)).'; pose = solveTravelR(c, z, 0); ok = find(pose.valid(:)).'; s = linspace(0, 1, 41).';
mn = struct('rk', inf(numel(rT), 1), 'db', inf(numel(rT), 1), 'pr', inf(numel(rT), 1), 'tip', inf(numel(rT), 1), 'rkFull', inf(numel(rT), 1), 'dbFull', inf(numel(rT), 1));
ie = RF.ie; mie = inf(numel(ie), 1); kc = getfield_or(rp, 'keepOutClouds', []); mkc = inf(numel(kc), 1);
P = plateSegs(); mpl = inf(size(P, 1), 1);
for kk = ok
    RP = pose.RP(kk, :); RD = pose.RD(kk, :); PO = pose.PO(kk, :);
    fP = c.rocker.p1 + ((RP - c.rocker.p1) * u.') * u; fD = c.rocker.p1 + ((RD - c.rocker.p1) * u.') * u; LP = norm(RP - fP); LD = norm(RD - fD);
    Qr = [fP + (20 + s * (LP - 20)) .* ((RP - fP) / LP); fD + (20 + s * (LD - 20)) .* ((RD - fD) / LD)]; Qrf = [fP + s .* (RP - fP); fD + s .* (RD - fD); RP + s .* (RD - RP)];
    Qd = RD + (0.15 + 0.7 * s) .* (eye - RD); Qdf = RD + s .* (eye - RD); Qp = PO + (0.1 + 0.8 * s) .* (RP - PO);
    mn.rk = min(mn.rk, min(pdistN(Qr, T), [], 1).' - rT - 20); mn.db = min(mn.db, min(pdistN(Qd, T), [], 1).' - rT - 25);
    mn.pr = min(mn.pr, min(pdistN(Qp, T), [], 1).' - rT - 8); mn.tip = min(mn.tip, min(pdistN([RP; RD], T), [], 1).' - rT - 8);
    mn.rkFull = min(mn.rkFull, min(pdistN(Qrf, T), [], 1).' - rT); mn.dbFull = min(mn.dbFull, min(pdistN(Qdf, T), [], 1).' - rT);
    Qa = [Qrf; Qd; Qp]; qa = [repmat(20, size(Qrf, 1), 1); repmat(25, 41, 1); repmat(8, 41, 1)];
    for j = 1:numel(ie)
        if ie(j).cloud, D = cloudDist(ie(j).name, ie(j).A, Qa); else, D = min(pdistN(Qa, [ie(j).A, ie(j).B]), [], 2); end
        mie(j) = min(mie(j), min(D - qa - ie(j).r));
    end
    for j = 1:numel(kc), mkc(j) = min(mkc(j), min(cloudDist(kc(j).name, kc(j).P, Qa) - qa - kc(j).r)); end
    if ~isempty(P), mpl = min(mpl, min(pdistN(Qa, P(:, 1:6)) - qa, [], 1).' - P(:, 7)); end
end
[V.rockerToOther, k] = min(mn.rk(oth(jp))); o = oth(jp); V.rockerOtherName = nm{o(k)}; V.rockerTipToHost = mn.tip(jp); V.rockerAxisLineToHost = mn.rkFull(jp);
[V.damperToOther, k] = min(mn.db(oth(jd))); o = oth(jd); V.damperOtherName = nm{o(k)}; V.damperToHost = mn.db(jd); V.damperAxisLineToHost = mn.dbFull(jd);
[V.pushrodToTube, k] = min(mn.pr); V.pushrodTubeName = nm{k};
V.ieClear = inf; V.ieName = 'none in reach'; V.ieNeed = NaN; V.ieMargin = inf;
if ~isempty(ie), [V.ieMargin, k] = min(mie - [ie.clr].'); V.ieClear = mie(k); V.ieName = ie(k).name; V.ieNeed = ie(k).clr; end
ex = find(contains({ie.name}, 'EXH')); in = find(contains({ie.name}, 'INT'));
V.exhClear = min([mie(ex); inf]); V.intClear = min([mie(in); inf]);
V.cloudClear = inf; V.cloudName = 'none'; if ~isempty(kc), [V.cloudClear, k] = min(mkc); V.cloudName = kc(k).name; end
V.plateClear = inf; V.plateName = 'none'; if ~isempty(P), [V.plateClear, k] = min(mpl); V.plateName = sprintf('plate element %d (r %.1f)', k, P(k, 7)); end
V.travelChecked = [z(ok(1)) z(ok(end))];
V.points = struct('pushrodOuter', c.pushrod.outer, 'pivot', pm, 'axis', u, 'halfSpan', norm(c.rocker.p2 - c.rocker.p1) / 2, 'p1', c.rocker.p1, 'p2', c.rocker.p2, ...
    'rockerPushrod', c.rocker.pushrod, 'rockerDamper', c.rocker.damper, 'damperEye', eye);
end

function D = pdistN(Q, T)
% n x m distances from points Q to the segments T(:, 1:3) -> T(:, 4:6)
A = permute(T(:, 1:3), [3 2 1]); AB = permute(T(:, 4:6) - T(:, 1:3), [3 2 1]);
t = min(max(sum((Q - A) .* AB, 2) ./ max(sum(AB.^2, 2), eps), 0), 1); D = permute(sqrt(sum((Q - (A + t .* AB)).^2, 2)), [1 3 2]);
end

function d = pdist1(p, T), d = pdistN(p, T).'; end

function d = sseg(p, q, T)
% segment p-q to each segment of T by dense sampling (independent of the constraint code's closed form): 2001 points
s = linspace(0, 1, 2001).'; d = min(pdistN(p + s .* (q - p), T), [], 1).';
end

function P = plateSegs()
% the 'plate' elements of the r6.1 beam model near the rear (diff plates DLa-DHa / DLb-DHb, links): [a b r], both sides
Q = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p1_final.mat'); F = bfeBuild(Q.r61.Ms); k = find(strcmp(cellstr(F.cls), 'plate'));
P = [F.X(F.E(k, 1), :), F.X(F.E(k, 2), :), reshape(F.D(k), [], 1) / 2]; P = [P; P .* [1 -1 1 1 -1 1 1]];
end
