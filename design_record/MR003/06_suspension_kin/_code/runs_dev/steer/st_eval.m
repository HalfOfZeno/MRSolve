function [J, cin, m] = st_eval(v, B, opt)
%ST_EVAL Steering-only metrics of the MR003 front corner (21 Nov 2026, SHADOW runs/_dev/steer). Wishbones / F05C actuation fixed.
%   v = [rackX rackZ triY troX troY troZ] (left corner, car frame mm); B = st_setup output (c0, rp, T tubes, K keep-outs);
%   opt: .ackT (target full-lock Ackermann %, default 70), .tieMax (10, NARRco max), .tieRec (5), .clr (3 mm tie-rod clearance),
%        .rimR (154: Keizer 159 - 5, T 2.6.4), .tmpl (true: rack + 23 mm clamp envelope ahead of the template front plane X -99.72),
%        .pedal (true: rack envelope behind the pedal-box rear face X -199.72 + 10 unless it is above the box), .koMargin (25 / 0 relaxed),
%        .rackMove ('frame': RK / RS nodes follow the rack, Z + 32.04 as r6.3e)
% The rack clamp stubs RK-RS and PU-RK follow the rack (a rack move IS a frame change of those two members).
if nargin < 3, opt = struct(); end
g_ = @(f, d) getfield_or(opt, f, d);
c = B.c0; rp = B.rp; rp.tieRodAngleMax = g_('tieMax', 10); if isfield(opt, 'axialMin'), rp.uprightAxialMin = opt.axialMin; end   % relaxation: steering arm allowed past the rotor plane
TRI = [v(1) v(3) v(2)]; TRO = v(4:6); c.tie.inner = TRI; c.tie.outer = TRO;
m = struct('ok', false); J = 1e3; cin = 1e3 * ones(getfield_or(B, 'ng', 9) + 3 + g_('tmpl', true) + g_('pedal', true) + isfield(opt, 'axialMin') + isfield(opt, 'rkClr'), 1);
try
    [d, g] = evaluateCornerR(c, rp);
catch
    return
end
if any(~isfinite(g)) || (isfield(B, 'ng') && numel(g) ~= B.ng), return, end
% poses for clearances (heave and heave x rack as evaluateCornerR)
zH = (-30:5:30)'; H = solveTravelR(c, zH, 0); rack = linspace(-rp.rackTravel / 2, rp.rackTravel / 2, 9); S = solveTravelR(c, [-30; 0; 30], rack);
Pi = [H.TRI; S.TRI]; Po = [H.TRO; S.TRO];
mh = cornerMetricsR(c, H); i0 = find(zH == 0); toe30 = mh.toe(zH == 30) - mh.toe(i0); toeM25 = mh.toe(zH == -25) - mh.toe(i0);
% tubes, with RK / RS on the rack
T = B.T; dz = TRI(3) - 308.0666; dx = TRI(1) - (-125.9712);
for k = 1:size(T, 1)
    for e = 0:1, ix = 3 * e + (1:3); p = T(k, ix);
        if norm(p - [-125.9712 195.5682 340.1088]) < 1e-3 || norm(p - [-125.9712 60 340.1088]) < 1e-3, T(k, ix) = p + [dx 0 dz]; end
    end
end
clr = inf; clrName = '';
for q = 1:size(Pi, 1)
    for k = 1:size(T, 1)
        dd = segseg(Pi(q, :), Po(q, :), T(k, 1:3), T(k, 4:6)) - 5 - T(k, 7);   % 10 mm solid tie rod (r 5)
        if dd < clr, clr = dd; clrName = B.Tn{k}; end
    end
end
% tie rod (r 5) to the front rocker (arm segments p1 / p2 -> rocker pushrod / damper points, r 12 = eye radius of rocker r1), the pushrod (r 11.1 rod-end head)
% and the wishbone legs (r 9.5) over the same heave x steer poses
rk = inf; rkName = ''; HS = {H, S}; p1r = c.rocker.p1; p2r = c.rocker.p2; qq = 0;
for hs = 1:2
    Q = HS{hs};
    for q = 1:size(Q.TRI, 1)
        qq = qq + 1; A = Pi(qq, :); Bq = Po(qq, :);
        segs = {p1r, Q.RP(q, :), 12, 'rocker arm (pushrod)'; p2r, Q.RP(q, :), 12, 'rocker arm (pushrod)'; p1r, Q.RD(q, :), 12, 'rocker arm (damper)'; p2r, Q.RD(q, :), 12, 'rocker arm (damper)'; ...
                Q.PO(q, :), Q.RP(q, :), 11.1, 'pushrod'; Q.UBJ(q, :), c.upper.mf, 9.5, 'upper wishbone front leg'; Q.UBJ(q, :), c.upper.mr, 9.5, 'upper wishbone rear leg'; ...
                Q.LBJ(q, :), c.lower.mf, 9.5, 'lower wishbone front leg'; Q.LBJ(q, :), c.lower.mr, 9.5, 'lower wishbone rear leg'};
        for s = 1:size(segs, 1), dd = segseg(A, Bq, segs{s, 1}, segs{s, 2}) - 5 - segs{s, 3}; if dd < rk, rk = dd; rkName = segs{s, 4}; end, end
    end
end
% footwell keep-out capsules / pedal box: tie rod (r 5) over the poses, rack housing (r 14.2, |Y| <= 75) + bar (r 8, 75 .. TRI Y)
ko = inf; koName = ''; Hs = [TRI(1) -75 TRI(3); TRI(1) 75 TRI(3)];
for k = 1:numel(B.K)
    Kk = B.K(k); if ~strcmp(Kk.type, 'CAPSULE'), continue, end
    dd = segseg(Hs(1, :), Hs(2, :), Kk.p1, Kk.p2) - Kk.r - 14.2; if dd < ko, ko = dd; koName = [Kk.id ' / housing']; end
    for q = 1:size(Pi, 1), dd = segseg(Pi(q, :), Po(q, :), Kk.p1, Kk.p2) - Kk.r - 5; if dd < ko, ko = dd; koName = [Kk.id ' / tie rod']; end, end
    dd = segseg([TRI(1) 75 TRI(3)], TRI, Kk.p1, Kk.p2) - Kk.r - 8; if dd < ko, ko = dd; koName = [Kk.id ' / rack bar']; end
end
% rim envelope (rod-end head outer edge, AB-M8T head r 11.1) and the frozen clevis ears (+21.4 radial, from the r1 design space)
wc = c.wheel.center; sp = c.wheel.spin / norm(c.wheel.spin); rv = TRO - wc; rT = norm(rv - (rv * sp') * sp);
% Ackermann at full lock (inner / outer from evaluateCornerR's lock rows)
outer = d.outerLock; inner = d.innerLock; ideal = atand(1 ./ (cotd(outer) - rp.trackFront / rp.wheelbase)); ackFL = 100 * (inner - outer) / (ideal - outer);
tie = d.tieRodAngle; Ftie = getfield_or(opt, 'Ftie', 1226); offAx = Ftie * sind(tie);
tm = TRI(1) + 23 - (-99.72); pb = (-199.72 + 10) - (TRI(1) - 23); if TRI(3) - 23 > 322 + 10, pb = -1; end
m = struct('ok', true, 'ackMean', d.ackermann, 'ackFL', ackFL, 'outer', outer, 'inner', inner, 'bumpRMS', d.bumpSteer, 'toe30', toe30, 'toeM25', toeM25, 'tie', tie, 'offAxis_N', offAx, ...
    'clr', clr, 'clrName', clrName, 'ko', ko, 'koName', koName, 'rHead', rT + 11.1, 'rEar', rT + 21.4, 'tmpl', tm, 'pedal', pb, 'gWorst', max(g), 'nViol', nnz(g > 1e-6), 'steerSense', d.steerSense, ...
    'trail', d.trail, 'scrub', d.scrub, 'toeLinkRatio', d.toeLinkRatio, 'TRI', TRI, 'TRO', TRO, 'rkClr', rk, 'rkName', rkName);
m.uprightAxialMin = getfield_or(rp, 'uprightAxialMin', NaN); m.axialTRO = (TRO - wc) * sp';
cin = [g(:); g_('clr', 3) - clr; m.rHead - g_('rimR', 154)];
if isfield(opt, 'axialMin'), dz_ = m.axialTRO - (-35 - 8); cin(end + 1) = (dz_ > 0) * ((127 + 3) - (rT - 11.1)) - (dz_ <= 0); end   % past the disc plane (Y 590 - 8): rod-end head clear of the 254 mm disc OD by 3 mm
if g_('tmpl', true), cin(end + 1) = tm; end
if g_('pedal', true), cin(end + 1) = pb; end
cin(end + 1) = g_('koMargin', 25) - ko;
if isfield(opt, 'rkClr'), cin(end + 1) = opt.rkClr - rk; end
J = ((ackFL - g_('ackT', 70)) / 10)^2 + (d.bumpSteer / 0.05)^2 + 0.25 * (max(0, tie - g_('tieRec', 5)) / 2)^2;
end

function d = segseg(p1, q1, p2, q2)
% minimum distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1'; e = d2 * d2'; f = d2 * r';
if a <= eps && e <= eps, d = norm(r); return, end
if a <= eps, s = 0; t = min(max(f / e, 0), 1);
else
    cc = d1 * r';
    if e <= eps, t = 0; s = min(max(-cc / a, 0), 1);
    else
        b = d1 * d2'; den = a * e - b * b;
        if den ~= 0, s = min(max((b * f - cc * e) / den, 0), 1); else, s = 0; end
        t = (b * s + f) / e;
        if t < 0, t = 0; s = min(max(-cc / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - cc) / a, 0), 1); end
    end
end
d = norm((p1 + d1 * s) - (p2 + d2 * t));
end
