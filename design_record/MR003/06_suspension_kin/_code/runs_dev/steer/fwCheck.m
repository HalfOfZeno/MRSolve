function R = fwCheck(v, B, capsFile, say)
%FWCHECK (SHADOW runs/_dev/steer, 21 Nov 2026) - footwell re-check of a steering point v = [rackX rackZ triY troX troY troZ] against the ergonomics r2
% TAPERED capsules (capsFile: id,x1,y1,z1,x2,y2,z2,r1_mm,r2_mm,margin_mm; shoe included), BOTH sides, over the rack's full travel x heave -30 / 0 / +30.
% Steering parts (left modelled, right mirrored):
%   rack housing r 14.2 on |Y| <= 75 (st_eval) | rack clamps: r 23 on the rack axis over |Y| <= 75 [A: the template-rule clamp envelope]
%   rack bar r 8 from Y 75 to the TRI of each rack position | TRI clevis + M8 bolt: sphere r 12 at each TRI [A] | tie rod r 5 TRI-TRO over every pose
%   frame: the front tubes of st_setup (RK-RS / PU-RK stubs moved with the rack).
% Clearance = distance - part radius - capsule radius (tapered, 8 pieces, max radius of each piece) - margin. Negative = clash. R: table pose / part / clearance / capsule.
C = readtable(capsFile, 'TextType', 'char'); c = B.c0; rp = B.rp; TRI = [v(1) v(3) v(2)]; TRO = v(4:6); c.tie.inner = TRI; c.tie.outer = TRO;
rack = linspace(-rp.rackTravel / 2, rp.rackTravel / 2, 9); S = solveTravelR(c, [-30; 0; 30], rack); Pi = S.TRI; Po = S.TRO;
T = B.T; dz = TRI(3) - 308.0666; dx = TRI(1) - (-125.9712);
for k = 1:size(T, 1), for e = 0:1, ix = 3 * e + (1:3); p = T(k, ix); if norm(p - [-125.9712 195.5682 340.1088]) < 1e-3 || norm(p - [-125.9712 60 340.1088]) < 1e-3, T(k, ix) = p + [dx 0 dz]; end, end, end
P = cell(0, 4);   % segment p1, p2, radius, class  (radius NaN: p1 / p2 = BOX min / max corner)
% NARRco r0 SOLIDS (ergonomics agent, packaging r0 STEP point clouds) at the r6.3d rack (X -125.97, Z 308.07), shifted with the rack: boxes
sh = [dx 0 dz]; BX = {'rack clamps (NARRco box)', [-159.2 64.8 289.0], [-106.8 74.3 341.1]; 'rack clamps (NARRco box)', [-159.2 -74.3 289.0], [-106.8 -64.8 341.1]; ...
      'rack housing (NARRco box)', [-165.8 -85.4 291.1], [-111.2 85.4 329.7]; 'pinion (NARRco box)', [-161.9 -18 292.7], [-126.0 18 351.1]; 'coupling sleeve (NARRco box)', [-158 -13.9 340.6], [-130 13.9 380.6]};
fo_ = getfield_or(B, 'fwOpt', struct()); cdz = getfield_or(fo_, 'clampDz', 0); cmode = getfield_or(fo_, 'clampMode', 'narrco');
for b = 1:size(BX, 1)
    if startsWith(BX{b, 1}, 'rack clamps')
        if strcmp(cmode, 'flange'), continue, end   % in-house end-flange mounts replace the NARRco clamps (added below)
        P(end + 1, :) = {BX{b, 2} + sh + [0 0 cdz], BX{b, 3} + sh + [0 0 cdz], NaN, sprintf('%s dz %+g', BX{b, 1}, cdz)}; continue %#ok<AGROW>
    end
    P(end + 1, :) = {BX{b, 2} + sh, BX{b, 3} + sh, NaN, BX{b, 1}}; %#ok<AGROW>
end
if strcmp(cmode, 'flange'), for sd = [1 -1], P(end + 1, :) = {[TRI(1) 100 * sd TRI(3)], [TRI(1) 118 * sd TRI(3)], 24, 'end-flange mounts r 24 [A ergo r3]'}; end, end %#ok<AGROW>
for q = 1:size(Pi, 1)
    for sd = [1 -1]
        f = [1 sd 1]; P(end + 1, :) = {[TRI(1) 85.4 TRI(3)] .* f, Pi(q, :) .* f, 8, 'rack bar'}; P(end + 1, :) = {(Pi(q, :) - [0 22.1 0]) .* f, (Pi(q, :) + [0 8.5 0]) .* f, 12.7, 'TRI clevis (NARRco)'}; %#ok<AGROW>
        P(end + 1, :) = {Pi(q, :) .* f, Po(q, :) .* f, 5, 'tie rod'}; %#ok<AGROW>
    end
end
for k = 1:size(T, 1), P(end + 1, :) = {T(k, 1:3), T(k, 4:6), T(k, 7), ['tube ' B.Tn{k}]}; P(end + 1, :) = {T(k, 1:3) .* [1 -1 1], T(k, 4:6) .* [1 -1 1], T(k, 7), ['tube ' B.Tn{k} ' (mirror)']}; end %#ok<AGROW>
cls = unique(regexprep(P(:, 4), '^tube .*', 'frame tubes'), 'stable'); poses = unique(regexprep(C.id, '_(upper|lower|foot).*$', ''), 'stable');
rows = cell(0, 5);
for ip = 1:numel(poses)
    ic = find(startsWith(C.id, [poses{ip} '_']));
    for ik = 1:numel(cls)
        best = inf; bn = ''; bp = '';
        for j = find(strcmp(regexprep(P(:, 4), '^tube .*', 'frame tubes'), cls{ik}))'
            for k = ic(:)'
                a = [C.x1(k) C.y1(k) C.z1(k)]; b = [C.x2(k) C.y2(k) C.z2(k)];
                for s = 0:7
                    pa = a + (b - a) * s / 8; pb = a + (b - a) * (s + 1) / 8; rr = max(C.r1_mm(k) + (C.r2_mm(k) - C.r1_mm(k)) * [s (s + 1)] / 8);
                    if isnan(P{j, 3}), d = segbox(pa, pb, P{j, 1}, P{j, 2}) - rr - C.margin_mm(k); else, d = segseg(P{j, 1}, P{j, 2}, pa, pb) - P{j, 3} - rr - C.margin_mm(k); end
                    if d < best, best = d; bn = C.id{k}; bp = P{j, 4}; end
                end
            end
        end
        rows(end + 1, :) = {poses{ip}, cls{ik}, best, bn, bp}; %#ok<AGROW>
    end
end
R = cell2table(rows, 'VariableNames', {'pose', 'part', 'clearance_mm', 'capsule', 'detail'});
if nargin > 3, for i = 1:height(R), say('    %-8s %-28s %7.1f mm  (%s / %s)\n', R.pose{i}, R.part{i}, R.clearance_mm(i), R.capsule{i}, R.detail{i}); end, end
end

function d = segbox(a, b, lo, hi)
% distance segment a-b to an axis-aligned box (sampled, 41 points; inside = 0)
t = linspace(0, 1, 41)'; P = a + t .* (b - a); q = max(lo - P, 0) + max(P - hi, 0); dd = vecnorm(q, 2, 2);
in = all(P >= lo & P <= hi, 2); dd(in) = -min([P(in, :) - lo, hi - P(in, :)], [], 2); d = min(dd);   % signed: negative inside
end
function d = segseg(p1, q1, p2, q2)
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
