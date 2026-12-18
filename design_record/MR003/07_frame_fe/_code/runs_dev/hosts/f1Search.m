function R = f1Search(S, M, EC, IE, opts)
%F1SEARCH Intake filter F1 placement for MR003 IE rev D (17 Nov 2026; shadow). F1 = the rev C part (vertical cylinder
% r 55, axis 120 long: capsule), searched over its centre X, Y and base Z; margin = gap - requirement to:
%   frame members (r3 recommended + the aero PT-CU, both sides): 15 + 3.2 (intake to the frame, IE rev C / SSOT section 8)
%   engine cloud (posed CBR600RR STEP): 5 (rev D engine clearance)
%   the other intake parts (230 reserve runners, throat / TB / spigot, plenum hull): 5 (as the engine)
%   surface envelope (CV 1.3.1; PT kept as T 3.2 structure, IE rev D request 2): side-view line MH top -> PT top, 15 + 7.2
% hard: rear face <= X 1458 (aero r1 F1 keep-out); report also the best with the rear face <= 1380 (aero: preferred).
if nargin < 5, opts = struct(); end
nd = M.allNodes; mm = M.members; seg = zeros(0, 7);
for i = 1:height(mm)
    a = mirN(nd, mm.a{i}); b = mirN(nd, mm.b{i}); rT = M.tubes.(mm.tube{i})(1) / 2; seg(end + 1, :) = [a b rT]; %#ok<AGROW>
    if strcmp(mm.mirror{i}, 'y'), seg(end + 1, :) = [a .* [1 -1 1] b .* [1 -1 1] rT]; end %#ok<AGROW>
end
for sg = [1 -1], seg(end + 1, :) = [nd.PT .* [1 sg 1] nd.CU .* [1 sg 1] 12.7]; end %#ok<AGROW>
seg = seg(max(seg(:, [1 4]), [], 2) > 1150 & max(seg(:, [3 6]), [], 2) > 550, :);
Ep = EC(EC(:, 1) > 1200 & EC(:, 1) < 1560 & EC(:, 3) > 480, :);
isF1 = contains({IE.name}, 'filter F1'); ip = zeros(0, 4);
for k = find(~isF1 & strcmp({IE.kind}, 'intake') & ~strcmp({IE.status}, 'info'))
    P = IE(k).P;
    if IE(k).r > 0
        for j = 1:size(P, 1) - 1, t = linspace(0, 1, max(2, ceil(norm(P(j + 1, :) - P(j, :)) / 5))).'; ip = [ip; P(j, :) + t .* (P(j + 1, :) - P(j, :)), repmat(IE(k).r, numel(t), 1)]; end %#ok<AGROW>
    else
        Kh = convhulln(P);
        for q = 1:size(Kh, 1), A = P(Kh(q, 1), :); Bq = P(Kh(q, 2), :); C = P(Kh(q, 3), :); [u1, u2] = meshgrid(linspace(0, 1, 25)); m = u1 + u2 <= 1; ip = [ip; A + u1(m) .* (Bq - A) + u2(m) .* (C - A), zeros(nnz(m), 1)]; end %#ok<AGROW>
    end
end
mhT = S.mh.topSurf; ptT = [S.post.x S.post.zTop + S.tubeR];
rF = 55; Lf = 120; xr = getfield_or(opts, 'x', 1250:4:1403); yr = getfield_or(opts, 'y', -260:8:260); zr = getfield_or(opts, 'z', 640:8:900);
[X, Y, Z] = ndgrid(xr, yr, zr); n = numel(X); mg = inf(n, 4);
for q = 1:n
    a = [X(q) Y(q) Z(q)]; b = a + [0 0 Lf];
    dF = segSegMin(a, b, seg) - seg(:, 7).' - rF - 18.2; mg(q, 1) = min(dF);
    mg(q, 2) = min(ptSeg(Ep, a, b)) - rF - 5;
    mg(q, 3) = min(ptSeg(ip(:, 1:3), a, b) - ip(:, 4)) - rF - 5;
    zl = mhT(2) + (ptT(2) - mhT(2)) * (a(1) + rF - mhT(1)) / (ptT(1) - mhT(1)); mg(q, 4) = zl - (b(3) + rF) - 22.2;
end
mm = min(mg, [], 2); rear = X(:) + rF;
ok = rear <= 1458; [v1, i1] = max(mm .* ok + -1e9 * ~ok); ok2 = rear <= 1380; [v2, i2] = max(mm .* ok2 + -1e9 * ~ok2);
R = struct('best', [X(i1) Y(i1) Z(i1)], 'bestMargin', v1, 'bestTerms', mg(i1, :), 'pref', [X(i2) Y(i2) Z(i2)], 'prefMargin', v2, 'prefTerms', mg(i2, :), ...
    'terms', {{'frame 15+3.2', 'engine 5', 'intake parts 5', 'surface envelope 15+7.2'}}, 'grid', struct('X', X, 'Y', Y, 'Z', Z, 'm', reshape(mm, size(X))));
end

function d = ptSeg(P, a, b)
u = b - a; t = max(0, min(1, ((P - a) * u.') / (u * u.'))); d = vecnorm(P - (a + t .* u), 2, 2);
end
function d = segSegMin(a, b, seg)
d = zeros(1, size(seg, 1)); for k = 1:size(seg, 1), d(k) = ssd(a, b, seg(k, 1:3), seg(k, 4:6)); end
end
function dmin = ssd(p1, q1, p2, q2)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1.'; e = d2 * d2.'; f = d2 * r.'; cc = d1 * r.'; b = d1 * d2.'; den = a * e - b * b;
if den > 1e-12, s = min(max((b * f - cc * e) / den, 0), 1); else, s = 0; end
t = (b * s + f) / e; if t < 0, t = 0; s = min(max(-cc / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - cc) / a, 0), 1); end
dmin = norm((p1 + s * d1) - (p2 + t * d2));
end
function p = mirN(nd, nm), if endsWith(nm, '_'), p = nd.(nm(1:end - 1)) .* [1 -1 1]; else, p = nd.(nm); end, end
