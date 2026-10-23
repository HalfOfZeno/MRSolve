function [arcs, Ls, ok, which, all] = dubinsCSC(p0, p1, r)
%DUBINSCSC Shortest arc-straight-arc (CSC) Dubins path from pose p0 to pose
% p1 ([x y heading], heading in rad, +x = heading 0, left = +) with turning
% radius r (16 Oct 2026, for closing a generated course).
%   [arcs, Ls, ok, which] = dubinsCSC(p0, p1, r)
%     arcs   [sign1 angle1; sign2 angle2]  sign +1 = left turn, angle in rad (>= 0)
%     Ls     straight length (m) between the arcs
%     which  'LSL' | 'RSR' | 'LSR' | 'RSL'
%     all    every candidate that closes, shortest first: struct array with
%            .arcs, .Ls, .which, .length
% Verified by integrating the path (tests/lapsim/test_ruleTracks.m).
dx = p1(1) - p0(1); dy = p1(2) - p0(2);
D = hypot(dx, dy); d = D / r; th = atan2(dy, dx);
a = mod(p0(3) - th, 2*pi); b = mod(p1(3) - th, 2*pi);
sa = sin(a); ca = cos(a); sb = sin(b); cb = cos(b); cab = cos(a - b);
names = {'LSL', 'RSR', 'LSR', 'RSL'}; cand = cell(1, 4); len = inf(1, 4);
% LSL
tmp0 = d + sa - sb; psq = 2 + d^2 - 2*cab + 2*d*(sa - sb);
if psq >= 0
    tmp1 = atan2(cb - ca, tmp0); t = mod(-a + tmp1, 2*pi); p = sqrt(psq); q = mod(b - tmp1, 2*pi);
    cand{1} = [1 t; 1 q]; len(1) = t + p + q; ls(1) = p; %#ok<AGROW>
end
% RSR
tmp0 = d - sa + sb; psq = 2 + d^2 - 2*cab + 2*d*(sb - sa);
if psq >= 0
    tmp1 = atan2(ca - cb, tmp0); t = mod(a - tmp1, 2*pi); p = sqrt(psq); q = mod(-b + tmp1, 2*pi);
    cand{2} = [-1 t; -1 q]; len(2) = t + p + q; ls(2) = p;
end
% LSR
psq = -2 + d^2 + 2*cab + 2*d*(sa + sb);
if psq >= 0
    p = sqrt(psq); tmp2 = atan2(-ca - cb, d + sa + sb) - atan2(-2, p); t = mod(-a + tmp2, 2*pi); q = mod(-mod(b, 2*pi) + tmp2, 2*pi);
    cand{3} = [1 t; -1 q]; len(3) = t + p + q; ls(3) = p;
end
% RSL
psq = d^2 - 2 + 2*cab - 2*d*(sa + sb);
if psq >= 0
    p = sqrt(psq); tmp2 = atan2(ca + cb, d - sa - sb) - atan2(2, p); t = mod(a - tmp2, 2*pi); q = mod(b - tmp2, 2*pi);
    cand{4} = [-1 t; 1 q]; len(4) = t + p + q; ls(4) = p;
end
ok = any(isfinite(len));
all = struct('arcs', {}, 'Ls', {}, 'which', {}, 'length', {});
if ~ok, arcs = []; Ls = 0; which = ''; return, end
% verify each candidate by integration; keep those that close, shortest first
for i = find(isfinite(len))
    c = cand{i}; Lsi = ls(i) * r;
    q = p0;
    q = arc(q, c(1,1) * r, c(1,2)); q(1:2) = q(1:2) + Lsi * [cos(q(3)), sin(q(3))]; q = arc(q, c(2,1) * r, c(2,2));
    err = hypot(q(1) - p1(1), q(2) - p1(2)) + r * abs(mod(q(3) - p1(3) + pi, 2*pi) - pi);
    if err < 1e-6 * max(1, D), all(end+1) = struct('arcs', c, 'Ls', Lsi, 'which', names{i}, 'length', len(i) * r); end %#ok<AGROW>
end
ok = ~isempty(all);
if ~ok, arcs = []; Ls = 0; which = ''; return, end
[~, order] = sort([all.length]); all = all(order);
arcs = all(1).arcs; Ls = all(1).Ls; which = all(1).which;
end

function q = arc(q, rSigned, ang)
k = 1 / rSigned; th0 = q(3); th1 = th0 + sign(rSigned) * ang;
q(1) = q(1) + (sin(th1) - sin(th0)) / k; q(2) = q(2) - (cos(th1) - cos(th0)) / k; q(3) = th1;
end
