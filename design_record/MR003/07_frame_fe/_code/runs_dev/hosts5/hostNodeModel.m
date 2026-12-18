function [N, T] = hostNodeModel(c, hm)
%HOSTNODEMODEL Frame nodes and tubes round one corner, rebuilt from the corner's OWN pickups (17 Nov 2026, MR003 F03A /
% R03A; shadow runs/_dev/hosts). User, 17 Nov (frame chat, SSOT C5): "always use existing nodes" - the rockers, dampers
% and the rear toe link mount on the nodes the wishbone pickups create, so the nodes must move with the pickups during
% the solve. The node rules are frame r3's (runs/_dev/frame/bfeModelR3.m), written as data:
%   hm.nodes  struct array (name, type, src, a, b, v), evaluated in order:
%     fixed  v = [x y z]                         plane  src = corner point ('lower.mr'...), Y := v (side plane)
%     dy     src, node = p - v * sign(p_y) y     zfrom  v = [x y], Z from src
%     mir    a = node, Y -> -Y                   xc     the crossing at Y = 0 of a -> mirror(b) (bfeModelR3 xc)
%     yset   a = node, Y := v                    ct     cage-post top: X of node a, Y v(8), Z by the MH-brace angle
%            rule (side view and 3-D >= v(7), MB = v(1:3), hoop leg below MB = v(4:6); bfeModelR3 CT)
%     band   a = node, Z = zs + v(4) sqrt(Rc^2 - (x - xs)^2), v = [xs zs Rc sgn cap] (sprocket band, PB0 / PH)
%   hm.tubes  struct array (a, b, rLo, rHi): rLo / rHi = the radius now and after the largest upsize the strength
%             screen may make (N -> C, C -> B*), so a tab legal for one stays legal for the other
%   N.(name) = [x y z]; T = [ax ay az bx by bz rLo rHi] per tube
N = struct();
for k = 1:numel(hm.nodes)
    s = hm.nodes(k);
    switch s.type
        case 'fixed', p = s.v;
        case 'plane', q = pt(c, s.src); p = [q(1) s.v q(3)];
        case 'dy', q = pt(c, s.src); p = q - [0 s.v * sign(q(2)) 0];
        case 'zfrom', q = pt(c, s.src); p = [s.v(1) s.v(2) q(3)];
        case 'mir', p = N.(s.a); p(2) = -p(2);
        case 'xc', a = N.(s.a); b = N.(s.b); b(2) = -b(2); t = a(2) / (a(2) - b(2)); p = a + t * (b - a); p(2) = 0;
        case 'yset', a = N.(s.a); p = [a(1) s.v a(3)];
        case 'ct'
            xC = N.(s.a)(1); MB = s.v(1:3); ld = s.v(4:6); amin = s.v(7); py = s.v(8);
            zSide = MB(3) - (xC - MB(1)) / tand(amin);
            lo = N.(s.a)(3) + 50; hi = MB(3) - 1;
            for it = 1:50, zm = (lo + hi) / 2; if ang3(zm) >= amin, hi = zm; else, lo = zm; end, end
            p = [xC py max(zSide, hi)];
        case 'band'
            a = N.(s.a); v = s.v; dx = a(1) - v(1); z = a(3);
            if abs(dx) < v(3), z = v(2) + v(4) * sqrt(v(3)^2 - dx^2); end
            if numel(v) > 4 && isfinite(v(5)), z = min(z, v(5)); end
            p = [a(1) a(2) z];
        otherwise, error('hostNodeModel:type', 'unknown node type %s', s.type);
    end
    N.(s.name) = p;
end
if nargout > 1
    T = zeros(numel(hm.tubes), 8);
    for k = 1:numel(hm.tubes), t = hm.tubes(k); T(k, :) = [N.(t.a), N.(t.b), t.rLo, t.rHi]; end
end
    function a3 = ang3(z), w = [xC py z] - MB; a3 = acosd(dot(w / norm(w), ld)); end
end

function p = pt(c, src)
f = strsplit(src, '.'); p = c.(f{1}).(f{2});
end
