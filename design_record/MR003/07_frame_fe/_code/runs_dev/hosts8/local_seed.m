function c = local_seed(c, piv, E, Ld, La, sd, sp, O, Lb)
% hand seed for a rocker/damper layout: rocker plane through piv, eye E and pushrod outer O
if nargin < 9, Lb = 185; end
un = @(v) v / norm(v); w = E - piv; e1 = un(w); e2 = un((O - piv) - ((O - piv) * e1.') * e1); u = un(cross(e1, e2));
ct = (norm(w)^2 + Ld^2 - Lb^2) / (2 * Ld * norm(w)); ct = max(min(ct, 1), -1); st = sqrt(1 - ct^2);
D = piv + Ld * (ct * e1 + sd * st * e2);
q = un(O - piv); pp = un(cross(u, q)); P = piv + La * sp * pp;
c.rocker = struct('p1', piv - 25 * u, 'p2', piv + 25 * u, 'pushrod', P, 'damper', D); c.damper.chassis = E;
end
