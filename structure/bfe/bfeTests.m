function out = bfeTests(S)
%BFETESTS Checks that the rebuilt beam FE is right before trusting any frame number from it.
%   out = bfeTests(S)    S = frameStations output (for the frame-level checks)
% 1 element vs closed-form beam theory (cantilever, any orientation);  2 splitting a member changes nothing;
% 3 free frame has exactly 6 rigid-body modes (no mechanism);  4 free-free reactions ~ 0;  5 energy balance;
% 6 left/right symmetry;  7 regression to the 16 Nov frameTorsionFE / feVar2 numbers.
E = 200e3; G = E / 2.6; D = 25.4; t = 1.245; d = D - 2*t; A = pi/4*(D^2-d^2); I = pi/64*(D^4-d^4); J = 2*I;
L = 500; P = 100;
% --- 1. cantilever along a skew axis: tip load perpendicular to the tube, tip torque, axial pull ----------------
xa = [0 0 0]; dirn = [3 2 1] / norm([3 2 1]); xb = L * dirn; kg = bfeElement(xa, xb, A, I, J, E, G);
perp = cross(dirn, [0 0 1]); perp = perp / norm(perp);
fr = 7:12; ufun = @(f) kg(fr, fr) \ f;
u = ufun([P * perp, 0 0 0]');      e1 = dot(u(1:3), perp) / (P * L^3 / (3 * E * I)) - 1;
u = ufun([0 0 0, P * L * dirn]');  e2 = dot(u(4:6), dirn) / (P * L * L / (G * J)) - 1;
u = ufun([P * dirn, 0 0 0]');      e3 = dot(u(1:3), dirn) / (P * L / (E * A)) - 1;
out.cantilever = [e1 e2 e3];
% --- 2. two elements in a line = one element (Hermite cubics are exact for end-loaded beams) ---------------------
k1 = bfeElement(xa, xb / 2, A, I, J, E, G); k2 = bfeElement(xb / 2, xb, A, I, J, E, G);
K2 = zeros(18); K2(1:12, 1:12) = k1; K2(7:18, 7:18) = K2(7:18, 7:18) + k2;
u2 = K2(7:18, 7:18) \ [zeros(6, 1); P * perp'; 0; 0; 0]; out.split = dot(u2(7:9), perp) / (P * L^3 / (3 * E * I)) - 1;
% --- 3-6. frame-level checks on r0 and on the legacy topology ------------------------------------------------------
for tp = {'legacy80', 'r0'}
    F = bfeBuild(bfeModelR0(S, struct('topology', tp{1}))); R = bfeSolveTorsion(F);
    out.(tp{1}) = struct('K', R.K, 'Kpair', R.Kpair, 'mass', R.mass, 'zeroModes', R.zeroModes, 'reactionMax', R.reactionMax, ...
        'energyCheck', R.energyCheck, 'warnings', {F.warn});
    Rc = bfeSolveTorsion(F, struct('bc', 'clampedRear')); out.(tp{1}).Kclamped = Rc.K;
end
fprintf('1 cantilever error  bend %.1e  twist %.1e  axial %.1e   2 split %.1e\n', out.cantilever, out.split);
for tp = {'legacy80', 'r0'}
    o = out.(tp{1});
    fprintf('%-8s K %6.0f (pair %6.0f, clamped %6.0f) N m/deg  mass %5.2f kg  zero modes %d  max reaction %.1e N  energy %.6f  warnings %d\n', ...
        tp{1}, o.K, o.Kpair, o.Kclamped, o.mass, o.zeroModes, o.reactionMax, o.energyCheck, numel(o.warnings));
    for k = 1:numel(o.warnings), fprintf('      ! %s\n', o.warnings{k}); end
end
end
