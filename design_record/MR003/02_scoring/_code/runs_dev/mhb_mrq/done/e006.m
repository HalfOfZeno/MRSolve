% e006 (task 2): r6.3b with the two front engine boss joints as pins (all rotations of M8_-EA, ME_-EA, M8-EB, ME-EB released at the boss); boss forces, K, worst util
S6 = struct(); S6.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; S6.MH = fullfile(S6.R0, 'runs', '_dev', 'mhb'); addpath(S6.MH, '-begin'); rehash;
S6.A = load(fullfile(S6.MH, 'mhb_e005_engine_mounts.mat')); S2 = S6.A.S2; Mb = S2.L.Mb; F = bfeBuild(Mb);
S6.rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}
    e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); en = 2 - startsWith(lb{1}, {'EA', 'EB'});
    S6.rel(end + 1) = struct('lab', lb{1}, 'end', en, 'type', 'ball', 'axis', []); S6.rel(end + 1) = struct('lab', lb{1}, 'end', en, 'type', 'hinge', 'axis', ax / norm(ax));
end
so = S2.so0; so.cases = S2.LC5; so.rel = S6.rel; Q = bfeGussetCredit(mhbStrength(Mb, S2.IN.S, S2.car, so)); Q0 = bfeGussetCredit(mhbStrength(Mb, S2.IN.S, S2.car, setfield(rmfield(so, 'rel'), 'cases', S2.LC5)));
T = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, S6.rel)})); S6.K = T.K;
isT = ~ismember(Q.gtable.tube, {'ENG', 'LNK', 'LNKB'}) & ~ismember(Q.role(:), {'engine', 'plate'}); S6.worst = max(Q.gtable.utilG(isT)); S6.nFail = nnz(strcmp(Q.gtable.status, 'FAIL') & isT); S6.hot = sum(Q.gtable.hotEnds(strcmp(Q.gtable.status, 'gusset') & isT));
d = abs(Q0.gtable.utilG - S2.L.E0.Q.gtable.utilG); fprintf('mhbStrength without releases = bfeStrength: max |util diff| %.2g\n', max(d(isT)));
fprintf('PINNED front bosses: K %.1f N m/deg (rigid joints %.1f); worst frame util %.3f; FAIL %d; hot ends %d (rigid %d)\n', S6.K, S2.L.E0.K, S6.worst, S6.nFail, S6.hot, S2.L.E0.hot);
[~, o] = sort(Q.gtable.utilG .* isT, 'descend'); fprintf('top util: '); for j = o(1:8)', fprintf('%s %.3f; ', Q.gtable.member{j}, Q.gtable.utilG(j)); end, fprintf('\n');
dU = Q.gtable.utilG - S2.L.E0.Q.gtable.utilG; [~, o] = sort(abs(dU) .* isT, 'descend'); fprintf('largest util change vs rigid joints: '); for j = o(1:8)', fprintf('%s %+.3f (%.3f); ', Q.gtable.member{j}, dU(j), Q.gtable.utilG(j)); end, fprintf('\n');
nC = numel(Q.cases); EF = Q.R.elForce; jB = zeros(6, 1); for b = 1:6, jB(b) = find(vecnorm(Q.X - S2.XB(b, :), 2, 2) < 1e-6, 1); end; out = struct();
for b = 1:6
    Fb = zeros(nC, 3); Mm = zeros(nC, 3);
    for e = find(any(Q.E == jB(b), 2))'
        if startsWith(Q.lab{e}, 'ENGINE') || all(ismember(Q.E(e, :), jB)), continue, end
        xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); rf = [0 0 1]; if abs(dot(ex, rf)) > 0.9, rf = [0 1 0]; end
        ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; k0 = 6 * (Q.E(e, 2) == jB(b));
        for c = 1:nC, Fb(c, :) = Fb(c, :) + (lam' * reshape(EF(e, k0 + (1:3), c), 3, 1))'; Mm(c, :) = Mm(c, :) + (lam' * reshape(EF(e, k0 + (4:6), c), 3, 1))' / 1e3; end
        out.N.(matlab.lang.makeValidName(Q.lab{e})) = squeeze(EF(e, 7, :));
    end
    out.F.(S2.boss{b}) = Fb; out.M.(S2.boss{b}) = Mm;
end
for c = 1:nC, fprintf('%-2d %-34.34s', c, Q.cases{c}); for b = 1:6, f = out.F.(S2.boss{b})(c, :); fprintf('| %5.0f %5.0f %5.0f %5.0f ', f, norm(f)); end, fprintf('x%.2f\n', S2.fac(c)); end
A = zeros(nC, 6); for b = 1:6, A(:, b) = vecnorm(out.F.(S2.boss{b}), 2, 2) .* S2.fac; end
fprintf('design |F| envelope: '); for b = 1:6, [m, ic] = max(A(:, b)); fprintf('%s %.0f (case %d); ', S2.boss{b}, m, ic); end, fprintf('\n');
fprintf('moment at boss |M| max N m (raw): '); for b = 1:6, fprintf('%s %.1f; ', S2.boss{b}, max(vecnorm(out.M.(S2.boss{b}), 2, 2))); end, fprintf('\n');
shr = A ./ mean(A, 2); [~, im] = max(A, [], 2); fprintf('per case max/mean: %s\nper case most-loaded: %s\nenvelope max/mean %.2f\n', num2str(max(shr, [], 2)', '%.2f '), strjoin(S2.boss(im), ' '), max(max(A)) / mean(max(A)));
fn = fieldnames(out.N); fprintf('frame-side element axial N (raw) min/max: '); for k = 1:numel(fn), fprintf('%s %+.0f/%+.0f; ', fn{k}, min(out.N.(fn{k})), max(out.N.(fn{k}))); end, fprintf('\n');
% engine out: worst-loaded members of the torsion test without the engine are not in the strength set (the engine carries its own inertia); report K only
S6.out = out; S6.A = A; S6.cases = Q.cases; S6.kind = Q.kind; S6.Q = Q; save(fullfile(S6.MH, 'mhb_e006_engine_pinned.mat'), 'S6');
