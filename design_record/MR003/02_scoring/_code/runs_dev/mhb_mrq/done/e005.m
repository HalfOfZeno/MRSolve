% e005 (task 2, replaces e002 / e004): r6.3b engine mount forces at the six bosses, 14 cases; struts / stubs / plate legs; rigid-engine sensitivity
S2 = struct(); S2.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; S2.MH = fullfile(S2.R0, 'runs', '_dev', 'mhb'); S2.F2 = fullfile(S2.R0, 'runs', '_dev', 'frame2'); addpath(S2.MH, '-begin'); rehash;
S2.L = load(fullfile(S2.MH, 'mhb_r6p3b_light1.mat'), 'Mb', 'E0', 'ref'); S2.r62 = getfield(load(fullfile(S2.F2, 'r6p2_final.mat')), 'r62'); S2.I6 = load(fullfile(S2.F2, 'r6_inputs.mat'));
S2.IN = S2.r62.I; S2.car = S2.r62.car; S2.LC5 = S2.I6.LC5; S2.so0 = struct('chain', true, 'Sy', 305, 'aero', S2.I6.aeroO);
S2.boss = {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb'}; F0 = bfeBuild(S2.L.Mb); S2.XB = zeros(6, 3); for b = 1:6, S2.XB(b, :) = F0.X(strcmp(F0.names, S2.boss{b}), :); end
Q = S2.L.E0.Q; nC = numel(Q.cases); S2.fac = 1.5 * strcmp(Q.kind(:), 'ggv') + 1.15 * strcmp(Q.kind(:), 'design'); S2.res = struct();
for pass = 1:3
    if pass >= 2
        Mf = S2.L.Mb; Mf.tubes.ENGs = [40 3] * (pass == 2) + [25 2] * (pass == 3); Mf.members.tube(strcmp(Mf.members.tube, 'ENG')) = {'ENGs'}; s = S2.so0; s.cases = S2.LC5;
        try, Q = bfeGussetCredit(bfeStrength(Mf, S2.IN.S, S2.car, s)); Fx = bfeBuild(Mf); T1 = mhbTorsion(Fx); S2.res(pass).K = T1.K; fprintf('\nsoft crankcase ENGs %s: K %.1f N m/deg (rigid %.1f, none %.1f); worst frame util %.3f\n', mat2str(Mf.tubes.ENGs), T1.K, S2.L.E0.K, S2.L.E0.Kn, max(Q.gtable.utilG(~ismember(Q.gtable.tube, {'ENG', 'ENGs', 'LNK', 'LNKB'}))));
        catch err, fprintf('soft engine run not possible: %s\n', strtok(err.message, newline)); break, end
    end
    EF = Q.R.elForce; out = struct(); jB = zeros(6, 1); for b = 1:6, jB(b) = find(vecnorm(Q.X - S2.XB(b, :), 2, 2) < 1e-6, 1); end
    for b = 1:6
        jb = jB(b); Fb = zeros(nC, 3); Mb_ = zeros(nC, 3); els = {};
        for e = find(any(Q.E == jb, 2))'
            if startsWith(Q.lab{e}, 'ENGINE') || all(ismember(Q.E(e, :), jB)), continue, end
            xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); rf = [0 0 1]; if abs(dot(ex, rf)) > 0.9, rf = [0 1 0]; end
            ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; k0 = 0; if Q.E(e, 2) == jb, k0 = 6; end
            Fe = zeros(nC, 3); for c = 1:nC, Fe(c, :) = (lam' * reshape(EF(e, k0 + (1:3), c), 3, 1))'; Mb_(c, :) = Mb_(c, :) + (lam' * reshape(EF(e, k0 + (4:6), c), 3, 1))' / 1e3; end
            Fb = Fb + Fe; els{end + 1} = Q.lab{e}; out.el.(matlab.lang.makeValidName([S2.boss{b} '_' Q.lab{e}])) = struct('F', Fe, 'N', squeeze(EF(e, 7, :)), 'lab', Q.lab{e}, 'L', norm(xb - xa)); %#ok<SAGROW>
        end
        out.F.(S2.boss{b}) = Fb; out.M.(S2.boss{b}) = Mb_; out.els.(S2.boss{b}) = els;
    end
    S2.res(pass).out = out; S2.res(pass).cases = Q.cases; S2.res(pass).kind = Q.kind;
    fprintf('\n==== pass %d: force from the engine on the frame at each boss (N, car axes X rearward Y left Z up), raw suite load; design = x factor. Frame-side elements: ', pass);
    for b = 1:6, fprintf('%s: %s; ', S2.boss{b}, strjoin(out.els.(S2.boss{b}), ', ')); end, fprintf('\n');
    if pass == 1
        for c = 1:nC, fprintf('%-2d %-34.34s', c, Q.cases{c}); for b = 1:6, f = out.F.(S2.boss{b})(c, :); fprintf('| %5.0f %5.0f %5.0f %5.0f ', f, norm(f)); end, fprintf('x%.2f\n', S2.fac(c)); end
    end
    A = zeros(nC, 6); for b = 1:6, A(:, b) = vecnorm(out.F.(S2.boss{b}), 2, 2) .* S2.fac; end; S2.res(pass).A = A;
    fprintf('design |F| envelope: '); for b = 1:6, [m, ic] = max(A(:, b)); fprintf('%s %.0f (case %d); ', S2.boss{b}, m, ic); end, fprintf('\n');
    fprintf('moment at boss |M| max N m (raw): '); for b = 1:6, fprintf('%s %.1f; ', S2.boss{b}, max(vecnorm(out.M.(S2.boss{b}), 2, 2))); end, fprintf('\n');
    shr = A ./ mean(A, 2); [~, im] = max(A, [], 2); fprintf('per case max/mean: %s\nper case most-loaded: %s\n', num2str(max(shr, [], 2)', '%.2f '), strjoin(S2.boss(im), ' '));
    fprintf('envelope max/mean (6 envelopes): %.2f; sum of |F| design per case: %s\n', max(max(A)) / mean(max(A)), num2str(sum(A, 2)', '%.0f '));
    Fs = zeros(nC, 3); for b = 1:6, Fs = Fs + out.F.(S2.boss{b}); end, fprintf('|vector sum over bosses| raw per case: %s\n', num2str(vecnorm(Fs, 2, 2)', '%.0f '));
    fn = fieldnames(out.el); fprintf('frame-side elements, end axial N (raw, + tension) min/max: '); for k = 1:numel(fn), Nn = out.el.(fn{k}).N; fprintf('%s %+.0f/%+.0f; ', fn{k}, min(Nn), max(Nn)); end, fprintf('\n');
end
save(fullfile(S2.MH, 'mhb_e005_engine_mounts.mat'), 'S2');
