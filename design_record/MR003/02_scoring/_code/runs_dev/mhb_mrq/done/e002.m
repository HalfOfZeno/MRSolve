% e002 (task 2): r6.3b engine mount forces at the six bosses, 14 cases; struts / stubs / plate legs; rigid-engine sensitivity
S2 = struct(); S2.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; S2.MH = fullfile(S2.R0, 'runs', '_dev', 'mhb'); S2.F2 = fullfile(S2.R0, 'runs', '_dev', 'frame2'); addpath(S2.MH, '-begin'); rehash;
S2.L = load(fullfile(S2.MH, 'mhb_r6p3b_light1.mat'), 'Mb', 'E0', 'ref'); S2.r62 = getfield(load(fullfile(S2.F2, 'r6p2_final.mat')), 'r62'); S2.I6 = load(fullfile(S2.F2, 'r6_inputs.mat'));
S2.IN = S2.r62.I; S2.car = S2.r62.car; S2.LC5 = S2.I6.LC5; S2.so0 = struct('chain', true, 'Sy', 305, 'aero', S2.I6.aeroO);
tb = S2.L.Mb.tubes; disp(tb(ismember(tb{:, 1}, {'ENG', 'LNK', 'LNKB', 'C', 'B'}), :));
S2.boss = {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb'};
S2.fn = @(Q) local_unused(); %#ok<NASGU>
% boss force = sum over the non-engine elements at the boss of the force the boss applies to them (global) = force engine -> frame
S2.bf = @(Q, nm) [];
Q = S2.L.E0.Q; nC = numel(Q.cases); S2.fac = 1.5 * strcmp(Q.kind(:), 'ggv') + 1.15 * strcmp(Q.kind(:), 'design');
nmX = @(Q, i) i; F0 = bfeBuild(S2.L.Mb); nodeOf = @(Q, j) F0.names{find(vecnorm(F0.X - Q.X(j, :), 2, 2) < 1e-6, 1)};
S2.res = struct();
for pass = 1:2
    if pass == 2
        % rigid-engine sensitivity: ENG section stiffness / 20 (A, I, J), same everything else
        Mf = S2.L.Mb; r = strcmp(Mf.tubes{:, 1}, 'ENG'); vn = Mf.tubes.Properties.VariableNames; fprintf('ENG row before: %s\n', strjoin(string(table2cell(Mf.tubes(r, :))), ' '));
        s = S2.so0; s.cases = S2.LC5; s.Iscale = 1; Mf.members.tube(strcmp(Mf.members.tube, 'ENG')) = {'ENGs'}; rw = Mf.tubes(r, :); rw{1, 1} = {'ENGs'};
        for v = intersect(vn, {'A', 'I', 'J', 'E'}), rw.(v{1}) = rw.(v{1}) / 20; end, Mf.tubes = [Mf.tubes; rw];
        try, Q = bfeGussetCredit(bfeStrength(Mf, S2.IN.S, S2.car, s)); Fx = bfeBuild(Mf); fprintf('soft engine: built, ENG elements %d\n', nnz(strcmp(Fx.tube, 'ENGs'))); T1 = mhbTorsion(Fx); fprintf('soft engine K %.1f N m/deg (rigid %.1f)\n', T1.K, S2.L.E0.K);
        catch err, fprintf('soft engine run not possible: %s\n', strtok(err.message, newline)); break, end
    end
    isE = Q.R.isEngine(:); EF = Q.R.elForce; out = struct();
    for b = 1:numel(S2.boss)
        jb = find(vecnorm(Q.X - F0.X(strcmp(F0.names, S2.boss{b}), :), 2, 2) < 1e-6, 1); Fb = zeros(nC, 3); Mb_ = zeros(nC, 3); els = {};
        for e = find(any(Q.E == jb, 2) & ~isE)'
            xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); rf = [0 0 1]; if abs(dot(ex, rf)) > 0.9, rf = [0 1 0]; end
            ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; k0 = 0; if Q.E(e, 2) == jb, k0 = 6; end
            Fe = zeros(nC, 3); for c = 1:nC, Fe(c, :) = (lam' * squeeze(EF(e, k0 + (1:3), c))')'; Mb_(c, :) = Mb_(c, :) + (lam' * squeeze(EF(e, k0 + (4:6), c))')' / 1e3; end
            Fb = Fb + Fe; els{end + 1} = Q.lab{e}; out.el.(matlab.lang.makeValidName([S2.boss{b} '_' Q.lab{e}])) = struct('F', Fe, 'N', squeeze(EF(e, 7, :)), 'lab', Q.lab{e}); %#ok<SAGROW>
        end
        out.F.(S2.boss{b}) = Fb; out.M.(S2.boss{b}) = Mb_; out.els.(S2.boss{b}) = els;
    end
    S2.res(pass).out = out; S2.res(pass).cases = Q.cases; S2.res(pass).kind = Q.kind;
    fprintf('\n==== pass %d (%s engine): force from the engine on the frame at each boss (N, car axes), raw suite load; |F| x factor = design\n', pass, char("rigid" * (pass == 1) + "soft " * (pass == 2)));
    fprintf('%-3s %-40s', '#', 'case'); for b = 1:6, fprintf('| %-27s', S2.boss{b}); end, fprintf('\n');
    for c = 1:nC, fprintf('%-3d %-40.40s', c, Q.cases{c}); for b = 1:6, f = out.F.(S2.boss{b})(c, :); fprintf('| %6.0f %6.0f %6.0f %5.0f', f, norm(f)); end, fprintf(' x%.2f\n', S2.fac(c)); end
    A = zeros(nC, 6); for b = 1:6, A(:, b) = vecnorm(out.F.(S2.boss{b}), 2, 2) .* S2.fac; end
    fprintf('design |F| envelope: '); for b = 1:6, [m, ic] = max(A(:, b)); fprintf('%s %.0f (case %d); ', S2.boss{b}, m, ic); end, fprintf('\n');
    fprintf('moment at boss |M| max N m (raw): '); for b = 1:6, fprintf('%s %.1f; ', S2.boss{b}, max(vecnorm(out.M.(S2.boss{b}), 2, 2))); end, fprintf('\n');
    shr = A ./ mean(A, 2); fprintf('per case max/mean: %s\n', num2str(max(shr, [], 2)', '%.2f ')); [~, im] = max(A, [], 2); fprintf('per case most-loaded boss: %s\n', strjoin(S2.boss(im), ' '));
    fprintf('envelope max/mean (of the 6 envelopes): %.2f\n', max(max(A)) / mean(max(A)));
    Fs = zeros(nC, 3); for b = 1:6, Fs = Fs + out.F.(S2.boss{b}); end, fprintf('sum over bosses (N) per case |sum|: %s\n', num2str(vecnorm(Fs, 2, 2)', '%.0f '));
    fn = fieldnames(out.el); fprintf('frame-side element axial N2 (raw, N; + tension) envelope: '); for k = 1:numel(fn), Nn = out.el.(fn{k}).N; fprintf('%s %+.0f/%+.0f; ', fn{k}, min(Nn), max(Nn)); end, fprintf('\n');
end
fprintf('torsion K rigid %.1f / no engine %.1f\n', S2.L.E0.K, S2.L.E0.Kn);
save(fullfile(S2.MH, 'mhb_e002_engine_mounts.mat'), 'S2');
