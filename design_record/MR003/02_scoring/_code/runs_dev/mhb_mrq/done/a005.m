% shadow copies with end releases: mhbFrameFE (frame2/frameFE), mhbTorsion (structure/bfe/bfeSolveTorsion), mhbStrength (frame2/bfeStrength)
t = fileread(fullfile(F2, 'frameFE.m')); n0 = strlength(t);
t = replace(t, 'function R = frameFE(FM, sec, LC, opts)', 'function R = mhbFrameFE(FM, sec, LC, opts)');
a = '    kg = Rt'' * k * Rt; [a, b] = ndgrid(dofs, dofs);'; assert(count(t, a) == 1);
t = replace(t, a, ['    if isfield(opts, ''release'') && numel(opts.release) >= e && ~isempty(opts.release{e}), Cr = opts.release{e}; k = k - k * Cr * ((Cr'' * k * Cr) \ (Cr'' * k)); k = (k + k'') / 2; end   % mhb: end release by static condensation' newline a]);
fid = fopen(fullfile(MH, 'mhbFrameFE.m'), 'w'); fwrite(fid, t); fclose(fid); fprintf('mhbFrameFE %d -> %d chars\n', n0, strlength(t));
t = fileread(fullfile(R0, 'structure', 'bfe', 'bfeSolveTorsion.m')); n0 = strlength(t);
t = replace(t, 'function R = bfeSolveTorsion(F, opts)', 'function R = mhbTorsion(F, opts)');
a = '    dofs = [dofN(F.E(e,1)), dofN(F.E(e,2))]; [c, r] = meshgrid(dofs, dofs);'; assert(count(t, a) == 1);
t = replace(t, a, ['    if isfield(opts, ''release'') && numel(opts.release) >= e && ~isempty(opts.release{e}), Cr = opts.release{e}; kl{e} = kl{e} - kl{e} * Cr * ((Cr'' * kl{e} * Cr) \ (Cr'' * kl{e})); kl{e} = (kl{e} + kl{e}'') / 2; kg = Tr{e}'' * kl{e} * Tr{e}; end   % mhb: end release' newline a]);
fid = fopen(fullfile(MH, 'mhbTorsion.m'), 'w'); fwrite(fid, t); fclose(fid); fprintf('mhbTorsion %d -> %d chars\n', n0, strlength(t));
t = fileread(fullfile(F2, 'bfeStrength.m')); n0 = strlength(t);
t = replace(t, 'function Q = bfeStrength(M, S, car, opts)', 'function Q = mhbStrength(M, S, car, opts)');
a = 'R = frameFE(FM, sm, LC, struct(''nodeMass'', mN + mT, ''torsion'', false, ''Iscale'', getf(opts, ''Iscale'', 1)));'; assert(count(t, a) == 1);
t = replace(t, a, 'R = mhbFrameFE(FM, sm, LC, struct(''nodeMass'', mN + mT, ''torsion'', false, ''Iscale'', getf(opts, ''Iscale'', 1), ''release'', {mhbRelease(X, E, lab, getf(opts, ''rel'', []))}));   % mhb: end releases');
fid = fopen(fullfile(MH, 'mhbStrength.m'), 'w'); fwrite(fid, t); fclose(fid); fprintf('mhbStrength %d -> %d chars\n', n0, strlength(t));
rehash; fprintf('%s\n%s\n%s\n%s\n', which('mhbFrameFE'), which('mhbTorsion'), which('mhbStrength'), which('mhbRelease'));
% ---- baseline regression
I6 = load(fullfile(F2, 'r6_inputs.mat')); LC5 = I6.LC5; aeroO = I6.aeroO; so = struct('chain', true, 'Sy', 305, 'aero', aeroO, 'cases', LC5);
Ms = r62.Ms; IN = r62.I; carN = r62.car; disp(class(LC5)); try, disp(LC5); catch, end
Q0 = bfeGussetCredit(mhbStrength(Ms, IN.S, carN, so)); g0 = Q0.gtable; gr = r62.o.Q.gtable;
fprintf('baseline regression: max |utilG - stored| %.3g, max |util - stored| %.3g, status equal %d, nFail %d\n', max(abs(g0.utilG - gr.utilG)), max(abs(g0.util - gr.util)), isequal(g0.status, gr.status), Q0.nFail);
F = bfeBuild(Ms); T0 = mhbTorsion(F); Mn = Ms; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); Tn = mhbTorsion(Fn);
fprintf('K %.2f (stored %.2f), engine out %.2f (stored %.2f), zero modes %d / %d, warn %d\n', T0.K, r62.R.K, Tn.K, r62.Rn.K, T0.zeroModes, Tn.zeroModes, numel(F.warn));
fprintf('cases (%d):\n', numel(Q0.cases)); for c = 1:numel(Q0.cases), fprintf('  %2d %-8s %s\n', c, Q0.kind{c}, Q0.cases{c}); end
ib = find(ismember(Q0.lab, {'MB-CT', 'MB_-CT_'})); disp(Q0.lab(ib)'); disp(Q0.E(ib, :)); disp(Q0.X(Q0.E(ib(1), :), :));
disp(g0(ismember(g0.member, {'MB-CT', 'MB_-CT_', 'CT-M8', 'CT_-M8_', 'CT-CU', 'CT_-CU_', 'M3-MB', 'M3_-MB_', 'MB-MT', 'MB_-MT_', 'M8-M3', 'M8_-M3_'}), :));
disp(Q0.table(ismember(Q0.table.member, {'MB-CT', 'MB_-CT_'}), :));
