% c000: lap belt case with inertia relief (car free, as the 14 cases). Restore the workspace, shadow mhbStrengthX with extra nodal load cases, candidates.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); MH = fullfile(R0, 'runs', '_dev', 'mhb'); addpath(MH, '-begin');
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62; Ms = r62.Ms; IN = r62.I; carN = r62.car; I6 = load(fullfile(F2, 'r6_inputs.mat')); LC5 = I6.LC5; aeroO = I6.aeroO; so = struct('chain', true, 'Sy', 305, 'aero', aeroO, 'cases', LC5);
S3 = load(fullfile(MH, 'mhb_r6p3_FB108.mat')); R63 = S3.R63;
t = fileread(fullfile(MH, 'mhbStrength.m')); t = replace(t, 'function Q = mhbStrength(M, S, car, opts)', 'function Q = mhbStrengthX(M, S, car, opts)');
a = '[LC, mN, info] = frameLoadCasesFE(carL, FM, lo);'; assert(count(t, a) == 1);
b = ['if getf(opts, ''noDriver'', false), cmx = carL.mass.components; carL.mass.components = cmx(~contains({cmx.name}, ''river'')); end' newline a newline ...
     'if isfield(opts, ''extra'') && ~isempty(opts.extra), if getf(opts, ''extraOnly'', false), LC = LC([]); end, for kx = 1:numel(opts.extra), Fx = zeros(nN, 6); for jx = 1:size(opts.extra(kx).loads, 1), ix = id.(opts.extra(kx).loads{jx, 1}); Fx(ix, :) = Fx(ix, :) + opts.extra(kx).loads{jx, 2}; end, LC(end + 1) = struct(''name'', opts.extra(kx).name, ''F'', Fx, ''kind'', ''design''); end, end   % mhb: extra nodal load cases'];
t = replace(t, a, b); fid = fopen(fullfile(MH, 'mhbStrengthX.m'), 'w'); fwrite(fid, t); fclose(fid); rehash; disp(which('mhbStrengthX'));
cm = carN.mass.components; fprintf('mass components: '); for k = 1:numel(cm), fprintf('%s %.1f kg @ [%.0f %.0f %.0f]; ', cm(k).name, cm(k).m_kg, cm(k).x_mm, cm(k).y_mm, cm(k).z_mm); end, fprintf('\n');
% ---- candidates on r6.3 model B
M0 = R63{2}.M; n = M0.allNodes; rw = Ms.members(end, :); rw.mirror = {'y'}; rw.cls = {'strength'}; rw.tube = {'B'}; rw.note = {'lap belt node support (candidate)'};
p1 = n.F8; d1 = n.M1 - n.F8; p2 = n.FL1; d2 = n.M8 - n.FL1; st = [d1(:), -d2(:)] \ (p2 - p1)'; XN = p1 + st(1) * d1; XD = n.F8 + (800 - n.F8(1)) / d1(1) * d1; du = n.M8 - n.F8; XU = n.F8 + (800 - n.F8(1)) / du(1) * du;
fprintf('XN %s | XD %s | XU %s | FL1 %s\n', mat2str(round(XN, 3)), mat2str(round(XD, 3)), mat2str(round(XU, 3)), mat2str(round(n.FL1, 3)));
M1c = bfeSplit(M0, 'F8', 'M1', 'XN', XN); r = rw; r.a = {'FL1'}; r.b = {'XN'}; M1c.members = [M1c.members; r]; r.a = {'XN'}; r.b = {'M8'}; M1c.members = [M1c.members; r];
M2c = M0; r = rw; r.a = {'FL1'}; r.b = {'F8'}; M2c.members = [M2c.members; r];
M3c = M1c; r = rw; r.a = {'FL1'}; r.b = {'F8'}; M3c.members = [M3c.members; r];
M4c = bfeSplit(M0, 'F8', 'M1', 'XD', XD); M4c = bfeSplit(M4c, 'F8', 'M8', 'XU', XU); r = rw; r.a = {'FL1'}; r.b = {'XD'}; M4c.members = [M4c.members; r]; r.a = {'XD'}; r.b = {'XU'}; M4c.members = [M4c.members; r];
M5c = bfeSplit(M0, 'F8', 'M1', 'XN', XN); r = rw; r.a = {'FL1'}; r.b = {'XN'}; M5c.members = [M5c.members; r];
CV = {'C0 r6.3 as drafted', M0; 'C1 + FL1-XN-M8 (node XN where it crosses F8-M1)', M1c; 'C2 + FL1-F8', M2c; 'C3 + FL1-XN-M8 and FL1-F8', M3c; 'C4 + vertical strut FL1-XD-XU (to F8-M1 and F8-M8 at x 800)', M4c; 'C5 + FL1-XN only (strut to the SIS diagonal)', M5c};
hip = [721.1788 0 211.3666]; ang = [atand((hip(3) - 82.7) / (800 - hip(1))), 45, 65]; ex = struct('name', {}, 'loads', {});
for k = 1:3, dL = [-cosd(ang(k)) 0 sind(ang(k))]; ex(k).name = sprintf('lap belts 13 kN each at FL1 / FL1_, %.1f deg', ang(k)); ex(k).loads = {'FL1', [13000 * dL 0 0 0]; 'FL1_', [13000 * dL 0 0 0]}; end
resC = cell(size(CV, 1), 1); kgB = 7.85e-3 * pi / 4 * (31.75^2 - (31.75 - 2 * 1.2446)^2);
for v = 1:size(CV, 1)
    M = CV{v, 2}; F = bfeBuild(M); T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn));
    Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); gt = Q.gtable; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}); [~, lb] = ismember(gt.member, Q.table.member); buck = Q.table.buckling(lb);
    fprintf('\n=== %s: added tube %.3f kg | K %.1f, engine out %.1f | 14 cases: FAIL %d, gusset members %d, hot ends %d, worst U_STATIC %.3f, worst U_BUCKLING %.3f | warnings %d\n', CV{v, 1}, Q.massTube - R63{2}.Q.massTube, T.K, Tn.K, nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)), max(buck(~isP)), numel(F.warn));
    for j = 1:numel(F.warn), if ~contains(F.warn{j}, 'E'), fprintf('   warn: %s\n', F.warn{j}); end, end
    for nd = 0:1
        sx = so; sx.extra = ex; sx.extraOnly = true; sx.noDriver = logical(nd);
        try, QX = bfeGussetCredit(mhbStrengthX(M, IN.S, carN, sx)); catch err, fprintf('   noDriver %d failed: %s\n', nd, err.message); continue, end
        uE = max(QX.utilEnd, [], 2) / 1.15; uT = QX.utilTip / 1.15; bu = QX.butil / 2; isPx = ismember(QX.role, {'engine'}) | ismember(QX.gtable.tube, {'LNK', 'LNKB', 'ENG'}); uE(repmat(isPx, 1, 1, size(uE, 3))) = 0; uT(isPx, :) = 0; bu(isPx, :) = 0; uE = squeeze(uE);
        fprintf('   driver mass in the inertia relief: %d | residual %.1e | per case (58.5 / 45 / 65 deg): worst sigma/305 at a node %s, with 80 mm gussets %s, worst buckling (SF 1) %s\n', ~nd, max(QX.residualRel), mat2str(round(max(uE, [], 1), 2)), mat2str(round(max(uT, [], 1), 2)), mat2str(round(max(bu, [], 1), 2)));
        [~, o] = sort(uE(:, 1), 'descend'); fprintf('      58.5 deg, top members (sigma/305 node, gusset tip; N kN, M N m): ');
        for j = o(1:8)', fprintf('%s %.2f %.2f (%.1f, %.0f); ', QX.lab{j}, uE(j, 1), uT(j, 1), QX.R.tension(j, 1) / 1e3, QX.R.bending(j, 1) / 1e3); end, fprintf('\n');
        q = find(ismember(QX.lab, {'FL1-XN', 'XN-M8', 'FL1-F8', 'FL1-XD', 'XD-XU', 'FL1-FL1_', 'F1-FL1', 'FL1-FL2', 'FL2-M1'})); fprintf('      rail and new members: '); for j = q', fprintf('%s node %.2f tip %.2f buckl %.2f N %.1f kN; ', QX.lab{j}, max(uE(j, :)), max(uT(j, :)), max(bu(j, :)), QX.R.tension(j, 1) / 1e3); end, fprintf('\n');
        resC{v}.(sprintf('X%d', nd)) = struct('uE', uE, 'uT', uT, 'bu', bu, 'lab', {QX.lab});
    end
    resC{v}.name = CV{v, 1}; resC{v}.M = M; resC{v}.Q = Q; resC{v}.K = T.K; resC{v}.Kn = Tn.K; resC{v}.buck = buck;
end
save(fullfile(MH, 'mhb_r6p3_lapbelt.mat'), 'resC', 'CV', 'ex', 'XN', 'XD', 'XU');
