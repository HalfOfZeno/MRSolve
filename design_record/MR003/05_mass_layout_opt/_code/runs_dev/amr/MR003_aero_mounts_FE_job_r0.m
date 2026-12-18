% MR003_aero_mounts_FE_job_r0.m (20 Nov 2026; for the MATLAB queue, NOT run by the author) - aero mounts r0:
% rear-wing swan neck (posts PM-PT removed) and front-wing under-nose arms (loads on BB only), on the FINAL r6.3b frame.
% Same model and options as e021 / e023 (r6p3b_final.mat, pinned front engine bosses, rack housing link, 14 cases,
% 305 MPa / 1.5 recurring / 1.15 rare, gusset credit, buckling SF 2 K 0.8). SHADOW only: writes runs\_dev\amr\, edits no tracked file.
%
% WHY a shadowed aeroMountLoads: structure/aeroMountLoads.m line "b = [f(1); f(3); -myW];" balances the pitch moment with the
% wrong sign (force rows use forces ON THE FRAME, the moment row uses reactions ON THE WING). Rev B status shows it:
% PT Fx -310 (forward) / PM Fx +462 for a rearward drag acting 554 mm above PM; the consistent split is PT about +314 / PM -162.
% The post-root moment magnitude is the same either way, so PM-PT U is unaffected, but every node below the upper mount
% sees the couple reversed. This job runs V0 with the tracked function (regression), then V1-V3 with a corrected SHADOW copy.
%
% Variants:
%   V0  r6.3b as issued (tracked aeroMountLoads, issued aeroO)                         -> expect worst 0.918, PM-PT 0.607, 0 FAIL
%   V1  r6.3b, corrected aeroMountLoads, wing centres moved to the rev B CPs             -> the bug fix alone
%   V2  S1 (recommended): PM-PT / PM_-PT_ removed; RW on two clevis bolts on PM; FW (F1) on two arm bolts on BB
%   V3  S2 (alternative): PM-PT removed; RW split between PM (clevis) and CU (clevis); FW as V2
% Wing load LEVELS stay those of the issued aeroO (FW 1670 N, RW 1229 N at 30 m/s; rev B peaks are FW 1298 / RW 1258 N = +2.4 %).
W = struct(); W.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W.MH = fullfile(W.R0, 'runs', '_dev', 'mhb'); W.F2 = fullfile(W.R0, 'runs', '_dev', 'frame2');
W.OD = fullfile(W.R0, 'runs', '_dev', 'amr'); if ~isfolder(W.OD), mkdir(W.OD); end
addpath(W.MH, '-begin'); rehash;
L = load(fullfile(W.MH, 'final', 'r6p3b_final.mat')); F6 = L.F6; M0 = F6.M;
r62 = getfield(load(fullfile(W.F2, 'r6p2_final.mat')), 'r62'); I6 = load(fullfile(W.F2, 'r6_inputs.mat'));
fprintf('aeroO: %s\n', jsonencode(I6.aeroO));
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
% ---- releases exactly as e021 / e023 (front engine bosses pinned, rack housing pinned link)
mkRel = @(F) local_rel(F);
% ---- watch list
WL = {'PM-PT', 'PM_-PT_', 'PB-PM', 'PB_-PM_', 'CU-PM', 'CU_-PM_', 'PM-DHa', 'DHb-PM_', 'CT-CU', 'CT_-CU_', 'CL-CU', 'CL_-CU_', 'M8-CU', 'M8_-CU_', 'M1-CU', 'M1_-CU_', ...
      'DHa-DHb', 'DLa-DHa', 'DLb-DHb', 'BB-BT', 'BB_-BT_', 'BB-BB_', 'BT-BT_', 'BB-PL', 'BB_-PL_', 'BT-PL', 'BT_-PL_', 'BT-F8', 'BT_-F8_', 'BT-FB', 'BT_-FB_', 'BT-BX', 'BT_-BX_'};
RES = struct('tag', {}, 'worst', {}, 'nFail', {}, 'hot', {}, 'K', {}, 'Kn', {}, 'tubeKg', {}, 'U', {});
for v = 0:3
    M = M0; aw = I6.aeroO; tg = '';
    if v >= 1
        if v == 1
            % corrected copy of the suite function on the path ahead of structure/ (shadow; tracked file untouched)
            t = fileread(fullfile(W.R0, 'structure', 'aeroMountLoads.m')); a = 'b = [f(1); f(3); -myW];'; assert(count(t, a) == 1, 'aeroMountLoads text changed: check the fix by hand');
            t = replace(t, a, 'b = [f(1); f(3); myW];   % amr r0 SHADOW FIX: moment of the mount forces ON THE FRAME = moment of the wing load');
            fid = fopen(fullfile(W.OD, 'aeroMountLoads.m'), 'w'); fwrite(fid, t); fclose(fid); addpath(W.OD, '-begin'); rehash;
            fprintf('aeroMountLoads now: %s\n', which('aeroMountLoads')); assert(contains(which('aeroMountLoads'), W.OD));
        end
        aw.c = [-574.6 170.3 1775.1 902.5];             % rev B static CPs (MR003_aero_hardpoints_revB.csv AERO_CP rows), half-span plane of the mounts
    end
    switch v
        case 0, tg = 'V0 r6.3b issued (tracked aeroMountLoads)';
        case 1, tg = 'V1 r6.3b, corrected aeroMountLoads, rev B CPs';
        case 2, tg = 'V2 S1 swan neck on PM + F1 arms on BB';
            M.members = M.members(~isPair(M, 'PM', 'PT') & ~isPair(M, 'PM_', 'PT_'), :);
            aw.RW = {'PM', [1702 255 401], 'PM', [1742 255 401]};          % S1 clevis bolts (MR003_RW_swanneck_S1.step, RW_bolt_PM0/1_L)
            aw.FW = {'BB', [-573.5 191.1 151.75], 'BB', [-556 191.1 151.75]}; % F1 tab bolts (MR003_FW_mount_F1.step); rear hole slotted in X in the part
        case 3, tg = 'V3 S2 swan neck on PM + CU, F1 arms on BB';
            M.members = M.members(~isPair(M, 'PM', 'PT') & ~isPair(M, 'PM_', 'PT_'), :);
            aw.RW = {'PM', [1722 255 404], 'CU', [1413 255 356]};
            aw.FW = {'BB', [-573.5 191.1 151.75], 'BB', [-556 191.1 151.75]};
    end
    if v >= 2   % drop the orphan PT nodes if the model keeps a node list
        for nn = {'PT', 'PT_'}, if isfield(M, 'allNodes') && isstruct(M.allNodes) && isfield(M.allNodes, nn{1}), M.allNodes = rmfield(M.allNodes, nn{1}); end, end
    end
    F = bfeBuild(M); fprintf('\n=== %s: elements %d; PT present %d\n', tg, size(F.E, 1), any(strcmp(F.names, 'PT')));
    rel = mkRel(F);
    so = struct('chain', true, 'Sy', 305, 'aero', aw, 'cases', I6.LC5, 'rackNode', 'RS', 'rel', rel);
    Q = bfeGussetCredit(mhbStrength(M, r62.I.S, r62.car, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rel)}));
    Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); rn = rel(strcmp({rel.lab}, 'RS-RS_')); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rn)}));
    gt = Q.gtable; isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
    q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); tubeKg = sum(7.85e-6 * F.A(q) .* F.L(q));
    hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
    fprintf('%s: FAIL %d | worst U %.3f | hot ends %d | K %.1f / %.1f N m/deg (engine in / out) | non-hoop tube kg %.3f\n', tg, nf, max(gt.utilG(isT)), hot, T1.K, T2.K, tubeKg);
    U = struct();
    for j = 1:numel(WL), a = find(strcmp(gt.member, WL{j}), 1); if isempty(a), continue, end; U.(matlab.lang.makeValidName(WL{j})) = gt.utilG(a); fprintf('  %-9s U %.3f %s hot %d\n', WL{j}, gt.utilG(a), gt.status{a}, gt.hotEnds(a)); end
    % wing mount node loads actually applied (case 1, the 30 m/s lateral case): print the six-component load at PM, CU, BB, BT, PT
    try   % mhb queue: guarded (the load field name of Q.LC is not checked in the job)
    for nn = {'PM', 'PM_', 'CU', 'CU_', 'BB', 'BB_', 'BT', 'BT_', 'PT', 'PT_'}
          k = find(strcmp(F.names, nn{1}), 1); if isempty(k), continue, end; fprintf('  load case 1 at %-4s %s\n', nn{1}, mat2str(round(Q.LC(1).F(k, :)), 6)); end
    catch eL, fprintf('  node loads not printed: %s\n', eL.message); end
    RES(end + 1) = struct('tag', tg, 'worst', max(gt.utilG(isT)), 'nFail', nf, 'hot', hot, 'K', T1.K, 'Kn', T2.K, 'tubeKg', tubeKg, 'U', U); %#ok<SAGROW>
end
rmpath(W.OD); rehash;
save(fullfile(W.OD, 'amr_r0_fe.mat'), 'RES');
fid = fopen(fullfile(W.OD, 'amr_r0_fe_summary.txt'), 'w'); for r = RES, fprintf(fid, '%s | FAIL %d | worst %.3f | hot %d | K %.1f / %.1f | tube kg %.3f\n', r.tag, r.nFail, r.worst, r.hot, r.K, r.Kn, r.tubeKg); end; fclose(fid);
type(fullfile(W.OD, 'amr_r0_fe_summary.txt'));

function rel = local_rel(F)
rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}
    e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :);
    rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); %#ok<AGROW>
end
e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :);
rel = [rel struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)})];
end
