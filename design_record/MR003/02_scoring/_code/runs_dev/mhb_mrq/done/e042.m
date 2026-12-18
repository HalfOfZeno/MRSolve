% e042: V2 of the aero mounts job again, only to list WHERE the hot ends are (pass criterion "no new hot end at PM / CU / BB"); V1 listed alongside. Writes nothing.
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\amr', '-begin'); rehash path; fprintf('aeroMountLoads: %s\n', which('aeroMountLoads'));
L = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\final\r6p3b_final.mat'); F6 = L.F6; M0 = F6.M; r62 = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p2_final.mat'), 'r62'); I6 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6_inputs.mat');
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)); HL = struct();
for v = 1:2
    M = M0; aw = I6.aeroO; aw.c = [-574.6 170.3 1775.1 902.5];
    if v == 2, M.members = M.members(~isPair(M, 'PM', 'PT') & ~isPair(M, 'PM_', 'PT_'), :); aw.RW = {'PM', [1702 255 401], 'PM', [1742 255 401]}; aw.FW = {'BB', [-573.5 191.1 151.75], 'BB', [-556 191.1 151.75]}; if isfield(M.allNodes, 'PT'), M.allNodes = rmfield(M.allNodes, {'PT', 'PT_'}); end, end
    F = bfeBuild(M); rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
    for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}, e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); end %#ok<SAGROW>
    e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel = [rel struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)})];
    so = struct('chain', true, 'Sy', 305, 'aero', aw, 'cases', I6.LC5, 'rackNode', 'RS', 'rel', rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, r62.car, so));
    gt = Q.gtable; isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'}); ue = max(Q.utilEnd, [], 3); H = {};
    for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H{end + 1} = sprintf('%s@%s %.2f', Q.lab{e}, F.names{ni}, ue(e, en)); end, end, end %#ok<SAGROW>
    fprintf('V%d hot ends (%d): %s\n', v, numel(H), strjoin(H, '; ')); HL.(sprintf('V%d', v)) = H;
end
rmpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\amr'); rehash path;
H0 = F6.P.H; fprintf('V0 (issued) hot ends (%d): %s\n', size(H0, 1), strjoin(cellfun(@(a, b, c) sprintf('%s@%s %.2f', a, b, c), H0(:, 1), H0(:, 2), H0(:, 3), 'UniformOutput', false)', '; '));
