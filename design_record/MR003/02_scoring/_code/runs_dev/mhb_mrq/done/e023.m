% e023: rear wing lower fixing moved 51 mm up the PM-PT post (more_parts_cad r0). Final r6.3b (pinned front bosses), split PM-PT at PW and move the RW load point from PM to PW.
W3 = struct(); W3.MH = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb'; L = load(fullfile(W3.MH, 'final', 'r6p3b_final.mat')); F6 = L.F6; M = F6.M;
r62 = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p2_final.mat'), 'r62'); I6 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6_inputs.mat');
fprintf('aeroO.RW: %s\n', jsonencode(I6.aeroO.RW)); xPM = M.allNodes.PM; xPT = M.allNodes.PT; u = (xPT - xPM) / norm(xPT - xPM); xPW = xPM + 51 * u / max(u(3), 1e-6) * u(3); xPW = xPM + (51 / u(3)) * u;
fprintf('PM %s PT %s -> PW %s (51 mm higher in Z)\n', mat2str(xPM, 6), mat2str(xPT, 6), mat2str(xPW, 6));
Mw = bfeSplit(M, 'PM', 'PT', 'PW', xPW); F = bfeBuild(Mw); aw = I6.aeroO; k = find(strcmp(aw.RW(1:2:end), 'PM')) * 2 - 1; aw.RW{k} = 'PW'; aw.RW{k + 1} = [aw.RW{k + 1}(1:2) xPW(3)];
rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}, e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); end %#ok<SAGROW>
e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel = [rel struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)})];
so = struct('chain', true, 'Sy', 305, 'aero', aw, 'cases', I6.LC5, 'rackNode', 'RS', 'rel', rel); Q = bfeGussetCredit(mhbStrength(Mw, r62.I.S, r62.car, so)); Q0 = F6.P.Q;
nm = {'PM-PW', 'PW-PT', 'PM_-PW_', 'PW_-PT_', 'PB-PM', 'CU-PM', 'PM-DHa', 'DHb-PM_', 'PB_-PM_', 'CU_-PM_'};
for j = 1:numel(nm), a = find(strcmp(Q.gtable.member, nm{j}), 1); b = find(strcmp(Q0.gtable.member, strrep(strrep(nm{j}, 'PW-', 'PM-'), '-PW', '-PT'))); if isempty(a), continue, end
    u0 = NaN; if ~isempty(b), u0 = Q0.gtable.utilG(b(1)); end; fprintf('%-9s util %.3f (before, as PM-PT / neighbour: %.3f) %s hot %d\n', nm{j}, Q.gtable.utilG(a), u0, Q.gtable.status{a}, Q.gtable.hotEnds(a)); end
j = find(strcmp(Q0.gtable.member, 'PM-PT')); fprintf('PM-PT before %.3f %s\n', Q0.gtable.utilG(j), Q0.gtable.status{j});
isT = ~ismember(Q.gtable.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'}); fprintf('frame: FAIL %d, worst %.3f, hot ends %d (before %d)\n', nnz(strcmp(Q.gtable.status, 'FAIL') & isT), max(Q.gtable.utilG(isT)), sum(Q.gtable.hotEnds(strcmp(Q.gtable.status, 'gusset') & isT)), F6.P.hot);
