% rr5_fe.m (21 Nov 2026, SHADOW runs/_dev/rearact5) - RR5 frame / host FE: r6.3e FINAL frame with the RR5b rear rocker / damper / pushrod points
% (hpRear from the RR5b seed corner) against r6.3e FINAL (R05B centred), same FE as mhbR63e2.m (job e062: bfeBuild, mhbStrength Sy 305, gusset credit,
% torsion). Nothing in frame2/ is re-saved. Prints host-tube utilisations, FAIL count, hot ends, and the RBCP / RDCP pickup forces for the hand checks.
% The bridge plate BP-PM itself is not in the beam FE (RBCP loads go to node PM as in every frame run): plate / welds by hand check in the tab pack.
D3 = struct(); D3.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(D3.R0); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
R5 = fullfile(D3.R0, 'runs', '_dev', 'rearact5');  
E = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e');
r62 = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62');
if ~exist('RR5_FILE', 'var'), RR5_FILE = 'RR5b_seed.mat'; end; Z = load(fullfile(R5, RR5_FILE)); RR5_TAG = strrep(RR5_FILE, '_seed.mat', ''); c5 = Z.rr5_sd.c; fid = fopen(fullfile(R5, [RR5_TAG '_fe_report.txt']), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; say('FE on %s (seed worst row %.3f)\n', RR5_FILE, Z.rr5_sd.gm); hp5 = E.car.geometry.hpRear;
u = (c5.rocker.p2 - c5.rocker.p1) / norm(c5.rocker.p2 - c5.rocker.p1); hp5.bellcrank.pivot = (c5.rocker.p1 + c5.rocker.p2) / 2; hp5.bellcrank.axisDir = u; hp5.bellcrank.halfSpan = norm(c5.rocker.p2 - c5.rocker.p1) / 2;
hp5.bellcrank.pushrodArmPoint0 = c5.rocker.pushrod; hp5.bellcrank.damperArmPoint0 = c5.rocker.damper; hp5.damper.chassisPoint = c5.damper.chassis; hp5.pushrod.inboardOnArm = c5.pushrod.outer;
say('RR5b points (left): pivot %s axis %s halfSpan %.2f | RP %s RD %s | eye %s | rod outer %s\n', mat2str(hp5.bellcrank.pivot, 6), mat2str(u, 4), hp5.bellcrank.halfSpan, mat2str(c5.rocker.pushrod, 6), mat2str(c5.rocker.damper, 6), mat2str(c5.damper.chassis, 6), mat2str(c5.pushrod.outer, 6));
carX = E.car; carX.geometry.hpRear = hp5;
M = E.Ms; LCn = E.cases; res = struct(); tg = {'r6.3e FINAL (R05B centred)', 'r6.3e + RR5b rear actuation'}; cars = {E.car, carX};
hosts = {'PB-PM', 'PB_-PM_', 'CU-PM', 'CU_-PM_', 'PM-DHa', 'DHb-PM_', 'PM-PT', 'PM_-PT_', 'PB-DLa', 'DLb-PB_', 'CL-PB', 'CL_-PB_', 'DLa-DHb'};
for v = 1:2
    F = bfeBuild(M); so = struct('chain', true, 'Sy', 305, 'aero', E.aero, 'cases', LCn, 'rackNode', 'RS', 'rel', E.rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, cars{v}, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, E.rel)}));
    gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
    nf = nnz(strcmp(gt.status, 'FAIL') & isT); ue = max(Q.utilEnd, [], 3); H = cell(0, 4);
    for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en), gt.status{j}}; end, end, end %#ok<AGROW>
    hu = cell(size(hosts)); for i = 1:numel(hosts), j = find(strcmp(gt.member, hosts{i}), 1); if isempty(j), hu{i} = NaN; else, hu{i} = gt.utilG(j); end, end
    [wm, jw] = max(gt.utilG .* isT);
    say('\n%s: K %.1f | FAIL %d | worst %.3f (%s) | buckling %.3f\n  hosts (U_STATIC, Sy 305): %s\n  hot ends: %s\n', tg{v}, T1.K, nf, wm, gt.member{jw}, max(bu(isT)), ...
        strjoin(cellfun(@(m, x) sprintf('%s %.3f', m, x), hosts, hu, 'UniformOutput', false), ' | '), strjoin(cellfun(@(a, b, c, d) sprintf('%s@%s %.2f (%s)', a, b, c, d), H(:, 1), H(:, 2), H(:, 3), H(:, 4), 'UniformOutput', false)', '; '));
    res(v).Q = Q; res(v).K = T1.K; res(v).nf = nf; res(v).H = H; res(v).hu = hu;
end
Q = res(2).Q; fq = fieldnames(Q); say('\nQ fields: %s\n', strjoin(fq', ', '));
for f = fq', x = Q.(f{1}); if isstruct(x) && isscalar(x), say('  Q.%s fields: %s\n', f{1}, strjoin(fieldnames(x)', ', ')); end, end
try   % pickup forces at RBCP_L / RDCP_L per case (if mhbStrength keeps them)
    for v = 1:2, Qv = res(v).Q; if isfield(Qv, 'pickF'), PF = Qv.pickF; elseif isfield(Qv, 'LC') && isstruct(Qv.LC) && isfield(Qv.LC, 'F'), PF = Qv.LC; else, PF = []; end
        if isstruct(PF), fn = fieldnames(PF); for k = find(contains(fn, {'RBCP', 'RDCP'}))', x = PF.(fn{k}); say('  %s %s: |F| max %.0f N\n', tg{v}, fn{k}, max(vecnorm(reshape(x, [], 3), 2, 2))); end, end, end
catch e_, say('pickup force dump: %s\n', e_.message); end
try, for v = 1:2, pk = res(v).Q.info.pickups; say('%s pickups class %s\n', tg{v}, class(pk)); if isstruct(pk), fn = fieldnames(pk); say('  fields: %s\n', strjoin(fn(:)', ', ')); for k = find(contains(fn, {'RBCP', 'RDCP'}))', x = pk.(fn{k}); if isnumeric(x), x = reshape(x, [], 3); say('  %s: |F| max %.0f N (rows %d), max per component %s\n', fn{k}, max(vecnorm(x, 2, 2)), size(x, 1), mat2str(max(abs(x), [], 1), 4)); else, say('  %s: %s\n', fn{k}, class(x)); end, end, elseif istable(pk), say('  vars %s\n', strjoin(pk.Properties.VariableNames, ', ')); r_ = contains(string(pk{:, 1}), {'RBCP', 'RDCP'}); disp(pk(r_, :)); end, end, catch e_, say('pickups dump: %s\n', e_.message); end
save(fullfile(R5, [RR5_TAG '_fe.mat']), 'res', 'hp5', 'carX', '-v7.3'); fclose(fid);
