% b003: r6.3 with the coordinator's FB = (144.7189, +-108.068, 689.946); the b002 script re-used with the FB point replaced. b002 results kept as R63_136.
R63_136 = R63; c = fileread(fullfile(MH, 'mrq', 'done', 'b002.m')); a = 'pFB = [x0 136.641 672.5]; aF = asind((672.5 - zc) / Rr);'; assert(count(c, a) == 1);
c = replace(c, a, 'pFB = [x0 108.068 689.946]; aF = asind((689.946 - zc) / Rr);'); c = replace(c, 'r6p3_members_model', 'r6p3_FB108_members_model'); c = replace(c, 'mhb_r6p3.mat', 'mhb_r6p3_FB108.mat');
a = 'hot0 = sum(g0.hotEnds(strcmp(g0.status, ''gusset'')));'; assert(count(c, a) == 1); c = replace(c, a, 'hot0 = 28;'); c = extractBefore(c, '% rule text for the report');
eval(c);
F = bfeBuild(R63{2}.M); hb = F.X(F.id.FB, :) - F.X(F.id.BT, :); fprintf('FB %s; BT-FB length %.2f mm (r6.2 734.8); plan angle to X %.2f deg; FB centre %.1f mm below the FH top surface (z 719)\n', mat2str(round(F.X(F.id.FB, :), 3)), norm(hb), atan2d(hb(2), hb(1)), 719 - F.X(F.id.FB, 3));
% hot ends list (member, end node, end util) for r6.3 model B, and those of r6.2 that are no longer hot
Q = R63{2}.Q; ue = max(Q.utilEnd, [], 3); isP = ismember(Q.role, {'engine'}) | ismember(Q.gtable.tube, {'LNK', 'LNKB', 'ENG'}); fprintf('r6.3 hot ends: ');
Fn3 = bfeBuild(R63{2}.M); for e = find(any(ue > 1, 2) & ~isP)', for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(Fn3.X - Q.X(Q.E(e, en), :), 2, 2)); fprintf('%s@%s %.3f; ', Q.lab{e}, Fn3.names{ni}, ue(e, en)); end, end, end, fprintf('\n');
ue0 = max(Q0.utilEnd, [], 3); isP0 = ismember(Q0.role, {'engine'}) | ismember(Q0.gtable.tube, {'LNK', 'LNKB', 'ENG'}); F0 = bfeBuild(Ms); fprintf('r6.2 hot ends: ');
for e = find(any(ue0 > 1, 2) & ~isP0)', for en = 1:2, if ue0(e, en) > 1, [~, ni] = min(vecnorm(F0.X - Q0.X(Q0.E(e, en), :), 2, 2)); fprintf('%s@%s %.3f; ', Q0.lab{e}, F0.names{ni}, ue0(e, en)); end, end, end, fprintf('\n');
