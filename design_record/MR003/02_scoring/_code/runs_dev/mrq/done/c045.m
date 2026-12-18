% Final frame sizing r6.2 = r6.1 member set on the F04G + R05B actuation points (19 Nov 2026): loads and tab arms from the new hardpoints,
% carrier posts as real tubes, front engine bosses pinned. Nodes are NOT rebuilt (the actuation was solved against the r6.1 tubes).
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); cd(R0); addpath(fullfile(R0, 'runs', '_dev', 'frame')); addpath(F2, '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'mass'));
load(fullfile(F2, 'r6_inputs.mat')); L61 = load(fullfile(F2, 'r6p1_final.mat')); r61 = L61.r61; so = struct('chain', true, 'Sy', 305, 'aero', aeroO);
H = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'actuation', 'hp_F04G_R05B.mat'));
o5 = car5.geometry.hpFront; n5 = H.hpFront; o6 = car5.geometry.hpRear; n6 = H.hpRear;
dd = @(a, b) max(abs(a(:) - b(:)));
fprintf('held points, max move mm: F upper %.3g lower %.3g tie %.3g | R upper %.3g lower %.3g tie %.3g\n', dd(o5.upper.legPoints, n5.upper.legPoints), dd(o5.lower.legPoints, n5.lower.legPoints), dd(o5.tie.inner0, n5.tie.inner0), dd(o6.upper.legPoints, n6.upper.legPoints), dd(o6.lower.legPoints, n6.lower.legPoints), dd(o6.tie.inner0, n6.tie.inner0));
fprintf('F pivot %s -> %s | eye %s -> %s\n', mat2str(round(o5.bellcrank.pivot(:)', 1)), mat2str(round(n5.bellcrank.pivot(:)', 1)), mat2str(round(o5.damper.chassisPoint(:)', 1)), mat2str(round(n5.damper.chassisPoint(:)', 1)));
fprintf('R pivot %s -> %s | eye %s -> %s\n', mat2str(round(o6.bellcrank.pivot(:)', 1)), mat2str(round(n6.bellcrank.pivot(:)', 1)), mat2str(round(o6.damper.chassisPoint(:)', 1)), mat2str(round(n6.damper.chassisPoint(:)', 1)));
carN = car5; carN.geometry.hpFront = n5; carN.geometry.hpRear = n6; IN = r61.I; IN.hpF = n5; IN.hpR = n6;
nn = r61.Ms.allNodes; nd = @(p, q) norm(p(:)' - q(:)');
fprintf('host node distances mm: F pivot-PU %.1f, F eye-BX %.1f, R pivot-PM %.1f, R eye-PB %.1f (R eye-PM %.1f)\n', nd(n5.bellcrank.pivot, nn.PU), nd(n5.damper.chassisPoint, nn.BX), nd(n6.bellcrank.pivot, nn.PM), nd(n6.damper.chassisPoint, nn.PB), nd(n6.damper.chassisPoint, nn.PM));
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
V = {}; M0 = r61.Ms; V(end + 1, :) = {'1 r6.1 members, new actuation points', M0};
M1 = M0; q = isPair(M1, 'DLa', 'DHa') | isPair(M1, 'DLb', 'DHb'); M1.members.cls(q) = {'non-primary'}; M1.members.tube(q) = {'N'}; V(end + 1, :) = {'2 + carrier posts as real tubes', M1};
M2 = M1; M2.tubes.LNKB = [12.4 6.2]; q2 = isPair(M2, 'M8', 'EB') | isPair(M2, 'M8_', 'EA'); M2.members.tube(q2) = {'LNKB'}; q3 = isPair(M2, 'ME', 'EB') | isPair(M2, 'ME_', 'EA'); M2.members.tube(q3) = {'LNK'};
V(end + 1, :) = {'3 + front bosses pinned (r6.2)', M2};
lnk = {'M8-EB', 'M8_-EA', 'ME-EB', 'ME_-EA'}; res45 = {};
for k = 1:size(V, 1)
    try
        [Mv, ov] = r6Size2(IN, carN, V{k, 2}, LC5, so); Rv = bfeR3Solve(Mv, IN.S, struct('clear', false)); Mn = Mv; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Rn = bfeR3Solve(Mn, IN.S, struct('clear', false));
        gt = ov.Q.gtable; isL = ismember(gt.member, lnk); hot = sum(gt.hotEnds(gt.hotEnds > 0 & ~isL & strcmp(gt.status, 'gusset'))); hotAll = sum(gt.hotEnds(strcmp(gt.status, 'gusset')));
        Fa = bfeBuild(V{k, 2}); Fb = bfeBuild(Mv); chg = find(~strcmp(Fa.tube(:), Fb.tube(:)));
        fprintf('\n%-40s fail %d  tube %.3f kg  gusset ends %d (links excluded; %d with)  gussets %.2f kg  total %.3f  K %.1f (engine out %.1f)  worst %.3f\n', V{k, 1}, ov.fail, ov.tube_kg, hot, hotAll, 0.08 * hot, ov.tube_kg + 0.08 * hot, Rv.K, Rn.K, ov.worst);
        fprintf('   resized: '); for j = chg', fprintf('%s %s->%s  ', Fb.lab{j}, Fa.tube{j}, Fb.tube{j}); end, fprintf('\n');
        g1 = gt(gt.hotEnds > 0 & strcmp(gt.status, 'gusset'), :); fprintf('   gusset pairs: '); for r = 1:height(g1), fprintf('%s(%d) ', g1.member{r}, g1.hotEnds(r)); end, fprintf('\n');
        T = sortrows(gt, 'utilG', 'descend'); fprintf('   top utilG: '); for r = 1:6, fprintf('%s %.2f  ', T.member{r}, T.utilG(r)); end, fprintf('\n');
        res45{k} = struct('name', V{k, 1}, 'Ms', Mv, 'o', ov, 'R', Rv, 'Rn', Rn, 'hot', hot); %#ok<SAGROW>
    catch e
        fprintf('%-40s ERROR %s\n', V{k, 1}, getReport(e, 'basic'));
    end
end
try
    cb = msClear(r61.Ms, r61.I, ko5, []); c3 = msClear(res45{3}.Ms, IN, ko5, cb);
    fprintf('\nclearance r6.1: min engine %.1f, IE %.1f, rear %.1f | r6.2: min engine %.1f, IE %.1f, rear %.1f | not worse than r6.1: %d %s\n   negative margins r6.2: %s\n', cb.minEng, cb.minIe, cb.minRear, c3.minEng, c3.minIe, c3.minRear, c3.ok, c3.bad, c3.neg);
catch e, fprintf('clearance ERROR %s\n', getReport(e, 'basic')); end
save(fullfile(F2, 'r6p2_work.mat'), 'res45', 'carN', 'IN', 'so');
w = whos('-file', fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_geom.mat')); fprintf('tab_geom: %s\n', strjoin({w.name}, ' ')); w = whos('-file', fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_design.mat')); fprintf('tab_design: %s\n', strjoin({w.name}, ' '));
w = whos('-file', fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_loads.mat')); fprintf('tab_loads: %s\n', strjoin({w.name}, ' '));
