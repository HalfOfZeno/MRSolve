function Z = r3Final(I, part)
%R3FINAL r3 frame workstream run (17 Nov 2026): part 1 = variants + stiffness pass, part 2 = recommended set, sprocket
% lateral options, engine bosses, host-node tables, CSV export. Results in runs/_dev/frame/r3_results_<part>.mat.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; od = fullfile(root, 'runs', '_dev', 'frame');
ko = struct('cloud', I.cloud, 'ie', I.ie, 'rearKO', I.rearKO);
keys = {'floorX', 'floorXC', 'floorXbb', 'topX', 'topXC', 'bhDiag', 'PUx', 'PLx', 'F1x', 'M1x', 'PTx', 'CTx', 'rearDiag', ...
    'cageTopX', 'cageBotX', 'cockpitFloorX', 'cockpitFloorXC', 'sisX', 'sisXN', 'cageC', 'postC', 'diffLatC'};
Z = struct();
if part == 1
    V = {struct('brace', 'CT', 'frontBay', 'D19'), struct('brace', 'PT', 'frontBay', 'D19'), struct('brace', 'CT', 'frontBay', 'A'), ...
         struct('brace', 'CT', 'frontBay', 'D19', 'family', '1'), struct('brace', 'CT', 'frontBay', 'D19', 'sidePlates', true)};
    Z.start = r3Step1(I, V);
    Z.passCT = r3Pass(I, struct('brace', 'CT', 'frontBay', 'D19'), keys, 1300);
    disp(Z.passCT.screen(~Z.passCT.screen.ok, :)); disp(Z.passCT.hist);
    save(fullfile(od, 'r3_results_1.mat'), 'Z');
    return
end
% ---- part 2: the recommended r3 (CT, D19, 1.25 family) ------------------------------------------------------------------
rec = {'floorX', 'cageC', 'bhDiag', 'topX', 'floorXbb'};
base = struct('brace', 'CT', 'frontBay', 'D19', 'pool', {rec});
S = I.S;
% engine bosses (C4): front A / B on a V from M8 and M3 (MH plane), rear C / D from CU and the high-lateral carrier node
G = bossesOf(S); xn = struct('EA', G(1, :), 'EB', G(2, :), 'EC', G(3, :), 'ED', G(4, :));
bm = {'M8_', 'EA', 'n', 'mount', 'C', 'engine boss A (front lower, right)'; 'M3_', 'EA', 'n', 'mount', 'C', '';
      'M8', 'EB', 'n', 'mount', 'C', 'engine boss B (front lower, left)'; 'M3', 'EB', 'n', 'mount', 'C', '';
      'CU', 'EC', 'n', 'mount', 'C', 'engine boss C (rear upper, left)'; 'DHa', 'EC', 'n', 'mount', 'C', '';
      'CU_', 'ED', 'n', 'mount', 'C', 'engine boss D (rear upper, right)'; 'DHb', 'ED', 'n', 'mount', 'C', ''};
o2 = base; o2.extraNodes = xn; o2.extraCentre = {'EA', 'EB', 'EC', 'ED'}; o2.extraMembers = bm;
o3 = base; o3.diffLat = 'b'; o4 = base; o4.family = '1'; o5 = base; o5.brace = 'PT';
cases = {'rec (a: laterals outside the sprocket)', base; 'rec + engine bosses', o2;
         'rec, laterals option b (right of the sprocket plane)', o3; 'rec, 1" family', o4; 'rec, PT brace (comparison)', o5};
Z.cases = cell(size(cases, 1), 1);
for k = 1:size(cases, 1)
    o = cases{k, 2};
    M = bfeModelR3(S, I.hpF, I.hpR, o); R = bfeR3Solve(M, S, ko);
    c = R.clear; isM = strcmp(c.cls, 'mount');
    if any(isM)                                             % mount tubes end ON the engine: test them short of the boss
        for j = find(isM)'
            e = find(strcmp(R.F.lab, c.member{j})); a = R.F.X(R.F.E(e, 1), :); b = R.F.X(R.F.E(e, 2), :);
            if contains(R.F.names{R.F.E(e, 1)}, {'EA', 'EB', 'EC', 'ED'}), [a, b] = deal(b, a); end
            u = (b - a) / norm(b - a); b2 = b - 40 * u;     % stop 40 mm short of the boss (the bracket / tab zone)
            c.engineMargin_mm(j) = round(min(segD(a, b2, I.cloud)) - R.F.D(e) / 2 - 17, 1);
        end
    end
    R.clear = c;
    fprintf('%-52s K %6.1f | %5.2f kg | views %s | eng %5.1f | IE %6.1f | rear %6.1f | warn %d\n', cases{k, 1}, R.K, R.mass, ...
        jsonencode(R.views), min(c.engineMargin_mm), min(c.ieMargin_mm), min(c.rearMargin_mm), numel(R.warn));
    if any(isM), disp(c(isM, {'member', 'engineMargin_mm', 'ieMargin_mm', 'ieCapsule', 'rearMargin_mm', 'rearObject'})); end
    Z.cases{k} = struct('name', cases{k, 1}, 'opts', o, 'M', M, 'R', rmfield(R, 'F'), 'F', R.F);
end
% ---- CSV export: member table, clearances, host nodes and tubes -------------------------------------------------------
Rr = Z.cases{2}; M = Rr.M; F = Rr.F;
T = M.members; writetable(T, fullfile(od, 'MR003_member_table_r3.csv'));
writetable(Rr.R.clear, fullfile(od, 'MR003_r3_clearances.csv'));
writetable(Rr.R.pickupTest, fullfile(od, 'MR003_r3_pickup_test.csv'));
nodesT = table(F.names(:), F.X(:, 1), F.X(:, 2), F.X(:, 3), 'VariableNames', {'node', 'x', 'y', 'z'}); writetable(nodesT, fullfile(od, 'MR003_r3_nodes.csv'));
hosts = {'rear', 'toe-link inner', 'PB'; 'rear', 'rocker pivot', 'PM'; 'rear', 'damper eye (candidate)', 'PT'; 'rear', 'damper eye (candidate)', 'CU';
         'rear', 'damper eye (candidate)', 'CT'; 'rear', 'damper eye (candidate)', 'PM'; 'front', 'rocker pivot', 'PU'; 'front', 'damper eyes (both, one bracket)', 'BX'};
H = cell(0, 13);
for k = 1:size(hosts, 1)
    n = F.id.(hosts{k, 3}); r = find(any(F.E == n, 2));
    for j = r'
        o = F.E(j, F.E(j, :) ~= n);
        H(end+1, :) = {hosts{k, 1}, hosts{k, 2}, hosts{k, 3}, F.X(n, 1), F.X(n, 2), F.X(n, 3), F.lab{j}, F.X(o, 1), F.X(o, 2), F.X(o, 3), F.D(j) / 2, F.tube{j}, F.cls{j}}; %#ok<AGROW>
    end
end
HT = cell2table(H, 'VariableNames', {'axle', 'role', 'node', 'nx', 'ny', 'nz', 'member', 'ox', 'oy', 'oz', 'r', 'tube', 'cls'});
writetable(HT, fullfile(od, 'MR003_r3_host_nodes.csv'));
% frameTubes / hostTubes per axle: every structural-or-not tube in the axle region, N x 7 [ax ay az bx by bz r]
for ax = {'front', 'rear'}
    if strcmp(ax{1}, 'front'), sel = max(F.X(F.E(:, 1), 1), F.X(F.E(:, 2), 1)) < S.fh.x + 60; else, sel = min(F.X(F.E(:, 1), 1), F.X(F.E(:, 2), 1)) > M.allNodes.CU(1) - 60; end
    sel = sel & ~strcmp(F.tube, 'PLT');
    A = [F.X(F.E(sel, 1), :), F.X(F.E(sel, 2), :), F.D(sel) / 2];
    writematrix(A, fullfile(od, sprintf('MR003_r3_hostTubes_%s.csv', ax{1})));
    writecell([{'member'}; F.lab(sel)], fullfile(od, sprintf('MR003_r3_hostTubes_%s_labels.csv', ax{1})));
end
save(fullfile(od, 'r3_results_2.mat'), 'Z', '-v7.3');
end

function G = bossesOf(S)
B0 = [529.46 539.3 -51; 891.46 546.6 -44.5; 790.96 865.5 88.1; 641.96 865.5 88.1];
G = [B0(:, 2) + 730.0 + S.engineShift, -(715.16 - B0(:, 1)), B0(:, 3) + 425.0]; ep = S.enginePose; pv = ep.pivot_xz;
c = cosd(ep.th_deg); s = sind(ep.th_deg); dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2);
G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
end
function d = segD(a, b, P)
u = b - a; t = max(0, min(1, ((P - a) * u') / (u * u'))); d = vecnorm(P - (a + t .* u), 2, 2);
end
