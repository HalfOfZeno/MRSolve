% drawR2: the r2 member logic on the CURRENT stations and Step 7 pickups (run 20261116T194915_aab417), with the real
% engine (team CAD cloud, partGeometry) and the diff, in side / plan / front view. Also prints engine-to-tube clearances.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; RUN = '20261116T194915_aab417';
J = jsondecode(fileread(fullfile(root, 'runs', RUN, 'run.json'))); st = J.stages(strcmp({J.stages.name}, 'corners'));
L = load(fullfile(root, st.outputsPath)); fn = fieldnames(L); o = L.(fn{1}); if isfield(o, 'out'), o = o.out; end
car = o.car; S = o.recheck.S;
rear.members = {'MB','PT','y','bracing','B','MH brace'; 'PT','M8','y','bracing-support','C','core'; 'PT','CU','y','bracing-support','C','core';
  'M8','CU','y','bracing-support','C','core'; 'M1','CL','y','bracing-support','C','core'; 'CL','CU','y','bracing-support','C','core';
  'M1','CU','y','bracing-support','C','core'; 'CU','PM','y','non-primary','N',''; 'CL','PB','y','non-primary','N','';
  'PB','PM','y','non-primary','N',''; 'PM','PT','y','non-primary','N',''; 'PB','PB_','n','non-primary','N',''; 'PM','PM_','n','non-primary','N',''};
M = bfeModelR2(S, car, struct('rear', rear));
mountPts = M.nodes(ismember(M.nodes.name, {'FRP','FDE','RRP','RDE','RTL','RCK','ENG_A','ENG_B','ENG_C','ENG_D','DIFF_L','DIFF_R'}), :);
M.members(strcmp(M.members.cls, 'mount'), :) = [];                       % r2 rule 10: mounts snap to existing nodes (shown as points)
dl = {'F1','M8'; 'BB','BF'; 'BF','F1_'; 'F1','FX'; 'FX','FL2_'; 'F1','F1_'; 'M1','M1_'};
for k = 1:size(dl, 1), i = strcmp(M.members.a, dl{k,1}) & strcmp(M.members.b, dl{k,2}); M.members(i, :) = []; end
M.members.tube(strcmp(M.members.tube, 'B1')) = {'B'};
g = @(n) [M.nodes.x(strcmp(M.nodes.name, n)), M.nodes.y(strcmp(M.nodes.name, n)), M.nodes.z(strcmp(M.nodes.name, n))];
pl = g('PL'); f1 = g('F1') .* [1 -1 1]; s = pl(2) / (pl(2) - f1(2)); px = pl + s * (f1 - pl); px(2) = 0;
r = M.nodes(1, :); r.name = {'PX'}; r.x = px(1); r.y = 0; r.z = px(3); r.centre = true; M.nodes = [M.nodes; r];
M.members = [M.members; cell2table({'F8','M1','y','impact','B','SIS diagonal'; 'PL','PX','y','stiffness','N','floor X via FLFAI'; ...
    'PX','F1_','y','stiffness','N',''}, 'VariableNames', M.members.Properties.VariableNames)];
for k = find(ismember(M.members.a, {'BT','BX'}) & ismember(M.members.b, {'BX','PU_'}))', M.members.cls{k} = 'stiffness'; end
k = strcmp(M.members.a, 'BB') & strcmp(M.members.b, 'BT_'); M.members.cls(k) = {'stiffness'};
F = bfeBuild(M); R = bfeSolveTorsion(F);
fprintf('r2 on current stations: K %.0f N m/deg, tube mass %.2f kg, %d members, warnings %d\n', R.K, R.mass, size(F.E,1), numel(F.warn));
for k = 1:numel(F.warn), fprintf('   ! %s\n', F.warn{k}); end
for v = {'FBHS', 'SIS'}, V = bfeTriangulation(F, v{1}); fprintf('   %s mechanisms %d\n', v{1}, V.mechanisms); end
mb = g('MB'); pt = g('PT'); mt = g('MT'); m1 = g('M1');
hoopDir = (mt - m1) / norm(mt - m1); brDir = (pt - mb) / norm(pt - mb);
fprintf('   MH brace: MB (%.0f, %.0f) -> PT (%.0f, %.0f), included angle %.1f deg (T 3.11.3 >= 30)\n', mb([1 3]), pt([1 3]), acosd(dot(-hoopDir, brDir)));
EG = partGeometry(S, 'engine'); DG = []; try, DG = partGeometry(S, 'diff'); catch, end
% engine clearance per member (surface of tube to nearest engine point)
cl = inf(size(F.E, 1), 1);
for e = 1:size(F.E, 1)
    a = F.X(F.E(e,1), :); b = F.X(F.E(e,2), :); d = b - a; t = max(0, min(1, ((EG - a) * d') / (d * d')));
    cl(e) = min(vecnorm(EG - (a + t .* d), 2, 2)) - F.D(e) / 2;
end
[cs, oi] = sort(cl); fprintf('   engine (CAD cloud) to tube surface, tightest:\n');
for k = 1:8, fprintf('      %-10s %6.1f mm\n', F.lab{oi(k)}, cs(k)); end
% ---- plot
col = struct('hoop', [0.27 0.27 0.25], 'bulkhead', [0.53 0.53 0.5], 'bracing', [0.53 0.53 0.5], 'impact', [0.53 0.53 0.5], ...
    'FBHS', [0.6 0.6 0.57], 'bracing_support', [0.85 0.35 0.19], 'non_primary', [0.6 0.6 0.57], 'stiffness', [0.11 0.62 0.46]);
lw = struct('hoop', 3, 'bulkhead', 2, 'bracing', 2, 'impact', 2, 'FBHS', 1.2, 'bracing_support', 1.6, 'non_primary', 1, 'stiffness', 1.8);
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1500 1700]); tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
views = {[1 3], 'Side view (left side), X rearward ->'; [1 2], 'Plan view (top), left side up'; [2 3], 'Front view (looking rearward; car''s left on the right)'};
hpF = []; [hpF, hpR] = carHardpoints(car); wc = [hpF.wheel.center0(:)'; hpR.wheel.center0(:)'];
for v = 1:3
    ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); title(ax, views{v, 2}); c = views{v, 1};
    P = EG(:, c); if v == 3, P(:, 1) = -P(:, 1); end
    try, kb = boundary(P(:,1), P(:,2), 0.6); fill(ax, P(kb,1), P(kb,2), [0.98 0.85 0.65], 'EdgeColor', [0.85 0.55 0.2], 'FaceAlpha', 0.5); catch, plot(ax, P(:,1), P(:,2), '.', 'Color', [0.95 0.75 0.5]); end
    if ~isempty(DG), Q = DG(:, c); if v == 3, Q(:,1) = -Q(:,1); end, try, kb = boundary(Q(:,1), Q(:,2), 0.5); fill(ax, Q(kb,1), Q(kb,2), [0.8 0.85 0.95], 'EdgeColor', [0.4 0.5 0.7], 'FaceAlpha', 0.5); catch, end, end
    if v == 1, for w = 1:2, th = linspace(0, 2*pi, 90); plot(ax, wc(w,1) + 261*cos(th), wc(w,3) + 261*sin(th), ':', 'Color', [0.5 0.5 0.5]); end, end
    for e = 1:size(F.E, 1)
        a = F.X(F.E(e,1), c); b = F.X(F.E(e,2), c); if v == 3, a(1) = -a(1); b(1) = -b(1); end
        if v == 1 && (F.X(F.E(e,1), 2) < -1 && F.X(F.E(e,2), 2) < -1), continue, end
        cf = strrep(F.cls{e}, '-', '_'); if ~isfield(col, cf), cf = 'non_primary'; end
        ls = '-'; if strcmp(cf, 'non_primary'), ls = '--'; end
        plot(ax, [a(1) b(1)], [a(2) b(2)], ls, 'Color', col.(cf), 'LineWidth', lw.(cf));
    end
    mp = [mountPts.x mountPts.y mountPts.z]; q = mp(:, c); if v == 3, q(:,1) = -q(:,1); end
    plot(ax, q(:,1), q(:,2), 'p', 'MarkerSize', 9, 'MarkerFaceColor', [0.5 0.3 0.7], 'MarkerEdgeColor', 'none');
    if v == 1
        lab = {'PL','FLFAI'; 'PU','FUFAI'; 'F1','FLRAI'; 'F8','FURAI'; 'CL','RLFAI'; 'CU','RUFAI'; 'PB','RLRAI'; 'PM','RURAI'; 'PT','PT'; 'M1','M1'; 'M8','M8'; 'MB','MB'};
        for k = 1:size(lab, 1), p = g(lab{k,1}); text(ax, p(1) + 15, p(3) + 25, lab{k,2}, 'FontSize', 9); plot(ax, p(1), p(3), 'k.', 'MarkerSize', 10); end
        for k = 1:height(mountPts), text(ax, mountPts.x(k) + 10, mountPts.z(k) - 25, mountPts.name{k}, 'FontSize', 8, 'Color', [0.5 0.3 0.7]); end
    end
    xlabel(ax, 'mm');
end
title(tl, sprintf('MR003 r2 on the Step 6/7 stations (FH X %.0f, MH base X %.0f): K %.0f N m/deg, %.2f kg tubes. Engine = team CAD cloud (orange), diff (blue), mounts (stars, not yet snapped)', ...
    g('F1') * [1;0;0], g('M1') * [1;0;0], R.K, R.mass), 'FontSize', 10);
out = fullfile(root, 'proposals', 'bfe', 'r2_three_views.png'); exportgraphics(fig, out, 'Resolution', 110); close(fig); fprintf('saved %s\n', out);
