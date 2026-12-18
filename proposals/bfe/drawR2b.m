% drawR2b: r2 member logic on the current Step 6/7 stations with the suspension, actuation and steering drawn in, the
% real engine and diff, plain-language node names. Figure 1: whole car, 3 views. Figure 2: rear cage close-up.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
L = load(fullfile(root, 'runs/_cache/corners/ea05c826a3ec8f95.mat')); car = L.out.car; S = L.out.recheck.S;
rear.members = {'MB','PT','y','bracing','B','MH brace'; 'PT','M8','y','bracing-support','C','core'; 'PT','CU','y','bracing-support','C','core';
  'M8','CU','y','bracing-support','C','core'; 'M1','CL','y','bracing-support','C','core'; 'CL','CU','y','bracing-support','C','core';
  'M1','CU','y','bracing-support','C','core'; 'CU','PM','y','non-primary','N',''; 'CL','PB','y','non-primary','N','';
  'PB','PM','y','non-primary','N',''; 'PM','PT','y','non-primary','N',''; 'PB','PB_','n','non-primary','N',''; 'PM','PM_','n','non-primary','N',''};
M = bfeModelR2(S, car, struct('rear', rear));
M.members(strcmp(M.members.cls, 'mount'), :) = [];
dl = {'F1','M8'; 'BB','BF'; 'BF','F1_'; 'F1','FX'; 'FX','FL2_'; 'F1','F1_'; 'M1','M1_'};
for k = 1:size(dl, 1), i = strcmp(M.members.a, dl{k,1}) & strcmp(M.members.b, dl{k,2}); M.members(i, :) = []; end
M.members.tube(strcmp(M.members.tube, 'B1')) = {'B'};
i = strcmp(M.members.a, 'PL') & strcmp(M.members.b, 'PU'); M.members.tube(i) = {'C'}; M.members.cls(i) = {'FBHS'};   % T 3.2.6 support of the kinked upper FBHS
g = @(n) [M.nodes.x(strcmp(M.nodes.name, n)), M.nodes.y(strcmp(M.nodes.name, n)), M.nodes.z(strcmp(M.nodes.name, n))];
pl = g('PL'); f1 = g('F1') .* [1 -1 1]; s = pl(2) / (pl(2) - f1(2)); px = pl + s * (f1 - pl); px(2) = 0;
r = M.nodes(1, :); r.name = {'PX'}; r.x = px(1); r.y = 0; r.z = px(3); r.centre = true; M.nodes = [M.nodes; r];
M.members = [M.members; cell2table({'F8','M1','y','impact','B','SIS diagonal'; 'PL','PX','y','stiffness','N','floor X via FLFAI'; ...
    'PX','F1_','y','stiffness','N',''}, 'VariableNames', M.members.Properties.VariableNames)];
for k = find(ismember(M.members.a, {'BT','BX'}) & ismember(M.members.b, {'BX','PU_'}))', M.members.cls{k} = 'stiffness'; end
k = strcmp(M.members.a, 'BB') & strcmp(M.members.b, 'BT_'); M.members.cls(k) = {'stiffness'};
F = bfeBuild(M); R = bfeSolveTorsion(F);
fprintf('r2 (current stations, post PL-PU at C): K %.0f N m/deg, %.2f kg, warnings %d, FBHS mech %d, SIS mech %d\n', R.K, R.mass, numel(F.warn), ...
    bfeTriangulation(F, 'FBHS').mechanisms, bfeTriangulation(F, 'SIS').mechanisms);
[hF, hR] = carHardpoints(car);
act = {'front tie-rod inner (rack end)', hF.tie.inner0(:)'; 'front rocker pivot', hF.bellcrank.pivot(:)'; 'front damper frame eye', hF.damper.chassisPoint(:)';
       'rear toe-link inner', hR.tie.inner0(:)'; 'rear rocker pivot', hR.bellcrank.pivot(:)'; 'rear damper frame eye', hR.damper.chassisPoint(:)'};
isFrame = true(size(F.X, 1), 1);
fprintf('Actuation / steering points vs the nearest frame node (tab window 17-23 mm):\n');
for k = 1:size(act, 1)
    d = vecnorm(F.X - act{k,2}, 2, 2); [dm, im] = min(d);
    fprintf('   %-30s (%5.0f %4.0f %4.0f)  nearest %-5s %5.0f mm\n', act{k,1}, act{k,2}, F.names{im}, dm);
end
EG = partGeometry(S, 'engine'); DG = partGeometry(S, 'diff');
nice = {'BB','bulkhead bottom'; 'BT','bulkhead top'; 'PL','FLFAI'; 'PU','FUFAI'; 'F1','FLRAI (FH base)'; 'F8','FURAI (FH, upper SIS)';
        'FB','FH brace node'; 'M1','MH base'; 'M8','MH upper SIS'; 'M3','harness bar'; 'MB','MH brace node'; 'CL','RLFAI'; 'CU','RUFAI';
        'PB','RLRAI'; 'PM','RURAI'; 'PT','brace foot (post top)'};
col = struct('hoop', [0.27 0.27 0.25], 'bulkhead', [0.5 0.5 0.47], 'bracing', [0.5 0.5 0.47], 'impact', [0.5 0.5 0.47], ...
    'FBHS', [0.55 0.55 0.52], 'bracing_support', [0.85 0.35 0.19], 'non_primary', [0.55 0.55 0.52], 'stiffness', [0.11 0.62 0.46]);
lw = struct('hoop', 3.2, 'bulkhead', 2.2, 'bracing', 2.2, 'impact', 2.2, 'FBHS', 1.3, 'bracing_support', 1.8, 'non_primary', 1.1, 'stiffness', 1.8);
sus = [0.22 0.54 0.87]; rk = [0.5 0.3 0.7];
for figNo = 1:2
    if figNo == 1
        fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1600 1800]); tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
        views = {[1 3], 'Side view (left half only)'; [1 2], 'Plan view (from above, left side up)'; [2 3], 'Front view (looking rearward, car left on the right)'};
        lims = {[], [], []};
    else
        fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1600 1500]); tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        views = {[1 3], 'Rear cage, side view (left half)'; [1 2], 'Rear cage, plan view'; [2 3], 'Rear cage, front view (rear half only; looking rearward, car left on the right)'};
        lims = {[1000 1950; 0 900], [1000 1950; -450 450], [-450 450; 0 900]};
    end
    for v = 1:size(views, 1)
        ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); title(ax, views{v, 2}); c = views{v, 1};
        flip = false;
        tf = @(P) [P(:,1) .* (1 - 2*flip), P(:,2)];
        P = tf(EG(:, c)); kb = boundary(P(:,1), P(:,2), 0.6); fill(ax, P(kb,1), P(kb,2), [0.98 0.85 0.65], 'EdgeColor', [0.85 0.55 0.2], 'FaceAlpha', 0.45);
        Q = tf(DG(:, c)); kb = boundary(Q(:,1), Q(:,2), 0.5); fill(ax, Q(kb,1), Q(kb,2), [0.8 0.86 0.96], 'EdgeColor', [0.4 0.5 0.7], 'FaceAlpha', 0.5);
        if v == 1, for wc = [hF.wheel.center0(:)'; hR.wheel.center0(:)']', th = linspace(0, 2*pi, 90); plot(ax, wc(1) + 261*cos(th), wc(3) + 261*sin(th), ':', 'Color', [0.55 0.55 0.55]); end, end
        for e = 1:size(F.E, 1)
            a = F.X(F.E(e,1), :); b = F.X(F.E(e,2), :);
            if v == 1 && a(2) < -1 && b(2) < -1, continue, end
            if figNo == 2 && a(1) < 1000 && b(1) < 1000, continue, end
            ab = tf([a(c); b(c)]); cf = strrep(F.cls{e}, '-', '_'); if ~isfield(col, cf), cf = 'non_primary'; end
            ls = '-'; if strcmp(cf, 'non_primary'), ls = '--'; end
            plot(ax, ab(:,1), ab(:,2), ls, 'Color', col.(cf), 'LineWidth', lw.(cf));
        end
        for sd = [1 -1]
            if v == 1 && sd < 0, continue, end
            HH = {hF, hR};
            for hi = 1:2
                if figNo == 2 && hi == 1, continue, end
                h = HH{hi}; mi = @(p) p(:)' .* [1 sd 1];
                segs = {h.upper.legPoints(1,:), h.upper.ballJoint0; h.upper.legPoints(2,:), h.upper.ballJoint0; h.lower.legPoints(1,:), h.lower.ballJoint0;
                        h.lower.legPoints(2,:), h.lower.ballJoint0; h.tie.inner0, h.tie.outer0; h.pushrod.inboardOnArm, h.bellcrank.pushrodArmPoint0};
                for q = 1:size(segs, 1), ab = tf([mi(segs{q,1}); mi(segs{q,2})]); ab = ab(:, :); P2 = [mi(segs{q,1}); mi(segs{q,2})]; ab = tf(P2(:, c)); plot(ax, ab(:,1), ab(:,2), '-', 'Color', sus, 'LineWidth', 1.2); end
                tri = [mi(h.bellcrank.pivot); mi(h.bellcrank.pushrodArmPoint0); mi(h.bellcrank.damperArmPoint0); mi(h.bellcrank.pivot)];
                ab = tf(tri(:, c)); fill(ax, ab(:,1), ab(:,2), rk, 'FaceAlpha', 0.35, 'EdgeColor', rk, 'LineWidth', 1.2);
                dm = [mi(h.bellcrank.damperArmPoint0); mi(h.damper.chassisPoint)]; ab = tf(dm(:, c)); plot(ax, ab(:,1), ab(:,2), '-', 'Color', rk, 'LineWidth', 3);
                pp = tf([mi(h.bellcrank.pivot); mi(h.damper.chassisPoint); mi(h.tie.inner0)] * eye(3)); pp = tf([mi(h.bellcrank.pivot)*0+mi(h.bellcrank.pivot)]); %#ok<NASGU>
                ap = [mi(h.bellcrank.pivot); mi(h.damper.chassisPoint); mi(h.tie.inner0)]; ab = tf(ap(:, c));
                plot(ax, ab(:,1), ab(:,2), 'o', 'MarkerSize', 6, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.75 0.1 0.1], 'LineWidth', 1.5);
            end
        end
        if v == 1
            for k = 1:size(nice, 1)
                p = g(nice{k,1});
                if figNo == 2 && (p(1) < 1000), continue, end
                plot(ax, p(1), p(3), 'k.', 'MarkerSize', 12); text(ax, p(1) + 12, p(3) + 22, nice{k,2}, 'FontSize', 8.5);
            end
        end
        if ~isempty(lims{v}), xlim(ax, lims{v}(1,:)); ylim(ax, lims{v}(2,:)); end
        xlabel(ax, 'mm');
    end
    if figNo == 2
        ax = nexttile(tl); axis(ax, 'off');
        txt = {'Key', '', 'Grey thick: hoops (1\fontsize{8}1/4" x .083)', 'Grey: bulkhead, side impact, braces (1 1/4" x .049)', ...
            'Coral: rear rule core (1" x .049), T 3.11.5', 'Grey dashed: rear cage members sized by loads (3/4" x .035)', ...
            'Teal: added for torsion', 'Blue: wishbones, toe link, pushrod', 'Purple: rocker (triangle) and damper (thick)', ...
            'Red circles: rocker pivot, damper frame eye, toe-link inner', '   (they need frame nodes: not placed yet)', ...
            'Orange: engine (team CAD)   Blue fill: diff', '', 'Step 7 rear corner is INFEASIBLE in this run', '(half-shaft angle): the rear points may move.'};
        text(ax, 0, 1, txt, 'VerticalAlignment', 'top', 'FontSize', 11);
    end
    title(tl, sprintf('MR003 r2 on the Step 6/7 stations: K %.0f N m/deg, %.2f kg tubes', R.K, R.mass), 'FontSize', 11);
    out = fullfile(root, 'proposals', 'bfe', sprintf('r2_view%d.png', figNo)); exportgraphics(fig, out, 'Resolution', 110); close(fig); fprintf('saved %s\n', out);
end
