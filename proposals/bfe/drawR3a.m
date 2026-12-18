% drawR3a (17 Nov 2026): the frame on PROVISIONAL held-cockpit stations (lmopt15 variables with dxD = dFH = 0, a vertical
% main hoop and gE = 0, i.e. what lmopt18 holds), MR002G's front corner + the Step 7 rear corner, a cleaned front bay,
% the rear cage with its shear plates drawn, and the rear wing on swan necks from PT (variant A: neck straight up;
% variant B: neck leaning forward along the brace). Sketch-level wing: NACA 0012 outlines, chords / angles illustrative.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
L = load(fullfile(root, 'runs/_cache/corners/ea05c826a3ec8f95.mat')); S0 = L.out.recheck.S; car = L.out.car;
v = S0.v; v.dxD = 0; v.dFH = 0; v.lean = 0; v.gE = 0; S = frameStations(frameBaseMR002E(), v);
cg = buildCar(MR002G()); car.geometry.hpFront = cg.geometry.hpFront;            % MR002G front corner (MRSolve, 17 Nov)
rear.members = {'MB','PT','y','bracing','B','MH brace'; 'PT','M8','y','bracing-support','C','core'; 'PT','CU','y','bracing-support','C','core';
  'M8','CU','y','bracing-support','C','core'; 'M1','CL','y','bracing-support','C','core'; 'CL','CU','y','bracing-support','C','core';
  'M1','CU','y','bracing-support','C','core'; 'CU','PM','y','non-primary','N',''; 'CL','PB','y','non-primary','N','';
  'PB','PM','y','non-primary','N',''; 'PM','PT','y','non-primary','N',''; 'PB','PB_','n','non-primary','N',''; 'PM','PM_','n','non-primary','N',''};
M = bfeModelR2(S, car, struct('rear', rear));
M.members(strcmp(M.members.cls, 'mount'), :) = [];
dl = {'F1','M8'; 'BB','BF'; 'BF','F1_'; 'F1','FX'; 'FX','FL2_'; 'F1','F1_'; 'M1','M1_'; 'BT','PU'; 'PU','FUp'; 'PL','FUp'};
for k = 1:size(dl, 1), i = strcmp(M.members.a, dl{k,1}) & strcmp(M.members.b, dl{k,2}); M.members(i, :) = []; end
M.members.tube(strcmp(M.members.tube, 'B1')) = {'B'};
g = @(n) [M.nodes.x(strcmp(M.nodes.name, n)), M.nodes.y(strcmp(M.nodes.name, n)), M.nodes.z(strcmp(M.nodes.name, n))];
pl = g('PL'); f1 = g('F1') .* [1 -1 1]; s = pl(2) / (pl(2) - f1(2)); px = pl + s * (f1 - pl); px(2) = 0;
r = M.nodes(1, :); r.name = {'PX'}; r.x = px(1); r.y = 0; r.z = px(3); r.centre = true; M.nodes = [M.nodes; r];
add = {'BT','F8','y','FBHS','C','FBHS upper, straight to the USIS node (T 3.14.1)'; 'PL','F8','y','FBHS','C','FBHS diagonal, bay 2';
       'PU','F8','y','non-primary','N','FUFAI rail along the upper wishbone axis'; 'PL','F7','y','non-primary','N','FLRAI node on the FH leg';
       'F8','M1','y','impact','B','SIS diagonal'; 'PL','PX','y','stiffness','N','floor X via FLFAI'; 'PX','F1_','y','stiffness','N',''};
M.members = [M.members; cell2table(add, 'VariableNames', M.members.Properties.VariableNames)];
for k = find(ismember(M.members.a, {'BT','BX'}) & ismember(M.members.b, {'BX','PU_'}))', M.members.cls{k} = 'stiffness'; end
k = strcmp(M.members.a, 'BB') & strcmp(M.members.b, 'BT_'); M.members.cls(k) = {'stiffness'};
F = bfeBuild(M); R = bfeSolveTorsion(F);
fprintf('r3a provisional: K %.0f N m/deg, %.2f kg, warnings %d, FBHS mech %d, SIS mech %d, MHBS mech %d\n', R.K, R.mass, numel(F.warn), ...
    bfeTriangulation(F, 'FBHS').mechanisms, bfeTriangulation(F, 'SIS').mechanisms, bfeTriangulation(F, 'MHBS').mechanisms);
if ~isempty(F.warn), disp(F.warn(:)); end
for vw = {'FBHS','MHBS'}, tr = bfeTriangulation(F, vw{1}); disp(vw{1}); disp(tr); end
nn = {'BB','BT','PL','PU','F1','F7','F8','M1','M8','MB','CL','CU','PB','PM','PT'};
for k = 1:numel(nn), p = g(nn{k}); fprintf('  %-3s %7.1f %6.1f %6.1f\n', nn{k}, p); end
% ---- rear wing on swan necks from PT ---------------------------------------------------------------------------------
pt = g('PT'); mb = g('MB'); d = (mb([1 3]) - pt([1 3])) / norm(mb([1 3]) - pt([1 3])); nrm = [-d(2) d(1)]; if nrm(1) < 0, nrm = -nrm; end
braceX = @(z) pt(1) + (z - pt(3)) * d(1) / d(2);
fprintf('brace %.1f deg from vertical; brace X at Z 725 = %.0f, at Z 900 = %.0f\n', atand(abs(d(1) / d(2))), braceX(725), braceX(900));
af = @(le, c, a) foil(le, c, a);
wingA = {af([1765 760], 160, 5), af([1916 787], 90, 28), af([1988 838], 62, 50)};
neckA = [pt(1) pt(3); pt(1) 845; pt(1)+15 868; pt(1)+60 872; 1818 864];          % up at PT, over the LE, down onto ~1/3 chord
zle = 900; xle = braceX(zle) + 45 / abs(d(2)) * 1 + 50;
wingB = {af([xle zle], 255, 5), af([xle+243 zle+35], 135, 28), af([xle+355 zle+108], 88, 50)};
q1 = pt([1 3]) + 330 * d + 45 * nrm; neckB = [pt([1 3]); pt([1 3]) + 160 * d + 30 * nrm; q1; q1 + [40 25]; [xle+85 zle+22]];
stayB = [g('PM') * [1 0; 0 0; 0 1]; pt([1 3]) + 160 * d + 30 * nrm];
fprintf('variant A: wing X %.0f-%.0f (%.0f mm)   variant B: wing X %.0f-%.0f (%.0f mm), top Z %.0f\n', min(wingA{1}(:,1)), max(wingA{3}(:,1)), ...
    max(wingA{3}(:,1)) - min(wingA{1}(:,1)), min(wingB{1}(:,1)), max(wingB{3}(:,1)), max(wingB{3}(:,1)) - min(wingB{1}(:,1)), max(wingB{3}(:,2)));
% ---- plot ----------------------------------------------------------------------------------------------------------
EG = partGeometry(S, 'engine'); DG = partGeometry(S, 'diff'); [hF, hR] = carHardpoints(car);
col = struct('hoop', [0.27 0.27 0.25], 'bulkhead', [0.5 0.5 0.47], 'bracing', [0.5 0.5 0.47], 'impact', [0.5 0.5 0.47], ...
    'FBHS', [0.5 0.5 0.47], 'bracing_support', [0.85 0.35 0.19], 'non_primary', [0.45 0.45 0.42], 'stiffness', [0.11 0.62 0.46]);
lw = struct('hoop', 3.2, 'bulkhead', 2.2, 'bracing', 2.2, 'impact', 2.2, 'FBHS', 1.9, 'bracing_support', 1.8, 'non_primary', 1.2, 'stiffness', 1.6);
lab = {'BB','bulkhead btm'; 'BT','bulkhead top'; 'PL','FLFAI'; 'PU','FUFAI'; 'F1','FH base'; 'F7','FLRAI'; 'F8','FURAI / USIS';
       'M1','MH base'; 'M8','MH USIS'; 'MB','brace node'; 'CL','RLFAI'; 'CU','RUFAI'; 'PB','RLRAI'; 'PM','RURAI'; 'PT','PT (brace foot)'};
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1700 1500]); tl = tiledlayout(fig, 2, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
panels = {'Whole car, side view (left half), wing variant B', [1 3], [-1000 2150; -10 1350], 'B', [1 3];
          'Swan neck A: neck straight up at PT', [1 3], [1150 2150; 0 1200], 'A', 1;
          'Swan neck B: neck along the brace from PT', [1 3], [1150 2150; 0 1200], 'B', 1;
          'Front bay, plan view', [1 2], [-450 520; -330 330], '', 1;
          'Rear, front view (looking rearward), variant B', [2 3], [-800 800; 0 1200], 'B', 1};
for p = 1:size(panels, 1)
    if p == 1, ax = nexttile(tl, 1, [1 4]); else, ax = nexttile(tl); end
    hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); title(ax, panels{p, 1}); c = panels{p, 2};
    P = EG(:, c); kb = boundary(P(:,1), P(:,2), 0.6); fill(ax, P(kb,1), P(kb,2), [0.98 0.85 0.65], 'EdgeColor', [0.85 0.55 0.2], 'FaceAlpha', 0.4);
    Q = DG(:, c); kb = boundary(Q(:,1), Q(:,2), 0.5); fill(ax, Q(kb,1), Q(kb,2), [0.8 0.86 0.96], 'EdgeColor', [0.4 0.5 0.7], 'FaceAlpha', 0.5);
    if isequal(c, [1 3])
        for wc = [hF.wheel.center0(:)'; hR.wheel.center0(:)']', th = linspace(0, 2*pi, 90); plot(ax, wc(1) + 261*cos(th), wc(3) + 261*sin(th), ':', 'Color', [0.6 0.6 0.6]); end
        cg4 = [g('CL'); g('CU'); g('PM'); g('PB')]; fill(ax, cg4(:,1), cg4(:,3), [0.85 0.35 0.19], 'FaceAlpha', 0.08, 'EdgeColor', 'none');
        text(ax, 1560, 255, 'shear plate', 'FontSize', 7.5, 'Color', [0.6 0.25 0.1], 'HorizontalAlignment', 'center');
        plot(ax, [2061.5 2061.5], [0 1100], ':', 'Color', [0.3 0.3 0.8]); plot(ax, [1300 2061.5], [1100 1100], ':', 'Color', [0.3 0.3 0.8]);
        plot(ax, [braceX(1179) braceX(0)], [1179 0], ':', 'Color', [0.7 0.7 0.7]);
    end
    for e = 1:size(F.E, 1)
        a = F.X(F.E(e,1), :); b = F.X(F.E(e,2), :);
        if isequal(c, [1 3]) && a(2) < -1 && b(2) < -1, continue, end
        if p == 4 && (a(1) > 520 && b(1) > 520), continue, end
        cf = strrep(F.cls{e}, '-', '_'); if ~isfield(col, cf), cf = 'non_primary'; end
        ls = '-'; if strcmp(cf, 'non_primary'), ls = '--'; end
        plot(ax, [a(c(1)) b(c(1))], [a(c(2)) b(c(2))], ls, 'Color', col.(cf), 'LineWidth', lw.(cf));
    end
    sides = [1 -1]; if isequal(c, [1 3]), sides = 1; end
    for sd = sides
        for h = {hF, hR}
            hh = h{1}; mi = @(q) q(:)' .* [1 sd 1];
            segs = {hh.upper.legPoints(1,:), hh.upper.ballJoint0; hh.upper.legPoints(2,:), hh.upper.ballJoint0; hh.lower.legPoints(1,:), hh.lower.ballJoint0;
                    hh.lower.legPoints(2,:), hh.lower.ballJoint0; hh.tie.inner0, hh.tie.outer0; hh.pushrod.inboardOnArm, hh.bellcrank.pushrodArmPoint0;
                    hh.bellcrank.damperArmPoint0, hh.damper.chassisPoint};
            for q = 1:size(segs, 1), P2 = [mi(segs{q,1}); mi(segs{q,2})]; plot(ax, P2(:, c(1)), P2(:, c(2)), '-', 'Color', [0.22 0.54 0.87 0.7], 'LineWidth', 1); end
        end
    end
    wv = panels{p, 4};
    if ~isempty(wv)
        if wv == 'A', W = wingA; NK = neckA; ST = []; else, W = wingB; NK = neckB; ST = stayB; end
        if isequal(c, [1 3])
            for k = 1:3, fill(ax, W{k}(:,1), W{k}(:,2), [0.2 0.2 0.2], 'FaceAlpha', 0.75, 'EdgeColor', 'k'); end
            plot(ax, NK(:,1), NK(:,2), '-', 'Color', [0.55 0.15 0.6], 'LineWidth', 5);
            if ~isempty(ST), plot(ax, ST(:,1), ST(:,2), '-', 'Color', [0.55 0.15 0.6], 'LineWidth', 2.5); end
            plot(ax, pt(1), pt(3), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [1 0.85 0.2], 'MarkerEdgeColor', 'k');
        else
            zr = [min(W{1}(:,2)) max(W{3}(:,2))];
            for zz = linspace(zr(1), zr(2), 3), plot(ax, [-700 700], [zz zz], '-', 'Color', [0.2 0.2 0.2], 'LineWidth', 4); end
            for sd = [1 -1], plot(ax, sd * pt(2) * [1 1], [pt(3) zr(2) + 15], '-', 'Color', [0.55 0.15 0.6], 'LineWidth', 5); end
            plot(ax, [-700 -700 700 700], [700 1100 1100 700], ':', 'Color', [0.3 0.3 0.8]);
            fill(ax, [-290 -420 -420 -290], [387 387 513 513], [0.9 0.3 0.3], 'FaceAlpha', 0.15, 'EdgeColor', [0.8 0.3 0.3]);
            text(ax, -355, 450, 'muffler', 'FontSize', 7, 'HorizontalAlignment', 'center');
        end
    end
    if isequal(c, [1 3])
        for k = 1:size(lab, 1)
            q = g(lab{k,1}); if q(1) < panels{p,3}(1,1) || q(1) > panels{p,3}(1,2), continue, end
            plot(ax, q(1), q(3), 'k.', 'MarkerSize', 11); text(ax, q(1) + 10, q(3) + 20, lab{k,2}, 'FontSize', 7.5);
        end
    elseif p == 4
        for k = {'BB','PL','PU','F1','F8'}, q = g(k{1}); plot(ax, q(1), q(2), 'k.', 'MarkerSize', 11); text(ax, q(1) + 8, q(2) + 18, lab{strcmp(lab(:,1), k{1}), 2}, 'FontSize', 7.5); end
    end
    xlim(ax, panels{p,3}(1,:)); ylim(ax, panels{p,3}(2,:)); xlabel(ax, 'mm');
end
title(tl, sprintf(['MR003 r3a sketch on PROVISIONAL held-cockpit stations (FH %.0f, bulkhead %.0f, vertical MH %.0f) - K %.0f N m/deg, %.1f kg tubes.' ...
    '  Dotted blue: RW legal box (TE 2061.5, Z 1100); dotted grey: brace line'], g('F1')*[1;0;0], g('BB')*[1;0;0], g('M1')*[1;0;0], R.K, R.mass), 'FontSize', 10);
out = fullfile(root, 'proposals', 'bfe', 'r3a_views.png'); exportgraphics(fig, out, 'Resolution', 105); close(fig); fprintf('saved %s\n', out);

function P = foil(le, c, a)
t = linspace(0, pi, 30); xc = (1 - cos(t)) / 2; yt = 0.6 * (0.2969*sqrt(xc) - 0.126*xc - 0.3516*xc.^2 + 0.2843*xc.^3 - 0.1015*xc.^4);
U = [xc; yt]'; Lw = [fliplr(xc); -fliplr(yt)]'; P0 = [U; Lw] * c; R2 = [cosd(a) -sind(a); sind(a) cosd(a)];
P = (R2 * P0')' + le;
end
