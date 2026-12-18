% p012: final re-run (engine lugs R20, D14 bush holes), figures, CSV
c7 = fileread('runs\_dev\cadpack\engine_diff\engine_diff_design.m'); c7 = strrep(c7, 'disc(EL, 18, 36)]', 'disc(EL, 20, 36), disc(EC, 20, 36)]'); c7 = strrep(c7, 'copyfile(''runs\_dev\mass\mrq\in\p011.m'', [out ''engine_diff_design.m'']);', '');
fid = fopen('runs\_dev\cadpack\engine_diff\engine_diff_design_final.m', 'w'); fwrite(fid, c7); fclose(fid); T7 = evalc('eval(c7)'); disp(T7);
cp = ED.cp; ch = ED.chain; K = ko5.rearKO; out = 'runs\_dev\cadpack\engine_diff\'; C3 = ko5.cloud; cc = @(c, r) deal(c(1) + r * cosd(0:5:360), c(2) + r * sind(0:5:360));
% ---- decimated outlines
OL = cell(1, 3); pgs = {rmholes(cp.pg), ED.ft(1).pg, ED.ft(2).pg};
for q = 1:3, [bx, bz] = boundary(pgs{q}); V = [bx(1:end - 1) bz(1:end - 1)]; n = size(V, 1); d = diff([V; V(1, :)]); ang = atan2d(d(:, 2), d(:, 1)); turn = mod(diff([ang(end); ang]) + 180, 360) - 180; len = vecnorm(d, 2, 2);
    keep = false(n, 1); acc = 0; for i = 1:n, acc = acc + turn(i); if abs(turn(i)) > 20 || abs(acc) >= 15, keep(i) = true; acc = 0; end; if len(i) > 10, keep(i) = true; keep(mod(i, n) + 1) = true; end, end
    OL{q} = V(keep, :); fprintf('outline %d: %d -> %d vertices, area ratio %.4f\n', q, n, nnz(keep), polyarea(OL{q}(:, 1), OL{q}(:, 2)) / area(pgs{q})); end
ED.OL = OL;
% ---- figures: carrier plates
sd = struct('name', {'CP-L (left carrier plate)', 'CP-R (right carrier plate)'}, 'file', {'carrier_plate_left.png', 'carrier_plate_right.png'}, 'y', {cp.yL, cp.yR}, 'band', {[40 112], [-150 -60]}, 'lat', {[1 2], [3 4]}, 'boss', {[75.9 66.3], [-73.1 -64.7]});
for s = 1:2
    f = figure('Visible', 'off', 'Position', [50 50 1150 900], 'Color', 'w'); ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
    m = C3(:, 2) > sd(s).band(1) & C3(:, 2) < sd(s).band(2) & C3(:, 1) > 1380; plot(ax, C3(m, 1), C3(m, 3), '.', 'Color', [0.85 0.72 0.72], 'MarkerSize', 3);
    P = K(1).P; m = P(:, 2) > sd(s).band(1) & P(:, 2) < sd(s).band(2); plot(ax, P(m, 1), P(m, 3), '.', 'Color', [0.7 0.78 0.9], 'MarkerSize', 3);
    plot(ax, cp.pg, 'FaceColor', [0.55 0.55 0.55], 'FaceAlpha', 0.55, 'EdgeColor', 'k', 'LineWidth', 1.2);
    [x, z] = cc(ch.B, 62); plot(ax, x, z, 'k--'); [x, z] = cc(ch.SPR, ch.r1); plot(ax, x, z, 'Color', [0 0.5 0]); [x, z] = cc(ch.DIF, ch.r2); plot(ax, x, z, 'Color', [0 0.5 0]);
    for np = {ch.npU, ch.npL}, a = ch.SPR + ch.r1 * np{1}; b = ch.DIF + ch.r2 * np{1}; plot(ax, [a(1) b(1)], [a(2) b(2)], 'Color', [0 0.5 0], 'LineWidth', 1.5); end
    hc = {cp.EC, 7, 'EC bolt'; cp.EL, 7, 'EL bolt'; cp.FH, 4.2, 'FH (M8)'; cp.FL, 4.2, 'FL (M8)'}; for q = 1:4, [x, z] = cc(hc{q, 1}, hc{q, 2}); plot(ax, x, z, 'r', 'LineWidth', 1.2); text(ax, hc{q, 1}(1) + 9, hc{q, 1}(2) + 9, hc{q, 3}, 'Color', 'r', 'FontSize', 9); end
    [x, z] = cc(cp.EC, 14); plot(ax, x, z, 'm:'); [x, z] = cc(cp.EL, 16); plot(ax, x, z, 'm:');
    plot(ax, ch.DIF(1), ch.DIF(2), 'b+', 'MarkerSize', 12, 'LineWidth', 1.5); text(ax, ch.DIF(1) + 4, ch.DIF(2) + 7, 'diff centre (model)', 'Color', 'b', 'FontSize', 8);
    plot(ax, ch.B(1), ch.B(2), 'kx', 'MarkerSize', 9); plot(ax, [ch.PdNew(1) ch.PdWorn(1)], [ch.PdNew(2) ch.PdWorn(2)], 'bo', 'MarkerSize', 5); text(ax, ch.B(1) - 60, ch.B(2) - 12, 'bore D100, ecc. centre range (o)', 'FontSize', 8);
    plot(ax, ch.SPR(1), ch.SPR(2), '+', 'Color', [0 0.5 0], 'MarkerSize', 10); text(ax, ch.SPR(1) - 30, ch.SPR(2) + 42, 'countershaft sprocket 13T', 'Color', [0 0.5 0], 'FontSize', 8);
    text(ax, ch.DIF(1) + 30, ch.DIF(2) - 120, sprintf('driven sprocket 52T, Y = %.1f', ch.yCh), 'Color', [0 0.5 0], 'FontSize', 8);
    for q = sd(s).lat, [x, z] = cc(ED.LX(q, 1:2), ED.LX(q, 3)); plot(ax, x, z, 'Color', [0.1 0.3 0.8], 'LineWidth', 1.5); text(ax, ED.LX(q, 1) + 18, ED.LX(q, 2), ['lateral ' ED.latNames{q}], 'Color', [0.1 0.3 0.8], 'FontSize', 8); end
    zz = [68.7 421]; xp = 1729.3 - 7.5 * (zz - 68.7) / 352.3; plot(ax, xp - 15.875, zz, 'Color', [0.1 0.3 0.8]); plot(ax, xp + 15.875, zz, 'Color', [0.1 0.3 0.8]); text(ax, 1735, 250, 'post DL-DH (31.75)', 'Color', [0.1 0.3 0.8], 'FontSize', 8, 'Rotation', 90);
    for q = {cp.FH, cp.FL}, h = q{1}; xs = 1729.3 - 7.5 * (h(2) - 68.7) / 352.3 - 15.875; plot(ax, [h(1) xs xs h(1)], [h(2) + 14, h(2) + 20, h(2) - 20, h(2) - 14], 'Color', [0.9 0.5 0], 'LineWidth', 1.5); end
    title(ax, sprintf('%s: side view (X rearward, Z up), plate Y %.1f .. %.1f, 8 mm 7075-T651; engine boss ends Y %.1f (upper) / %.1f (lower)', sd(s).name, sd(s).y, sd(s).boss), 'FontSize', 10);
    xlabel(ax, 'X (mm)'); ylabel(ax, 'Z (mm)'); xlim(ax, [1400 1790]); ylim(ax, [30 560]);
    text(ax, 1405, 45, 'grey: plate; red: holes; magenta dotted: engine bosses; green: chain line / pitch circles; blue: frame tubes; orange: frame tabs; pink / light blue dots: engine / diff CAD within the Y band', 'FontSize', 7);
    exportgraphics(f, [out sd(s).file], 'Resolution', 110); close(f);
end
% ---- figures: front tabs
ff = {'front_tab_right.png', 'front_tab_left.png'};
for k = 1:2, t = ED.ft(k); f = figure('Visible', 'off', 'Position', [50 50 900 800], 'Color', 'w'); ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
    o = t.sg * (C3(:, 2) - t.P(2)); m = o > -12 & o < 40 & hypot(C3(:, 1) - t.P(1), C3(:, 3) - t.P(3)) < 130; scatter(ax, C3(m, 1), C3(m, 3), 6, o(m), 'filled'); cb = colorbar(ax); cb.Label.String = 'engine CAD: mm outboard of the boss face'; clim(ax, [-12 12]);
    plot(ax, t.pg, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.45, 'EdgeColor', 'k', 'LineWidth', 1.3);
    [x, z] = cc(t.P([1 3]), 5.25); plot(ax, x, z, 'r', 'LineWidth', 1.3); [x, z] = cc(t.P([1 3]), t.Rb); plot(ax, x, z, 'm:', 'LineWidth', 1.2); [x, z] = cc(t.P([1 3]), 11); plot(ax, x, z, 'r--');
    [x, z] = cc(t.Ls([1 3]), 15.875); plot(ax, x, z, 'b', 'LineWidth', 1.3); [x, z] = cc(t.Lt([1 3]), 12.7); plot(ax, x, z, 'b', 'LineWidth', 1.3);
    plot(ax, [t.Ls(1) t.M8(1)], [t.Ls(3) t.M8(3)], 'b-.'); plot(ax, [t.Lt(1) t.ME(1)], [t.Lt(3) t.ME(3)], 'b-.'); plot(ax, [1218.1 1218.1], [280 420], 'Color', [0.1 0.3 0.8], 'LineWidth', 4);
    text(ax, t.M8(1) + 3, t.M8(3), 'M8', 'FontSize', 9); text(ax, t.ME(1) + 3, t.ME(3), 'ME', 'FontSize', 9); text(ax, t.Ls(1) - 12, t.Ls(3) + 22, 'stub 31.75', 'Color', 'b', 'FontSize', 8); text(ax, t.Lt(1) - 12, t.Lt(3) - 19, 'strut 25.4', 'Color', 'b', 'FontSize', 8);
    title(ax, sprintf('%s: view along Y (X rearward, Z up); tab 10 mm S355, Y %.1f .. %.1f; boss face Y %.1f', t.name, t.yi, t.yo, t.P(2)), 'FontSize', 10); xlabel(ax, 'X (mm)'); ylabel(ax, 'Z (mm)');
    xlim(ax, [t.P(1) - 90, t.P(1) + 90]); ylim(ax, [t.P(3) - 100, t.P(3) + 80]); text(ax, t.P(1) - 88, t.P(3) - 95, 'red: bolt hole, dashed = bolt-head corridor r 11; magenta: boss face; blue: tube landings, dash-dot = tube axes to the hoop leg (thick line)', 'FontSize', 7);
    exportgraphics(f, [out ff{k}], 'Resolution', 110); close(f);
end
% ---- CSV of points
R = cell(0, 6); A = @(R, p, n, x, y, z, note) [R; {p, n, x, y, z, note}];
sn = {'CP-L', cp.yL(1), cp.yL(2); 'CP-R', cp.yR(2), cp.yR(1)}; hn = {'EC', cp.EC, 'engine upper bolt, plate hole D14 H7 for the bush/spacer spigot'; 'EL', cp.EL, 'engine lower bolt, plate hole D14 H7'; 'FH', cp.FH, 'frame tab bolt high, D8.4'; 'FL', cp.FL, 'frame tab bolt low, D8.4'; 'BORE', cp.B, 'bore D100 H7 centre (eccentric carrier)'};
for s = 1:2, for q = 1:5, R = A(R, sn{s, 1}, [hn{q, 1} '_IN'], hn{q, 2}(1), sn{s, 2}, hn{q, 2}(2), [hn{q, 3} '; engine-side face']); R = A(R, sn{s, 1}, [hn{q, 1} '_OUT'], hn{q, 2}(1), sn{s, 3}, hn{q, 2}(2), 'outboard face'); end
    for i = 1:size(OL{1}, 1), R = A(R, sn{s, 1}, sprintf('OUT%03d', i), OL{1}(i, 1), sn{s, 2}, OL{1}(i, 2), sprintf('outline vertex on the engine-side face; u=%.2f v=%.2f from EL', OL{1}(i, :) - cp.EL)); end
    R = A(R, ['ECC-' sn{s, 1}(4)], 'DIFF_C_NEW', ch.PdNew(1), sn{s, 3}, ch.PdNew(2), sprintf('diff axis with a new 60-link chain (eccentric at %.0f deg)', ch.thNew)); R = A(R, ['ECC-' sn{s, 1}(4)], 'DIFF_C_WORN', ch.PdWorn(1), sn{s, 3}, ch.PdWorn(2), sprintf('diff axis at 1 %% chain wear (eccentric at %.0f deg)', ch.thWorn));
    for q = {'FH', cp.FH; 'FL', cp.FL}', h = q{2}; xs = 1729.3 - 7.5 * (h(2) - 68.7) / 352.3 - 15.875; yt = sn{s, 2} - sign(sn{s, 2}) * 2; nm = ['TAB-' q{1} '-' sn{s, 1}(4)];
        R = A(R, nm, 'HOLE', h(1), yt, h(2), 'tab mid-plane (4 mm tab on the engine-side face of the plate), D8.4'); R = A(R, nm, 'WELD_A', xs, yt, h(2) + 20, 'tab root on the post surface'); R = A(R, nm, 'WELD_B', xs, yt, h(2) - 20, 'tab root on the post surface'); end
end
R = A(R, 'BU-LU', 'AXIS_A', cp.EC(1), 75.9, cp.EC(2), 'left upper boss end'); R = A(R, 'BU-LU', 'AXIS_B', cp.EC(1), 86.9, cp.EC(2), 'top-hat bush: spigot D14 x 7.5 in the plate, flange D28 x 3 outboard');
R = A(R, 'SP-LL', 'AXIS_A', cp.EL(1), 66.3, cp.EL(2), 'left lower boss end'); R = A(R, 'SP-LL', 'AXIS_B', cp.EL(1), 75.9, cp.EL(2), 'spacer D28 x 9.6 + spigot D14 x 7.5');
R = A(R, 'SP-RU', 'AXIS_A', cp.EC(1), -73.1, cp.EC(2), 'right upper boss end'); R = A(R, 'SP-RU', 'AXIS_B', cp.EC(1), -118, cp.EC(2), 'spacer D28 x 44.9 + spigot D14 x 7.5');
R = A(R, 'SP-RL', 'AXIS_A', cp.EL(1), -64.7, cp.EL(2), 'right lower boss end'); R = A(R, 'SP-RL', 'AXIS_B', cp.EL(1), -118, cp.EL(2), 'spacer D28 x 53.3 + spigot D14 x 7.5');
R = A(R, 'BOLT-RU', 'AXIS_A', cp.EC(1), 86.9, cp.EC(2), 'M10 through-bolt, under head (left)'); R = A(R, 'BOLT-RU', 'AXIS_B', cp.EC(1), -126, cp.EC(2), 'under washer / nut (right)');
R = A(R, 'BOLT-RL', 'AXIS_A', cp.EL(1), 83.9, cp.EL(2), 'M10 through-bolt, under head (left)'); R = A(R, 'BOLT-RL', 'AXIS_B', cp.EL(1), -126, cp.EL(2), 'under washer / nut (right)');
for k = 1:2, t = ED.ft(k); n = t.name; R = A(R, n, 'BOLT_BOSS', t.P(1), t.P(2), t.P(3), 'boss outer face (engine CAD circle fit)'); R = A(R, n, 'BOLT_IN', t.P(1), t.yi, t.P(3), 'tab inner face, hole D10.5'); R = A(R, n, 'BOLT_OUT', t.P(1), t.yo, t.P(3), 'tab outer face');
    R = A(R, n, 'STUB_LAND', t.Ls(1), t.Ls(2), t.Ls(3), 'stub 31.75 x 1.245 axis on the tab outer face'); R = A(R, n, 'STUB_FRAME', t.M8(1), t.M8(2), t.M8(3), 'frame node M8'); R = A(R, n, 'STRUT_LAND', t.Lt(1), t.Lt(2), t.Lt(3), 'strut 25.4 x 1.245 axis on the tab outer face'); R = A(R, n, 'STRUT_FRAME', t.ME(1), t.ME(2), t.ME(3), 'frame node ME');
    for i = 1:size(OL{k + 1}, 1), R = A(R, n, sprintf('OUT%03d', i), OL{k + 1}(i, 1), t.yi, OL{k + 1}(i, 2), sprintf('outline vertex on the inner face; u=%.2f v=%.2f from the bolt', OL{k + 1}(i, :) - t.P([1 3]))); end
end
R = A(R, 'REF', 'DIFF_C_MODEL', ch.DIF(1), r61.I.S.diff.y, ch.DIF(2), 'diff centre in the frame model'); R = A(R, 'REF', 'SPROCKET_FRONT', ch.SPR(1), ch.yCh, ch.SPR(2), sprintf('countershaft sprocket centre, 13T pitch radius %.2f', ch.r1));
R = A(R, 'REF', 'SPROCKET_REAR', ch.DIF(1), ch.yCh, ch.DIF(2), sprintf('driven sprocket centre (model), 52T pitch radius %.2f, chain plane Y %.1f', ch.r2, ch.yCh));
fid = fopen([out 'engine_diff_points.csv'], 'w'); fprintf(fid, 'PART,POINT_NAME,x,y,z,note\n'); for i = 1:size(R, 1), fprintf(fid, '%s,%s,%.2f,%.2f,%.2f,"%s"\n', R{i, :}); end; fclose(fid); fprintf('CSV rows %d\n', size(R, 1));
ED.csvRows = size(R, 1); save([out 'ed_design.mat'], 'ED'); d = dir(out); disp({d.name});
