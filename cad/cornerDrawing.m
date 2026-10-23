function H = cornerDrawing(fig, car, corner, opts)
%CORNERDRAWING A dimensioned three-view drawing of one corner at ride
% height (14 Oct 2026): front (Y-Z), side (X-Z) and top (X-Y) views of
% every member with its length, the hardpoints labelled, caster / KPI /
% scrub / trail dimensioned where they are seen, the wheel, the ground and
% the chassis side, plus a coordinate table and (when a structure result
% is given) the tube schedule - the sheet a machinist or a CAD modeller
% works from. cad/exportDrawings.m writes it as PNG and PDF.
%
%   H = cornerDrawing(fig, car, 'front')
%   H = cornerDrawing(fig, car, 'rear', opts)
%     opts.structure   suspensionStructure(car) output (tube schedule column)
%     opts.theme       'light' (default) | 'dark'
%   H.ax (3 views), H.points (hardpoints at ride, mm), H.members (table:
%   member, from, to, length), H.tubes (the schedule when given)
if nargin < 4 || isempty(opts), opts = struct(); end
corner = validatestring(corner, {'front', 'rear'});
car = carDerive(car);
[hpF, hpR] = carHardpoints(car);
if strcmp(corner, 'front'), hp = hpF; else, hp = hpR; end
d = deriveCornerGeometry(hp); p = solveCornerPose(hp, d, 0, 0);
vp = carToVp(car);
dark = strcmp(getfield_or(opts, 'theme', 'light'), 'dark');
if dark, fg = [0.92 0.92 0.92]; bg = [0.1 0.1 0.12]; else, fg = [0.1 0.1 0.1]; bg = [1 1 1]; end
set(fig, 'Color', bg);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% ---- points and members
legsU = wishboneLegPoints(hp.upper); legsL = wishboneLegPoints(hp.lower);
P = struct('UBJ', p.UBJ(:)', 'LBJ', p.LBJ(:)', 'TRO', p.TRO(:)', 'TRI', p.TRI(:)', 'UF', legsU(1, :), 'UR', legsU(2, :), 'LF', legsL(1, :), 'LR', legsL(2, :), 'WC', p.wheelCenter(:)');
members = {'UBJ', 'UF', 'upper front leg'; 'UBJ', 'UR', 'upper rear leg'; 'LBJ', 'LF', 'lower front leg'; 'LBJ', 'LR', 'lower rear leg'; 'TRO', 'TRI', ternary(strcmp(corner, 'front'), 'tie rod', 'toe link')};
if isfield(hp, 'pushrod') && isfield(hp, 'bellcrank') && isfield(hp, 'damper')
    PO = getPushrodInboardPoint(hp, p); thetaBc = solveBellcrank(hp, d, PO);
    P.PO = PO(:)';
    P.RP = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
    P.RD = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
    P.RK = hp.bellcrank.pivot(:)'; P.DC = hp.damper.chassisPoint(:)';
    members = [members; {'PO', 'RP', 'pushrod'; 'RD', 'DC', 'damper'; 'RK', 'RP', 'rocker arm (pushrod)'; 'RK', 'RD', 'rocker arm (damper)'}];
end
kingpin = {'LBJ', 'UBJ', 'kingpin'};
tubes = [];
if isfield(opts, 'structure') && ~isempty(opts.structure), tubes = opts.structure.(corner).tubes; end
tubeOf = containers.Map({'upper front leg', 'upper rear leg', 'lower front leg', 'lower rear leg', 'tie rod', 'toe link', 'pushrod'}, ...
    {'upperFront', 'upperRear', 'lowerFront', 'lowerRear', 'tieRod', 'tieRod', 'pushrod'});
c = vizColors();
colours = containers.Map({'upper front leg', 'upper rear leg', 'lower front leg', 'lower rear leg', 'tie rod', 'toe link', 'pushrod', 'damper', 'rocker arm (pushrod)', 'rocker arm (damper)'}, ...
    {c.front, c.front, c.front, c.front, [0.90 0.50 0.15], [0.90 0.50 0.15], [0.20 0.52 0.90], [0.85 0.70 0.10], [0.20 0.52 0.90], [0.20 0.52 0.90]});
views = {'front view (Y-Z)', [2 3]; 'side view (X-Z)', [1 3]; 'top view (X-Y)', [1 2]};
H.ax = gobjects(1, 3);
R = hp.wheel.staticRadius; W = hp.wheel.width; wc = P.WC;
for v = 1:3
    ax = nexttile(tl, v); H.ax(v) = ax; hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
    ax.Color = bg; ax.XColor = fg; ax.YColor = fg; ax.GridColor = fg * 0.5 + 0.5 * bg;
    dims = views{v, 2};
    % wheel and ground / chassis side
    switch v
        case 1, rectangle(ax, 'Position', [wc(2) - W/2, wc(3) - R, W, 2*R], 'EdgeColor', fg * 0.6 + 0.4 * bg, 'LineStyle', '--'); plot(ax, [vp.chassisSideHalfWidth vp.chassisSideHalfWidth], [0 500], ':', 'Color', fg); text(ax, vp.chassisSideHalfWidth + 5, 480, 'frame side', 'Color', fg, 'FontSize', 7); yline(ax, 0, '-', 'Color', fg);
        case 2, rectangle(ax, 'Position', [wc(1) - R, wc(3) - R, 2*R, 2*R], 'Curvature', [1 1], 'EdgeColor', fg * 0.6 + 0.4 * bg, 'LineStyle', '--'); yline(ax, 0, '-', 'Color', fg);
        case 3, rectangle(ax, 'Position', [wc(1) - R, wc(2) - W/2, 2*R, W], 'EdgeColor', fg * 0.6 + 0.4 * bg, 'LineStyle', '--'); yline(ax, vp.chassisSideHalfWidth, ':', 'Color', fg);
    end
    % members with lengths
    for k = 1:size(members, 1)
        a = P.(members{k, 1}); b = P.(members{k, 2}); nm = members{k, 3};
        plot(ax, [a(dims(1)) b(dims(1))], [a(dims(2)) b(dims(2))], '-', 'Color', colours(nm), 'LineWidth', 2.2);
        if v == 1 || (v == 2 && contains(nm, 'leg')) || (v == 3 && ~contains(nm, 'rocker'))
            lab = sprintf('%.1f', norm(b - a));
            if ~isempty(tubes) && isKey(tubeOf, nm)
                i = find(strcmp(tubes.Member, tubeOf(nm)), 1);
                if ~isempty(i), lab = sprintf('%s  (%.1fx%.2f)', lab, tubes.OD_mm(i), tubes.Wall_mm(i)); end
            end
            m = (a + b) / 2; text(ax, m(dims(1)), m(dims(2)), lab, 'FontSize', 7, 'Color', colours(nm) * 0.8, 'BackgroundColor', bg, 'Margin', 1);
        end
    end
    a = P.(kingpin{1}); b = P.(kingpin{2}); plot(ax, [a(dims(1)) b(dims(1))], [a(dims(2)) b(dims(2))], '-', 'Color', fg * 0.5 + 0.5 * bg, 'LineWidth', 3);
    % points
    f = fieldnames(P);
    for k = 1:numel(f)
        q = P.(f{k}); plot(ax, q(dims(1)), q(dims(2)), 'o', 'MarkerSize', 4, 'MarkerFaceColor', fg, 'Color', fg);
        text(ax, q(dims(1)) + 6, q(dims(2)) + 6, f{k}, 'FontSize', 7, 'Color', fg);
    end
    xlabel(ax, ternary(dims(1) == 1, 'X [mm]  (rearward +)', 'Y [mm]  (outboard +)'), 'Color', fg); ylabel(ax, ternary(dims(2) == 3, 'Z [mm]', 'Y [mm]'), 'Color', fg);
    title(ax, views{v, 1}, 'Color', fg, 'FontWeight', 'normal');
end
% dimensions as subtitles
[casterDeg, kpiDeg, kUp] = computeCasterKPI(p.kingpinDir, hp.side);
cp = p.wheelCenter(:)'; cp(3) = cp(3) - R; [scrub, trail] = computeScrubCasterTrail(p.LBJ, kUp, cp, hp.side);
subtitle(H.ax(1), sprintf('KPI %.2f deg, scrub %.1f mm, kingpin %.0f mm, track/2 %.0f mm', kpiDeg, scrub, norm(P.UBJ - P.LBJ), wc(2)), 'Color', fg, 'FontSize', 8);
subtitle(H.ax(2), sprintf('caster %.2f deg, trail %.1f mm, wheel centre X %.0f Z %.1f mm', casterDeg, trail, wc(1), wc(3)), 'Color', fg, 'FontSize', 8);
L = car.derived.(['linkage' upper(corner(1)) corner(2:end)]);
subtitle(H.ax(3), sprintf('apex upper / lower %.1f / %.1f deg, pivot inclination %.1f / %.1f deg%s', L.apexDeg, L.pivotInclinationDeg, ternary(any(L.apexPlaceholder), ' (70 mm placeholder legs)', '')), 'Color', fg, 'FontSize', 8);
% coordinate table
ax4 = nexttile(tl, 4); axis(ax4, 'off');
f = fieldnames(P); rows = cell(numel(f), 1);
for k = 1:numel(f), q = P.(f{k}); rows{k} = sprintf('%-4s %8.1f %8.1f %8.1f', f{k}, q); end
txt = [{sprintf('%-4s %8s %8s %8s', 'pt', 'X', 'Y', 'Z')}; rows];
if ~isempty(tubes)
    txt = [txt; {''}; {'tube schedule (OD x wall mm, FoS yield / buckling):'}];
    for k = 1:height(tubes), txt{end+1} = sprintf('%-11s %5.1f x %4.2f   %4.1f / %4.1f %s', char(tubes.Member(k)), tubes.OD_mm(k), tubes.Wall_mm(k), tubes.FoS_yield(k), tubes.FoS_buckling(k), ternary(tubes.ok(k), '', 'OUT OF CATALOGUE')); end %#ok<AGROW>
end
text(ax4, 0, 1, txt, 'FontName', 'FixedWidth', 'FontSize', 7.5, 'VerticalAlignment', 'top', 'Color', fg, 'Interpreter', 'none');
title(ax4, 'hardpoints at static ride (left corner; mirror Y for the right)', 'Color', fg, 'FontWeight', 'normal');
title(tl, sprintf('%s corner - %s - %s', upper(corner), getfield_or(car.meta, 'name', 'car'), char(datetime('now', 'Format', 'yyyy-MM-dd'))), 'Color', fg);
H.points = P; H.tubes = tubes;
len = cellfun(@(a, b) norm(P.(b) - P.(a)), members(:, 1), members(:, 2));
H.members = table(string(members(:, 3)), string(members(:, 1)), string(members(:, 2)), len, 'VariableNames', {'Member', 'From', 'To', 'Length_mm'});
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
