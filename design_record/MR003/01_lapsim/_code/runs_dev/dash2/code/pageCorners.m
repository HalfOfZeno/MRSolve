function P = pageCorners(parent)
%PAGECORNERS Corners & kinematics page of MRSolve (DESIGN.md section 4, page 3; milestone M3; 20 Nov 2026).
% Answers: where every suspension and actuation hardpoint sits (both sides, on the frame), what the corner metrics of
% the two corner runs are, what the rocker / pushrod / damper actuation gives (motion ratio, progression, travel, load
% ratios), how much room each actuation part has to the real frame tubes (and what the previous corners had on the
% same check), and what the rear half shaft does over the wheel travel.
% Reads the 'cornersPack' stage view (viewCornersPack via RunStore.view) of run A; run B (same stage) is shown beside A
% in every table and as an outline in the 3-D view. Never solves or reads files.
% Not on this page (not stored by the corner runs): pose grids, instant-centre / roll-centre migration and curves of
% the metrics over travel, roll and steer.
g = uigridlayout(parent, [2 1]); g.RowHeight = {30, '1x'};
ui.note = uilabel(g, 'Text', '');
ui.tabs = uitabgroup(g);
% ---- 3-D
ui.tabScene = uitab(ui.tabs, 'Title', '3-D hardpoints');
t1 = uigridlayout(ui.tabScene, [2 1]); t1.RowHeight = {26, '1x'};
tb = uigridlayout(t1, [1 5]); tb.Padding = [0 0 0 0]; tb.ColumnWidth = {40, 150, 80, 110, '1x'};
uilabel(tb, 'Text', 'Show');
ui.axle = uidropdown(tb, 'Items', {'both axles', 'front axle', 'rear axle'}, 'ItemsData', {'both', 'front', 'rear'}, 'Value', 'both');
ui.showFrame = uicheckbox(tb, 'Text', 'frame', 'Value', true);
ui.showB = uicheckbox(tb, 'Text', 'run B outline', 'Value', true);
uilabel(tb, 'Text', '');
ui.ax3 = uiaxes(t1);
% ---- hardpoints
ui.tabPoints = uitab(ui.tabs, 'Title', 'Hardpoints');
ui.points = uitable(uigridlayout(ui.tabPoints, [1 1]), 'ColumnSortable', true);
% ---- kinematics
ui.tabKin = uitab(ui.tabs, 'Title', 'Corner metrics');
ui.kin = uitable(uigridlayout(ui.tabKin, [1 1]));
% ---- actuation
ui.tabAct = uitab(ui.tabs, 'Title', 'Actuation');
t4 = uigridlayout(ui.tabAct, [2 2]); t4.RowHeight = {'1.6x', '1x'};
ui.act = uitable(t4); ui.act.Layout.Row = [1 2]; ui.act.Layout.Column = 1;
ui.axAct = uiaxes(t4); ui.axAct.Layout.Row = 1; ui.axAct.Layout.Column = 2;
ui.moved = uitable(t4); ui.moved.Layout.Row = 2; ui.moved.Layout.Column = 2;
% ---- clearances
ui.tabClear = uitab(ui.tabs, 'Title', 'Clearances');
t5 = uigridlayout(ui.tabClear, [2 1]); t5.RowHeight = {'2x', '1x'};
ui.clear = uitable(t5); ui.gaps = uitable(t5);
% ---- half shaft and rules
ui.tabShaft = uitab(ui.tabs, 'Title', 'Half shaft & rule re-check');
t6 = uigridlayout(ui.tabShaft, [2 2]); t6.RowHeight = {22, '1x'};
ui.shaftNote = uilabel(t6, 'Text', ''); ui.shaftNote.Layout.Row = 1; ui.shaftNote.Layout.Column = [1 2];
ui.axShaft = uiaxes(t6); ui.recheck = uitable(t6, 'ColumnSortable', true);
% ---- record
ui.tabRecord = uitab(ui.tabs, 'Title', 'Record & documents');
t7 = uigridlayout(ui.tabRecord, [3 1]); t7.RowHeight = {'1x', 26, '1x'};
ui.summary = uitable(t7);
b7 = uigridlayout(t7, [1 2]); b7.Padding = [0 0 0 0]; b7.ColumnWidth = {110, '1x'};
uilabel(b7, 'Text', 'Table of the note');
ui.doc = uidropdown(b7, 'Items', {'-'});
ui.docTable = uitable(t7);

state = struct('VA', [], 'VB', []);
ui.axle.ValueChangedFcn = @(~, ~) draw3();
ui.showFrame.ValueChangedFcn = @(~, ~) draw3();
ui.showB.ValueChangedFcn = @(~, ~) draw3();
ui.doc.ValueChangedFcn = @(~, ~) fillDoc();
P = struct('title', 'Corners & kinematics', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [VA, st] = store.view(runA, 'cornersPack');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage cornersPack: %s in run %s (import solveline, stage cornersPack: the corner record import).', st, runA);
            clearAll(); return
        end
        state.VA = VA;
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'cornersPack'); if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = VA;
        txt = sprintf('%s | corners %s | motion ratio %.3f front / %.3f rear | progression %.3f / %.3f | usable travel %.1f / %.1f mm', V.specId, V.label, ...
            V.num.motionRatio, V.num.progression, V.num.usableTravel);
        if ~isempty(state.VB), txt = sprintf('%s | B: %s, motion ratio %.3f / %.3f', txt, state.VB.label, state.VB.num.motionRatio); end
        ui.note.Text = txt;
        draw3(); fillPoints(); fillSides(); drawAct(); drawShaft(); fillRecord();
    end

    function draw3()
        V = state.VA; ax = ui.ax3; cla(ax, 'reset'); if isempty(V), return, end
        hold(ax, 'on'); want = ui.axle.Value;
        sel = @(a) strcmp(want, 'both') | strcmp(a, want);
        if ui.showFrame.Value, lines3(ax, V.frame.A, V.frame.B, [0.72 0.72 0.72], 1.2, '-', 'frame tubes (skeleton)'); end
        if ui.showB.Value && ~isempty(state.VB)
            b = state.VB.links; s = sel(b.axle);
            lines3(ax, b.A(s, :), b.B(s, :), [0.4 0.4 0.4], 0.9, '--', sprintf('run B links (%s)', state.VB.label));
        end
        L = V.links; s = sel(L.axle);
        grp = {'SUSPENSION', 'ACTUATION'}; col = [0.20 0.45 0.75; 0.85 0.45 0.15]; nm = {'wishbones, tie rods, toe links, uprights', 'pushrods, rockers, dampers'};
        for q = 1:2
            k = s & strcmp(L.group, grp{q}); if ~any(k), continue, end
            lines3(ax, L.A(k, :), L.B(k, :), col(q, :), 2, '-', sprintf('%s (%d links)', nm{q}, nnz(k)));
        end
        other = s & ~ismember(L.group, grp);
        if any(other), lines3(ax, L.A(other, :), L.B(other, :), [0.3 0.3 0.3], 1.5, '-', 'other links'); end
        Pt = V.points; s = sel(Pt.axle);
        gp = {'PICKUP', 'OUTBOARD', 'ACTUATION', 'WHEEL'}; mk = {'o', 's', 'd', 'p'};
        gn = {'chassis pickups', 'outboard points', 'actuation points', 'wheel centres'};
        for q = 1:numel(gp)
            k = s & strcmp(Pt.group, gp{q}); if ~any(k), continue, end
            plot3(ax, Pt.xyz(k, 1), Pt.xyz(k, 2), Pt.xyz(k, 3), mk{q}, 'MarkerSize', 6, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.1 0.1 0.1], ...
                'DisplayName', sprintf('%s (%d)', gn{q}, nnz(k)));
        end
        hold(ax, 'off'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, -38, 22);
        if any(s)
            lo = min(Pt.xyz(s, :), [], 1) - 120; hi = max(Pt.xyz(s, :), [], 1) + 120;
            if ~strcmp(want, 'both'), xlim(ax, [lo(1) hi(1)]); ylim(ax, [lo(2) hi(2)]); zlim(ax, [max(0, lo(3)) hi(3)]); end
        end
        xlabel(ax, 'X (mm, rearward)'); ylabel(ax, 'Y (mm, left)'); zlabel(ax, 'Z (mm)');
        title(ax, sprintf('%s corners %s at static ride', V.specId, V.label), 'Interpreter', 'none');
        legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
    end

    function fillPoints()
        V = state.VA; Pt = V.points;
        T = table(Pt.name, Pt.axle, Pt.group, round(Pt.xyz(:, 1), 3), round(Pt.xyz(:, 2), 3), round(Pt.xyz(:, 3), 3), ...
            'VariableNames', {'point', 'axle', 'group', 'x_mm', 'y_mm', 'z_mm'});
        if ~isempty(state.VB)
            b = state.VB.points; [tf, i] = ismember(Pt.name, b.name); XB = nan(numel(Pt.name), 3); XB(tf, :) = b.xyz(i(tf), :);
            T.x_B = round(XB(:, 1), 3); T.y_B = round(XB(:, 2), 3); T.z_B = round(XB(:, 3), 3); T.moved_A_from_B_mm = round(vecnorm(Pt.xyz - XB, 2, 2), 2);
        end
        ui.points.Data = T;
    end

    function fillSides()
        V = state.VA; B = state.VB;
        ui.kin.Data = sideTable(V.kin, {'item', 'front', 'rear'}, {'corner metric (as stored by the run)', ['front ' V.axles(1).label], ['rear ' V.axles(2).label]}, pick(B, 'kin'));
        ui.act.Data = sideTable(V.act, {'item', 'front', 'rear'}, {'actuation metric (as stored by the check)', ['front ' V.axles(1).label], ['rear ' V.axles(2).label]}, pick(B, 'act'));
        ui.clear.Data = sideTable(V.clear, {'item', 'front', 'rear', 'frontOld', 'rearOld'}, {'clearance check on the real frame tubes (mm)', ['front ' V.axles(1).label], ...
            ['rear ' V.axles(2).label], 'front, previous corners', 'rear, previous corners'}, pick(B, 'clear'));
        ui.gaps.Data = sideTable(V.linkGaps, {'item', 'front', 'rear'}, {'centre-line gaps to the links (mm) and nearest pickups', ['front ' V.axles(1).label], ['rear ' V.axles(2).label]}, pick(B, 'linkGaps'));
        m = V.moved;
        if isempty(m), ui.moved.Data = table();
        else
            o = round(vertcat(m.old), 2); n = round(vertcat(m.new), 2);
            ui.moved.Data = table({m.name}', o(:, 1), o(:, 2), o(:, 3), n(:, 1), n(:, 2), n(:, 3), round([m.moved_mm]', 2), ...
                'VariableNames', {'point', 'x_old', 'y_old', 'z_old', 'x_new', 'y_new', 'z_new', 'moved_mm'});
        end
    end

    function drawAct()
        V = state.VA; ax = ui.axAct; cla(ax, 'reset');
        f = {'motionRatio', 'progression', 'pivotLoadRatio'}; nm = {'motion ratio', 'progression', 'pivot load ratio'};
        M = cell2mat(cellfun(@(k) V.num.(k)(:)', f', 'UniformOutput', false)); lg = {['front ' V.axles(1).label], ['rear ' V.axles(2).label]};
        if ~isempty(state.VB)
            M = [M, cell2mat(cellfun(@(k) state.VB.num.(k)(:)', f', 'UniformOutput', false))];
            lg = [lg, {['B front ' state.VB.axles(1).label], ['B rear ' state.VB.axles(2).label]}];
        end
        h = bar(ax, M); C = [0.20 0.45 0.75; 0.85 0.45 0.15; 0.55 0.70 0.88; 0.95 0.72 0.50];
        for k = 1:numel(h), h(k).FaceColor = C(k, :); end
        ax.XTick = 1:numel(f); ax.XTickLabel = nm; grid(ax, 'on'); legend(ax, lg, 'Location', 'northwest', 'Interpreter', 'none');
        title(ax, 'actuation, as stored (damper / wheel; +25 / -25 mm; per unit wheel load)');
    end

    function drawShaft()
        V = state.VA; ax = ui.axShaft; cla(ax, 'reset');
        ui.recheck.Data = V.recheck;
        cv = V.cv;
        if isempty(cv), ui.shaftNote.Text = 'No half-shaft record in this run (the corner run output was not in the stage cache at import).'; return, end
        ui.shaftNote.Text = sprintf('Rear half shaft from %s | rule re-check at the solved stations: %s', V.files.cv, V.recheckSource);
        hold(ax, 'on');
        yyaxis(ax, 'left');
        plot(ax, cv.travel_mm, cv.inboard_deg, '-', 'LineWidth', 1.6, 'DisplayName', 'inboard joint');
        plot(ax, cv.travel_mm, cv.outboard_deg, '--', 'LineWidth', 1.6, 'DisplayName', 'outboard joint');
        if isfield(cv, 'limits') && isfield(cv.limits, 'articulationMax_deg')
            yline(ax, cv.limits.articulationMax_deg, ':', sprintf('limit %g deg', cv.limits.articulationMax_deg), 'HandleVisibility', 'off');
        end
        ylabel(ax, 'joint articulation (deg)');
        yyaxis(ax, 'right'); plot(ax, cv.travel_mm, cv.plunge_mm, '-', 'LineWidth', 1.2, 'DisplayName', 'plunge'); ylabel(ax, 'plunge (mm)');
        hold(ax, 'off'); grid(ax, 'on'); xlabel(ax, 'wheel travel (mm, + bump)'); legend(ax, 'Location', 'north');
        title(ax, sprintf('rear half shaft: up to %.1f deg inboard, %.1f deg outboard; length %.1f mm', cv.maxInboard_deg, cv.maxOutboard_deg, cv.length_mm));
    end

    function fillRecord()
        V = state.VA; s = V.summary;
        ui.summary.Data = table({s.quantity}', cellfun(@txt, {s.value}', 'UniformOutput', false), {s.unit}', {s.source}', ...
            'VariableNames', {'quantity', 'value', 'unit', 'source'});
        d = V.docs;
        if isempty(d), ui.doc.Items = {'-'}; ui.docTable.Data = table(); return, end
        nm = arrayfun(@(k) sprintf('%d  %s | %s%s  (%d rows)', k, d(k).doc, d(k).section, tern(isempty(d(k).sub), '', [' | ' d(k).sub]), size(d(k).rows, 1)), ...
            1:numel(d), 'UniformOutput', false);
        ui.doc.Items = nm; ui.doc.ItemsData = 1:numel(d); ui.doc.Value = 1;
        fillDoc();
    end

    function fillDoc()
        V = state.VA; if isempty(V) || isempty(V.docs) || ~isnumeric(ui.doc.Value), return, end
        d = V.docs(ui.doc.Value);
        ui.docTable.Data = d.rows; ui.docTable.ColumnName = d.columns;
    end

    function clearAll()
        for a = [ui.ax3, ui.axAct, ui.axShaft], cla(a, 'reset'); end
        for t = [ui.points, ui.kin, ui.act, ui.moved, ui.clear, ui.gaps, ui.recheck, ui.summary, ui.docTable], t.Data = table(); end
        ui.shaftNote.Text = '';
    end
end

% ================================================================================================= local helpers
function T = sideTable(R, fields, names, RB)
% rows of a view table as a uitable table; run B's front / rear values beside A's, matched by the item name
if isempty(R), T = table(); return, end
c = cell(numel(R), numel(fields));
for k = 1:numel(fields), c(:, k) = {R.(fields{k})}'; end
T = cell2table(c, 'VariableNames', names);
if ~isempty(RB)
    [tf, i] = ismember({R.item}, {RB.item}); fb = repmat({''}, numel(R), 1); rb = fb;
    fb(tf) = {RB(i(tf)).front}; rb(tf) = {RB(i(tf)).rear};
    T.('front, run B') = fb; T.('rear, run B') = rb;
end
end

function R = pick(B, f)
if isempty(B), R = []; else, R = B.(f); end
end

function h = lines3(ax, A, B, colour, width, style, name)
n = size(A, 1);
X = [A(:, 1), B(:, 1), nan(n, 1)]'; Y = [A(:, 2), B(:, 2), nan(n, 1)]'; Z = [A(:, 3), B(:, 3), nan(n, 1)]';
h = plot3(ax, X(:), Y(:), Z(:), style, 'Color', colour, 'LineWidth', width, 'DisplayName', name);
end

function s = txt(v)
if ischar(v), s = v;
elseif isstring(v), s = char(v);
elseif isnumeric(v) && isscalar(v)
    if isnan(v), s = ''; elseif abs(v - round(v)) < 1e-9 && abs(v) < 1e9, s = sprintf('%d', round(v)); else, s = sprintf('%.5g', v); end
else, s = mat2str(v, 4);
end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
