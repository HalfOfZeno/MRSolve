function P = pageStructure(parent)
%PAGESTRUCTURE Structure page of MRSolve (DESIGN.md section 4, page 8; milestone M5; 20 Nov 2026).
% Answers: what the frame is (every element: tube size, class, mass), whether each element is safe in the 14 load cases
% (static utilisation with and without gusset credit, buckling, the governing case), where the mass and the torsional
% stiffness come from (engine in / out), where the gussets and the pickup tabs sit, what the tabs and the engine /
% diff mounts carry in each case, and which rule, clearance and tab flags are open.
% Reads the 'frameStructure' stage view (viewFrameStructure via RunStore.view) of run A; run B (same stage) is shown
% beside A: headline rows, tube and utilisation per element, an outline in the 3-D view. Never solves or reads files.
KEYS = {'size', 'cls', 'utilG', 'util', 'buck', 'share'};
ITEMS = {'Tube size', 'Class (rule role)', 'Static utilisation, gusset-credit column (utilG)', ...
    'Static utilisation, no gusset credit', 'Buckling utilisation', 'Torsion strain-energy share (engine in)'};
g = uigridlayout(parent, [2 1]); g.RowHeight = {30, '1x'};
ui.note = uilabel(g, 'Text', '');
ui.tabs = uitabgroup(g);
% ---- 3-D frame
ui.tabFrame = uitab(ui.tabs, 'Title', '3-D frame');
t1 = uigridlayout(ui.tabFrame, [2 1]); t1.RowHeight = {26, '1x'};
bar = uigridlayout(t1, [1 9]); bar.Padding = [0 0 0 0]; bar.ColumnWidth = {45, 300, 35, 360, 75, 55, 95, 115, 110};
uilabel(bar, 'Text', 'Colour');
ui.colour = uidropdown(bar, 'Items', ITEMS, 'ItemsData', KEYS, 'Value', 'size');
uilabel(bar, 'Text', 'Case');
ui.kase = uidropdown(bar, 'Items', {'worst of the load cases'}, 'ItemsData', 0, 'Value', 0);
ui.showGussets = uicheckbox(bar, 'Text', 'gussets', 'Value', true);
ui.showTabs = uicheckbox(bar, 'Text', 'tabs', 'Value', true);
ui.showLinks = uicheckbox(bar, 'Text', 'suspension', 'Value', false);
ui.showContext = uicheckbox(bar, 'Text', 'engine / plates', 'Value', false);
ui.showB = uicheckbox(bar, 'Text', 'run B outline', 'Value', true);
ui.ax3 = uiaxes(t1);
% ---- members
ui.tabMembers = uitab(ui.tabs, 'Title', 'Members');
t2 = uigridlayout(ui.tabMembers, [2 1]); t2.RowHeight = {26, '1x'};
b2 = uigridlayout(t2, [1 3]); b2.Padding = [0 0 0 0]; b2.ColumnWidth = {45, 200, '1x'};
uilabel(b2, 'Text', 'Class');
ui.clsFilter = uidropdown(b2, 'Items', {'all classes'}, 'Value', 'all classes');
ui.membersNote = uilabel(b2, 'Text', '');
ui.members = uitable(t2, 'ColumnSortable', true);
% ---- load cases
ui.tabCases = uitab(ui.tabs, 'Title', 'Load cases');
t3 = uigridlayout(ui.tabCases, [2 2]); t3.RowHeight = {26, '1x'}; t3.ColumnWidth = {'1.2x', '1x'};
b3 = uigridlayout(t3, [1 2]); b3.Padding = [0 0 0 0]; b3.ColumnWidth = {70, 360}; b3.Layout.Row = 1; b3.Layout.Column = [1 2];
uilabel(b3, 'Text', 'Heat map');
ui.caseMode = uidropdown(b3, 'Items', {'static utilisation, no gusset credit', 'static utilisation at the gusset tips', 'buckling utilisation'}, ...
    'ItemsData', {'util', 'tip', 'buck'}, 'Value', 'util');
ui.cases = uitable(t3); ui.cases.Layout.Row = 2; ui.cases.Layout.Column = 1;
ui.axCases = uiaxes(t3); ui.axCases.Layout.Row = 2; ui.axCases.Layout.Column = 2;
% ---- mass and stiffness
ui.tabMass = uitab(ui.tabs, 'Title', 'Mass & stiffness');
t4 = uigridlayout(ui.tabMass, [2 3]); t4.RowHeight = {'1x', 170};
ui.axSize = uiaxes(t4); ui.axClass = uiaxes(t4); ui.axShare = uiaxes(t4);
ui.massTable = uitable(t4); ui.massTable.Layout.Row = 2; ui.massTable.Layout.Column = [1 2];
ui.kTable = uitable(t4); ui.kTable.Layout.Row = 2; ui.kTable.Layout.Column = 3;
% ---- gussets and flags
ui.tabFlags = uitab(ui.tabs, 'Title', 'Gussets & flags');
t5 = uigridlayout(ui.tabFlags, [1 2]); t5.ColumnWidth = {'1x', '2x'};
ui.gussets = uitable(t5); ui.flags = uitable(t5);
% ---- tabs and pickup loads
ui.tabTabs = uitab(ui.tabs, 'Title', 'Tabs & pickup loads');
t6 = uigridlayout(ui.tabTabs, [3 2]); t6.RowHeight = {'1x', 26, '1x'};
ui.tabTable = uitable(t6, 'ColumnSortable', true); ui.tabTable.Layout.Row = 1; ui.tabTable.Layout.Column = [1 2];
b6 = uigridlayout(t6, [1 2]); b6.Padding = [0 0 0 0]; b6.ColumnWidth = {110, 330}; b6.Layout.Row = 2; b6.Layout.Column = [1 2];
uilabel(b6, 'Text', 'Pickup force');
ui.loadMode = uidropdown(b6, 'Items', {'as computed in the case (F_N)', 'design value (F_design_N = factor x F_N)'}, ...
    'ItemsData', {'F_N', 'F_design_N'}, 'Value', 'F_design_N');
ui.axLoads = uiaxes(t6); ui.axLoads.Layout.Row = 3; ui.axLoads.Layout.Column = 1;
ui.loadTable = uitable(t6, 'ColumnSortable', true); ui.loadTable.Layout.Row = 3; ui.loadTable.Layout.Column = 2;
% ---- engine / diff mounts
ui.tabMounts = uitab(ui.tabs, 'Title', 'Engine / diff mounts');
t7 = uigridlayout(ui.tabMounts, [1 2]);
ui.axMounts = uiaxes(t7); ui.mounts = uitable(t7, 'ColumnSortable', true);
% ---- record and documents
ui.tabRecord = uitab(ui.tabs, 'Title', 'Record & documents');
t8 = uigridlayout(ui.tabRecord, [4 1]); t8.RowHeight = {'1.3x', 80, 26, '1x'};
ui.summary = uitable(t8);
ui.score = uitextarea(t8, 'Editable', 'off');
b8 = uigridlayout(t8, [1 2]); b8.Padding = [0 0 0 0]; b8.ColumnWidth = {110, '1x'};
uilabel(b8, 'Text', 'Table of a note');
ui.doc = uidropdown(b8, 'Items', {'-'});
ui.docTable = uitable(t8);

state = struct('VA', [], 'VB', []);
ui.colour.ValueChangedFcn = @(~, ~) draw3();
ui.kase.ValueChangedFcn = @(~, ~) draw3();
for h = [ui.showGussets, ui.showTabs, ui.showLinks, ui.showContext, ui.showB], h.ValueChangedFcn = @(~, ~) draw3(); end
ui.clsFilter.ValueChangedFcn = @(~, ~) fillMembers();
ui.caseMode.ValueChangedFcn = @(~, ~) drawCases();
ui.loadMode.ValueChangedFcn = @(~, ~) drawLoads();
ui.doc.ValueChangedFcn = @(~, ~) fillDoc();
P = struct('title', 'Structure', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [VA, st] = store.view(runA, 'frameStructure');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage frameStructure: %s in run %s (import solveline, stage frameStructure: the frame record import).', st, runA);
            clearAll(); return
        end
        state.VA = VA;
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'frameStructure'); if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = VA; e = V.el;
        txt = sprintf('%s | frame %s | %d elements | tubes %.2f kg | K %.0f / %.0f N m/deg (engine in / out) | %d open flags', ...
            V.specId, V.frame, numel(e.label), V.mass.tube_kg, V.K.engineIn_NmPerDeg, V.K.engineOut_NmPerDeg, nnz(~[V.flags.ok]));
        if ~isempty(state.VB), txt = sprintf('%s | B: frame %s, %.2f kg, K %.0f', txt, state.VB.frame, state.VB.mass.tube_kg, state.VB.K.engineIn_NmPerDeg); end
        ui.note.Text = txt;
        nm = arrayfun(@(k) sprintf('%d  %s', k, V.cases(k).name), 1:numel(V.cases), 'UniformOutput', false);
        ui.kase.Items = [{'worst of the load cases'}, nm]; ui.kase.ItemsData = 0:numel(V.cases); ui.kase.Value = 0;
        cl = unique(e.cls, 'stable')';
        ui.clsFilter.Items = [{'all classes'}, cl]; ui.clsFilter.Value = 'all classes';
        draw3(); fillMembers(); fillCases(); drawCases(); drawMass(); fillFlags(); fillTabs(); drawLoads(); drawMounts(); fillRecord();
    end

    % ------------------------------------------------------------------------------------------- 3-D frame
    function draw3()
        V = state.VA; ax = ui.ax3; cla(ax, 'reset'); hold(ax, 'on');
        if isempty(V), hold(ax, 'off'); return, end
        e = V.el; k = ui.kase.Value; mode = ui.colour.Value;
        if ui.showContext.Value && ~isempty(V.context.label)
            lines3(ax, V.context.A, V.context.B, [0.75 0.75 0.75], 0.8, ':', 'engine tie / plate stand-ins (strength model)');
        end
        if ui.showB.Value && ~isempty(state.VB)
            lines3(ax, state.VB.el.A, state.VB.el.B, [0.45 0.45 0.45], 0.8, '--', sprintf('run B (frame %s)', state.VB.frame));
        end
        ttl = '';
        switch mode
            case {'size', 'cls'}
                if strcmp(mode, 'size'), key = e.tube; ttl = 'tube size'; else, key = e.cls; ttl = 'class'; end
                [u, ~, j] = unique(key, 'stable'); C = palette(numel(u));
                for q = 1:numel(u)
                    s = j == q; nmq = u{q};
                    if strcmp(mode, 'size'), nmq = sprintf('%s  %g x %g mm  (%d elements, %.2f m)', u{q}, e.D(find(s, 1)), e.t(find(s, 1)), nnz(s), sum(e.L(s)) / 1000);
                    else, nmq = sprintf('%s  (%d elements, %.2f m)', u{q}, nnz(s), sum(e.L(s)) / 1000); end
                    lines3(ax, e.A(s, :), e.B(s, :), C(q, :), max(1.5, mean(e.D(s)) / 9), '-', nmq);
                end
            case {'utilG', 'util', 'buck'}
                [v, ttl] = scalarOf(V, mode, k);
                edges = [0 0.2 0.4 0.6 0.8 0.9 1 Inf]; C = ramp(numel(edges) - 1);
                for q = 1:numel(edges) - 1
                    s = v >= edges(q) & v < edges(q + 1); if ~any(s), continue, end
                    if isinf(edges(q + 1)), nmq = sprintf('over 1.00  (%d elements)', nnz(s)); else, nmq = sprintf('%.1f to %.1f  (%d elements)', edges(q), edges(q + 1), nnz(s)); end
                    lines3(ax, e.A(s, :), e.B(s, :), C(q, :), 2 + 2 * isinf(edges(q + 1)), '-', nmq);
                end
            case 'share'
                v = e.kShare; ttl = 'share of the torsion strain energy, engine in'; s0 = isnan(v);
                edges = [0 0.005 0.01 0.02 0.04 Inf]; C = ramp(numel(edges) - 1);
                for q = 1:numel(edges) - 1
                    s = v >= edges(q) & v < edges(q + 1); if ~any(s), continue, end
                    if isinf(edges(q + 1)), nmq = sprintf('over %.1f %%  (%d elements)', 100 * edges(q), nnz(s)); else, nmq = sprintf('%.1f to %.1f %%  (%d elements)', 100 * edges(q), 100 * edges(q + 1), nnz(s)); end
                    lines3(ax, e.A(s, :), e.B(s, :), C(q, :), 1.5 + 0.8 * q, '-', nmq);
                end
                if any(s0), lines3(ax, e.A(s0, :), e.B(s0, :), [0.6 0.6 0.6], 1, '-', 'no value'); end
        end
        if ui.showLinks.Value && ~isempty(V.links.name)
            lines3(ax, V.links.A, V.links.B, [0.3 0.3 0.3], 1, '-', 'suspension and actuation links');
        end
        if ui.showGussets.Value && ~isempty(V.gussets)
            X = vertcat(V.gussets.xyz);
            plot3(ax, X(:, 1), X(:, 2), X(:, 3), '^', 'MarkerSize', 7, 'MarkerFaceColor', [0.1 0.1 0.1], 'MarkerEdgeColor', 'w', ...
                'DisplayName', sprintf('gusset locations (%d rows)', numel(V.gussets)));
        end
        if ui.showTabs.Value && ~isempty(V.tabRows)
            X = vertcat(V.tabRows.xyz);
            plot3(ax, X(:, 1), X(:, 2), X(:, 3), 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.1 0.1 0.1], ...
                'DisplayName', sprintf('pickup tabs (%d)', numel(V.tabRows)));
        end
        hold(ax, 'off'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, -38, 22);
        xlabel(ax, 'X (mm, rearward)'); ylabel(ax, 'Y (mm, left)'); zlabel(ax, 'Z (mm)');
        title(ax, sprintf('%s frame %s: %s', V.specId, V.frame, ttl), 'Interpreter', 'none');
        legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
    end

    % ------------------------------------------------------------------------------------------- members
    function fillMembers()
        V = state.VA; if isempty(V), ui.members.Data = table(); return, end
        e = V.el;
        T = table(e.label, e.cls, e.tube, e.D, e.t, round(e.L, 1), round(e.mass_kg, 3), round(e.util, 3), round(e.utilG, 3), e.hotEnds, e.status, ...
            e.utilCase, round(e.utilEnd(:, 1), 3), round(e.utilEnd(:, 2), 3), e.nodeA, e.nodeB, round(e.buckling, 3), e.bucklingCase, round(e.Nmax_N), ...
            round(e.Mmax_Nm, 1), round(100 * e.kShare, 2), ...
            'VariableNames', {'element', 'class', 'tube', 'OD_mm', 'wall_mm', 'L_mm', 'mass_kg', 'util_noGusset', 'utilG', 'hotEnds', 'status', ...
            'governing_case', 'util_endA', 'util_endB', 'nodeA', 'nodeB', 'buckling', 'buckling_case', 'Nmax_N', 'Mmax_Nm', 'K_share_pct'});
        if ~isempty(state.VB)
            b = state.VB.el; [tf, i] = ismember(e.label, b.label);
            tb = repmat({''}, numel(e.label), 1); tb(tf) = b.tube(i(tf));
            ub = nan(numel(e.label), 1); ub(tf) = round(b.utilG(i(tf)), 3);
            mb = nan(numel(e.label), 1); mb(tf) = round(b.mass_kg(i(tf)), 3);
            T.tube_B = tb; T.utilG_B = ub; T.mass_kg_B = mb;
        end
        if ~strcmp(ui.clsFilter.Value, 'all classes'), T = T(strcmp(T.class, ui.clsFilter.Value), :); end
        ui.members.Data = T;
        ui.membersNote.Text = sprintf('%d elements, %.2f m, %.2f kg | status ''gusset'': %d | util = stress / allowable (yield %g MPa / %g recurring, / %g rare)', ...
            height(T), sum(T.L_mm) / 1000, sum(T.mass_kg, 'omitnan'), nnz(strcmp(T.status, 'gusset')), V.allow.Sy, V.allow.SFr, V.allow.SFd);
    end

    % ------------------------------------------------------------------------------------------- load cases
    function fillCases()
        V = state.VA; if isempty(V), ui.cases.Data = table(); return, end
        c = V.cases;
        ui.cases.Data = table((1:numel(c))', {c.name}', {c.kind}', round([c.maxUtil]', 3), {c.maxUtilMember}', round([c.maxTip]', 3), {c.maxTipMember}', ...
            round([c.maxBuck]', 3), {c.maxBuckMember}', [c.nGoverned]', [c.residualRel]', ...
            'VariableNames', {'no', 'load_case', 'kind', 'max_util_noGusset', 'at_element', 'max_at_gusset_tips', 'tip_element', 'max_buckling', ...
            'buckling_element', 'elements_governed', 'FE_residual'});
    end

    function drawCases()
        V = state.VA; ax = ui.axCases; cla(ax, 'reset'); if isempty(V), return, end
        switch ui.caseMode.Value
            case 'util', M = V.caseUtil; nm = 'static utilisation, no gusset credit';
            case 'tip', M = V.caseTip; nm = 'static utilisation at the gusset tips';
            otherwise, M = V.caseBuck; nm = 'buckling utilisation';
        end
        [~, o] = sort(max(M, [], 2), 'descend'); o = o(1:min(40, end));
        imagesc(ax, M(o, :)); colormap(ax, ramp(64)); clim(ax, [0 max(1, max(M(:)))]); cb = colorbar(ax); cb.Label.String = 'utilisation';
        ax.YTick = 1:numel(o); ax.YTickLabel = V.el.label(o); ax.TickLabelInterpreter = 'none'; ax.XTick = 1:size(M, 2);
        xlabel(ax, 'load case no'); title(ax, sprintf('%s: the %d highest elements', nm, numel(o))); axis(ax, 'tight');
    end

    % ------------------------------------------------------------------------------------------- mass, stiffness
    function drawMass()
        V = state.VA; if isempty(V), return, end
        barOf(ui.axSize, V.sizes, 'tube mass by size (kg)', @(s) sprintf('%s %gx%g', s.name, s.OD_mm, round(s.wall_mm, 3)));
        barOf(ui.axClass, V.classes, 'tube mass by class (kg)', @(s) s.name);
        e = V.el; ax = ui.axShare; cla(ax, 'reset');
        v = e.kShare; v(isnan(v)) = 0; [~, o] = sort(v, 'descend'); o = o(1:min(15, end));
        barh(ax, 100 * v(o), 'FaceColor', [0.20 0.45 0.75]); ax.YTick = 1:numel(o); ax.YTickLabel = e.label(o); ax.YDir = 'reverse';
        ax.TickLabelInterpreter = 'none'; xlabel(ax, '% of the torsion strain energy (engine in)'); grid(ax, 'on');
        title(ax, sprintf('where the twist goes: %.0f N m/deg', V.K.engineIn_NmPerDeg));
        s = V.sizes;
        T = table({s.name}', [s.OD_mm]', [s.wall_mm]', [s.nElements]', round([s.length_m]', 2), round([s.mass_kg]', 3), ...
            'VariableNames', {'tube', 'OD_mm', 'wall_mm', 'elements', 'length_m', 'mass_kg'});
        if ~isempty(state.VB)
            sb = state.VB.sizes; [tf, i] = ismember({s.name}, {sb.name});
            lb = nan(numel(s), 1); mb = lb; lb(tf) = round([sb(i(tf)).length_m], 2); mb(tf) = round([sb(i(tf)).mass_kg], 3);
            T.length_m_B = lb; T.mass_kg_B = mb;
        end
        ui.massTable.Data = T;
        K = V.K; rows = {'torsional stiffness, engine in (N m/deg)', K.engineIn_NmPerDeg; 'torsional stiffness, engine out (N m/deg)', K.engineOut_NmPerDeg; ...
            'zero-energy modes, engine in / out (6 = no mechanism)', sprintf('%g / %g', K.zeroModesIn, K.zeroModesOut); ...
            'stored energy split, engine in', mat2str(round(K.splitIn, 3)); 'stored energy split, engine out', mat2str(round(K.splitOut, 3)); ...
            'tube mass (kg)', V.mass.tube_kg; 'gussets, META gusset_kg (kg)', V.mass.gusset_kg; 'frame total, META total_kg (kg)', V.mass.total_kg};
        T = table(rows(:, 1), cellfun(@txt, rows(:, 2), 'UniformOutput', false), 'VariableNames', {'quantity', 'A'});
        if ~isempty(state.VB)
            Kb = state.VB.K; mbv = state.VB.mass;
            T.B = cellfun(@txt, {Kb.engineIn_NmPerDeg; Kb.engineOut_NmPerDeg; sprintf('%g / %g', Kb.zeroModesIn, Kb.zeroModesOut); mat2str(round(Kb.splitIn, 3)); ...
                mat2str(round(Kb.splitOut, 3)); mbv.tube_kg; mbv.gusset_kg; mbv.total_kg}, 'UniformOutput', false);
        end
        ui.kTable.Data = T;
    end

    % ------------------------------------------------------------------------------------------- gussets, flags, tabs
    function fillFlags()
        V = state.VA; if isempty(V), return, end
        G = V.gussets;
        if isempty(G), ui.gussets.Data = table();
        else
            X = round(vertcat(G.xyz), 1);
            ui.gussets.Data = table({G.node}', {G.memberA}', {G.memberB}', [G.leg_mm]', [G.t_mm]', X(:, 1), X(:, 2), X(:, 3), ...
                'VariableNames', {'node', 'member_A', 'member_B', 'leg_mm', 't_mm', 'x', 'y', 'z'});
        end
        f = V.flags;
        ui.flags.Data = table({f.kind}', {f.item}', {f.value}', [f.ok]', {f.source}', 'VariableNames', {'kind', 'item', 'value', 'ok', 'source'});
        ui.flags.ColumnWidth = {130, '4x', 90, 40, '1x'};
    end

    function fillTabs()
        V = state.VA; if isempty(V), return, end
        ui.tabTable.Data = V.tabs; ui.loadTable.Data = V.pickupLoads;
    end

    function drawLoads()
        V = state.VA; ax = ui.axLoads; cla(ax, 'reset'); if isempty(V) || isempty(V.loadMatrix.pickups), return, end
        Lm = V.loadMatrix; M = Lm.(ui.loadMode.Value) / 1000;
        imagesc(ax, M); colormap(ax, ramp(64)); cb = colorbar(ax); cb.Label.String = 'kN';
        ax.YTick = 1:numel(Lm.pickups); ax.YTickLabel = Lm.pickups; ax.TickLabelInterpreter = 'none'; ax.XTick = 1:numel(Lm.cases);
        xlabel(ax, 'load case no (list on the Load cases tab)'); title(ax, sprintf('pickup force by load case, %s', ui.loadMode.Value), 'Interpreter', 'none'); axis(ax, 'tight');
    end

    % ------------------------------------------------------------------------------------------- mounts, record
    function drawMounts()
        V = state.VA; ax = ui.axMounts; cla(ax, 'reset'); if isempty(V), return, end
        M = V.mounts; ui.mounts.Data = M;
        if isempty(M), title(ax, 'no engine / diff mount points in this run'); return, end
        hold(ax, 'on');
        e = V.el; lines3(ax, e.A, e.B, [0.8 0.8 0.8], 0.8, '-', 'frame');
        [u, ~, j] = unique(M.PART, 'stable'); C = palette(numel(u));
        for q = 1:numel(u)
            s = j == q;
            plot3(ax, M.x(s), M.y(s), M.z(s), '.', 'Color', C(q, :), 'MarkerSize', 9, 'DisplayName', sprintf('%s (%d points)', u{q}, nnz(s)));
        end
        hold(ax, 'off'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, -38, 22);
        lo = min([M.x, M.y, M.z], [], 1) - 150; hi = max([M.x, M.y, M.z], [], 1) + 150;
        xlim(ax, [lo(1) hi(1)]); ylim(ax, [lo(2) hi(2)]); zlim(ax, [lo(3) hi(3)]);
        xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)'); zlabel(ax, 'Z (mm)'); title(ax, 'engine / diff mount parts (points of the CAD definition)');
        legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
    end

    function fillRecord()
        V = state.VA; if isempty(V), return, end
        s = V.summary;
        T = table({s.quantity}', cellfun(@txt, {s.value}', 'UniformOutput', false), {s.unit}', {s.source}', 'VariableNames', {'quantity', 'A', 'unit', 'source'});
        if ~isempty(state.VB)
            sb = state.VB.summary; kb = cellfun(@keyOf, {sb.quantity}, 'UniformOutput', false); vb = repmat({''}, numel(s), 1);
            for k = 1:numel(s)
                i = find(strcmp(kb, keyOf(s(k).quantity)), 1); if ~isempty(i), vb{k} = txt(sb(i).value); end
            end
            T = addvars(T, vb, 'After', 'A', 'NewVariableNames', 'B');
        end
        ui.summary.Data = T;
        if isempty(V.score), ui.score.Value = {'No score record in this run.'}; else, ui.score.Value = [{sprintf('Score record (%s), word for word:', V.files.score)}, V.score(:)']; end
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
        for a = [ui.ax3, ui.axCases, ui.axSize, ui.axClass, ui.axShare, ui.axLoads, ui.axMounts], cla(a, 'reset'); end
        for t = [ui.members, ui.cases, ui.massTable, ui.kTable, ui.gussets, ui.flags, ui.tabTable, ui.loadTable, ui.mounts, ui.summary, ui.docTable]
            t.Data = table();
        end
        ui.score.Value = {''}; ui.membersNote.Text = '';
    end
end

% ================================================================================================= local helpers
function [v, ttl] = scalarOf(V, mode, k)
e = V.el;
switch mode
    case 'utilG'
        if k == 0, v = e.utilG; ttl = 'static utilisation, gusset-credit column (utilG), worst case';
        else, v = V.caseTip(:, k); ttl = sprintf('static utilisation at the gusset tips, case %d %s', k, V.cases(k).name); end
    case 'util'
        if k == 0, v = e.util; ttl = 'static utilisation without gusset credit, worst case';
        else, v = V.caseUtil(:, k); ttl = sprintf('static utilisation without gusset credit, case %d %s', k, V.cases(k).name); end
    otherwise
        if k == 0, v = e.buckling; ttl = 'buckling utilisation, worst case';
        else, v = V.caseBuck(:, k); ttl = sprintf('buckling utilisation, case %d %s', k, V.cases(k).name); end
end
end

function h = lines3(ax, A, B, colour, width, style, name)
n = size(A, 1);
X = [A(:, 1), B(:, 1), nan(n, 1)]'; Y = [A(:, 2), B(:, 2), nan(n, 1)]'; Z = [A(:, 3), B(:, 3), nan(n, 1)]';
h = plot3(ax, X(:), Y(:), Z(:), style, 'Color', colour, 'LineWidth', width, 'DisplayName', name);
end

function barOf(ax, s, ttl, nameFn)
cla(ax, 'reset');
if isempty(s), return, end
m = [s.mass_kg]; nm = arrayfun(nameFn, s, 'UniformOutput', false);
bar(ax, m, 'FaceColor', [0.20 0.45 0.75]); ax.XTick = 1:numel(s); ax.XTickLabel = nm; ax.TickLabelInterpreter = 'none';
for k = 1:numel(s)
    if ~isnan(m(k)), text(ax, k, m(k), sprintf('%.2f kg\n%.2f m', m(k), s(k).length_m), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8); end
end
if any(~isnan(m)), ylim(ax, [0 1.25 * max(m, [], 'omitnan')]); end
title(ax, sprintf('%s: %.2f kg', ttl, sum(m, 'omitnan'))); grid(ax, 'on');
end

function C = palette(n)
% categorical colours that stay apart for the common colour-vision deficiencies (Okabe-Ito order, then repeats)
B = [0 0.447 0.698; 0.902 0.624 0; 0 0.620 0.451; 0.835 0.369 0; 0.8 0.475 0.655; 0.337 0.706 0.914; 0.941 0.894 0.259; 0.35 0.35 0.35; ...
    0.55 0.34 0.29; 0.6 0.6 0.2];
C = B(mod((1:n) - 1, size(B, 1)) + 1, :);
end

function C = ramp(n)
% low -> high: blue, green, yellow, orange, red (the last step is the one past the limit)
A = [0.19 0.39 0.70; 0.25 0.62 0.60; 0.45 0.72 0.35; 0.85 0.78 0.20; 0.93 0.56 0.13; 0.85 0.25 0.10; 0.55 0.0 0.25];
C = interp1(linspace(0, 1, size(A, 1)), A, linspace(0, 1, n));
end

function s = txt(v)
if ischar(v), s = v;
elseif isstring(v), s = char(v);
elseif isnumeric(v) && isscalar(v)
    if isnan(v), s = ''; elseif abs(v - round(v)) < 1e-9 && abs(v) < 1e9, s = sprintf('%d', round(v)); else, s = sprintf('%.4g', v); end
elseif islogical(v) && isscalar(v), s = mat2str(v);
else, s = mat2str(v, 4);
end
end

function k = keyOf(q)
i = find(q == ':', 1); if isempty(i), k = q; else, k = q(1:i - 1); end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
