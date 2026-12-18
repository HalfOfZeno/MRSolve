function P = pageMass(parent)
%PAGEMASS Mass & layout page of MRSolve (DESIGN.md section 4; milestone M5, 15 Nov 2026; car record tab 20 Nov 2026).
% Answers: where the frame stations sit, whether the FS 2027 frame rules and the team packaging pass (with the build
% tolerance and as drawn), what the half shafts ask of the CV joints over the wheel travel, the mass properties per
% aero configuration and - for an optimize run - what the station search proposed and what it scored directly.
% For a car-record import (stageImportCarMass, solveline import2) the 'Car mass' tab shows the car's mass table: total
% and per-row mass, CG, front / rear split, corner weights, the frame row, every other total mass the sources state
% (a MISMATCH between them is flagged in the note and the tab) and the gaps (what the sources do not state).
% Reads the 'layoutMass' stage view (viewLayoutMass via RunStore.view) of run A (run B: its stations / mass beside A).
% Never scores.
g = uigridlayout(parent, [2 1]); g.RowHeight = {30, '1x'};
ui.note = uilabel(g, 'Text', '');
tabs = uitabgroup(g);
% ---- car record (import)
ui.tabCar = uitab(tabs, 'Title', 'Car mass');
tc = uigridlayout(ui.tabCar, [3 2]); tc.ColumnWidth = {'1.3x', '1x'}; tc.RowHeight = {'1x', '1x', 110};
ui.rows = uitable(tc, 'ColumnSortable', true); ui.rows.Layout.Row = [1 2]; ui.rows.Layout.Column = 1;
ui.carSummary = uitable(tc); ui.carSummary.Layout.Row = 1; ui.carSummary.Layout.Column = 2;
ui.axTop = uiaxes(tc); ui.axTop.Layout.Row = 2; ui.axTop.Layout.Column = 2;
ui.massCheck = uitable(tc); ui.massCheck.Layout.Row = 3; ui.massCheck.Layout.Column = 1;
ui.gaps = uitextarea(tc, 'Editable', 'off'); ui.gaps.Layout.Row = 3; ui.gaps.Layout.Column = 2;
ui.tabCad = uitab(tabs, 'Title', 'CAD parts (corners)');
ui.cadParts = uitable(uigridlayout(ui.tabCad, [1 1]));
% ---- the layout run tabs
t1 = uigridlayout(uitab(tabs, 'Title', 'Stations & rules'), [2 1]); t1.RowHeight = {120, '1x'};
ui.stations = uitable(t1); ui.rules = uitable(t1);
ui.axHs = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Half shafts'), [1 1]));
t3 = uigridlayout(uitab(tabs, 'Title', 'Mass'), [2 1]); t3.RowHeight = {'1x', 90};
ui.mass = uitable(t3); ui.frame = uitable(t3);
t4 = uigridlayout(uitab(tabs, 'Title', 'Optimize'), [2 1]); t4.RowHeight = {130, '1x'};
ui.optText = uitextarea(t4, 'Editable', 'off'); ui.moves = uitable(t4);
ui.tabs = tabs;
state = struct('VA', [], 'VB', []);
P = struct('title', 'Mass & layout', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [state.VA, st] = store.view(runA, 'layoutMass');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage layoutMass: %s in run %s (derive solveline, stage layoutMass).', st, runA); clearAll(); return
        end
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'layoutMass'); if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = state.VA; R = recOf(V);
        if isempty(R)
            ui.note.Text = sprintf('%s | %s | %d rule / packaging rows fail with tolerance (%d as drawn) | half shaft up to %.1f deg (limit %g) %s', ...
                V.specId, V.mode, V.nFail, V.nFailAsDrawn, V.halfShaft.maxArticulation_deg, V.halfShaft.limits.articulationMax_deg, ...
                tern(V.halfShaft.cvOk, 'OK', 'OUTSIDE THE CV LIMIT'));
            ui.tabs.SelectedTab = ui.tabs.Children(3);
        else
            A = R.car; f = R.frameRow;
            txt = sprintf('%s | car record (import) | %.2f kg with driver (%.2f kg car) | front %.1f %% | CG height %.0f mm | frame %.2f kg (tubes %.2f + gussets %.2f), K %.1f', ...
                V.specId, A.total_kg, A.car_kg, 100 * A.frontFraction, A.cg_mm(3), f.total_kg, f.tube_kg, f.gusset_kg, f.K_NmPerDeg);
            if R.mismatch, txt = sprintf('%s | MASS MISMATCH: %s kg in the sources (this page: the scored car)', txt, strjoin(arrayfun(@(c) sprintf('%.1f', c.value_kg), R.massCheck, 'UniformOutput', false), ' / ')); end
            ui.note.Text = txt; ui.tabs.SelectedTab = ui.tabCar;
        end
        fillCar(); fillStations(); fillRules(); drawHs(); fillMass(); fillOpt();
    end

    function fillCar()
        R = recOf(state.VA); ax = ui.axTop; cla(ax, 'reset');
        if isempty(R)
            ui.rows.Data = table(); ui.carSummary.Data = table(); ui.massCheck.Data = table(); ui.cadParts.Data = table();
            ui.gaps.Value = {'This run is a layout run: the car mass record is on the Mass tab (per aero configuration).'}; return
        end
        A = R.car; w = A.rows;
        T = table({w.name}', round([w.mass_kg]', 3), [w.x_mm]', [w.y_mm]', [w.z_mm]', [w.sprung]', {w.corner}', {w.tag}', ...
            'VariableNames', {'row', 'mass_kg', 'x_mm', 'y_mm', 'z_mm', 'sprung', 'corner', 'tag'});
        ui.rows.Data = T;
        cw = A.cornerWeights_kg;
        q = {'total with driver (kg)', A.total_kg; 'car without driver (kg)', A.car_kg; 'driver (kg)', A.driver_kg; ...
            'CG x / y / z (mm)', mat2str(round(A.cg_mm, 1)); 'front fraction (%)', 100 * A.frontFraction; ...
            'front / rear axle (kg)', sprintf('%.1f / %.1f', A.total_kg * A.frontFraction, A.total_kg * (1 - A.frontFraction)); ...
            'corner weights FL / FR / RL / RR (kg, DERIVED)', sprintf('%.1f / %.1f / %.1f / %.1f', cw); ...
            'unsprung FL / FR / RL / RR (kg)', mat2str(round(A.unsprung_kg, 2)); 'sprung (kg)', A.sprung_kg; 'yaw inertia Izz (kg m2)', A.Izz_kgm2; ...
            'wheelbase / track F / R (mm)', sprintf('%.0f / %.0f / %.0f', A.wheelbase_mm, A.track_mm); ...
            'frame row: tubes + gussets (kg)', sprintf('%.2f + %.2f = %.2f (%d gusset ends)', R.frameRow.tube_kg, R.frameRow.gusset_kg, R.frameRow.total_kg, R.frameRow.hotEnds); ...
            'frame K engine in / out (N m/deg)', sprintf('%.1f / %.1f', R.frameRow.K_NmPerDeg, R.frameRow.Kout_NmPerDeg); ...
            'PLACEHOLDER rows', sprintf('%d of %d', A.nPlaceholder, numel(w)); 'stations', R.stationsSource; 'car file', R.files.car; 'frame file', R.files.frame};
        ui.carSummary.Data = table(q(:, 1), cellfun(@txt, q(:, 2), 'UniformOutput', false), 'VariableNames', {'quantity', 'value'});
        c = R.massCheck;
        ui.massCheck.Data = table({c.quantity}', round([c.value_kg]', 2), {c.source}', 'VariableNames', {'stated total mass', 'kg', 'source'});
        g = R.gaps; if isempty(g), g = {'no gaps'}; end
        ui.gaps.Value = [{sprintf('GAPS (%d): what the sources do not state', numel(R.gaps))}, reshape(g, 1, [])];
        hold(ax, 'on'); m = [w.mass_kg];
        scatter(ax, [w.x_mm], [w.y_mm], 8 + 6 * m, [0.20 0.45 0.75], 'filled', 'MarkerFaceAlpha', 0.6, 'DisplayName', 'mass rows (area ~ kg)');
        plot(ax, A.cg_mm(1), A.cg_mm(2), 'kp', 'MarkerSize', 14, 'MarkerFaceColor', [0.85 0.45 0.15], 'DisplayName', sprintf('CG %.0f / %.0f mm', A.cg_mm(1), A.cg_mm(2)));
        hold(ax, 'off'); axis(ax, 'equal'); grid(ax, 'on'); xlabel(ax, 'X (mm, rearward)'); ylabel(ax, 'Y (mm, left)');
        legend(ax, 'Location', 'best'); title(ax, sprintf('%.1f kg, front %.1f %%', A.total_kg, 100 * A.frontFraction));
        p = R.cadParts;
        if isempty(p), ui.cadParts.Data = table();
        else, ui.cadParts.Data = table({p.group}', [p.nParts]', round([p.mass_kg]', 3), {p.basis}', 'VariableNames', {'group', 'parts', 'mass_kg', 'mass basis'}); end
    end

    function fillStations()
        V = state.VA; k = V.keyX; names = fieldnames(k)'; vals = cellfun(@(f) k.(f), names);
        rows = {'A'}; data = vals;
        if ~isempty(state.VB), kb = state.VB.keyX; data = [data; cellfun(@(f) kb.(f), names)]; rows{end + 1} = 'B'; end
        ui.stations.Data = array2table(data, 'VariableNames', names, 'RowNames', rows);
    end

    function fillRules()
        R = state.VA.rules;
        if isempty(R), ui.rules.Data = table(); return, end
        ui.rules.Data = table({R.rule}', {R.check}', [R.value]', {R.limit}', {R.sense}', [R.pass]', [R.passAsDrawn]', {R.kind}', ...
            'VariableNames', {'rule', 'check', 'value', 'limit', 'sense', 'passTol', 'passAsDrawn', 'kind'});
    end

    function drawHs()
        h = state.VA.halfShaft; ax = ui.axHs; cla(ax, 'reset');
        if isfield(h, 'known') && ~h.known, title(ax, 'half shaft over the wheel travel: not in the sources of this run'); return, end
        hold(ax, 'on');
        yyaxis(ax, 'left'); plot(ax, h.travel_mm, h.articulation_deg, '-', 'LineWidth', 1.5);
        if ~isnan(h.limits.articulationMax_deg), yline(ax, h.limits.articulationMax_deg, '--', sprintf('design %g deg', h.limits.articulationMax_deg)); end
        if ~isnan(h.limits.articulationReport_deg), yline(ax, h.limits.articulationReport_deg, ':', sprintf('rating %g deg', h.limits.articulationReport_deg)); end
        ylabel(ax, 'inboard CV articulation (deg)');
        yyaxis(ax, 'right'); plot(ax, h.travel_mm, h.plunge_mm, '-', 'LineWidth', 1.2);
        ylabel(ax, 'plunge (mm)'); xlabel(ax, 'wheel travel (mm, + bump)'); grid(ax, 'on'); hold(ax, 'off');
        title(ax, sprintf('static plan %.1f deg, elevation %+.1f deg; plunge %s mm (limit +/- %g)', h.planAngle_deg, ...
            h.elevationStatic_deg, mat2str(h.plungeRange_mm, 3), h.limits.plungeMax_mm));
    end

    function fillMass()
        M = state.VA.mass;
        ui.mass.Data = table({M.config}', [M.total_kg]', [M.frontFraction]', 1000 * [M.cgHeight_m]', [M.Izz_kgm2]', ...
            'VariableNames', {'aero config', 'mass_kg', 'front fraction', 'CG height_mm', 'Izz_kgm2'});
        f = state.VA.frame; fe = state.VA.frameFE; u = state.VA.unsprung;
        ui.frame.Data = table(f.mass_kg, f.K_NmPerDeg, fe.K_NmPerDeg, fe.mass_kg, u.total_kg, ...
            'VariableNames', {'frame row kg', 'K used N m/deg', 'beam-FE K', 'beam-FE tube kg', 'unsprung kg'});
    end

    function fillOpt()
        o = state.VA.optimize;
        if isempty(o)
            if isempty(recOf(state.VA))
                ui.optText.Value = {'Evaluate mode: the spec''s own stations, no search.', 'Run stage layoutMass with mode ''optimize'' for a proposal.'};
            else
                ui.optText.Value = {'Car-record import: no station search in this run.'};
            end
            ui.moves.Data = table(); return
        end
        ui.optText.Value = [o.lines(:); {sprintf('CoP target %.3f; direct re-score (%s): %.2f -> %.2f uncapped, %.2f -> %.2f capped', ...
            o.cop, o.direct.ctx, o.direct.before.uncapped, o.direct.after.uncapped, o.direct.before.capped, o.direct.after.capped)}];
        if isempty(o.moves), ui.moves.Data = table(); else, ui.moves.Data = struct2table(o.moves); end
    end

    function clearAll()
        ui.stations.Data = table(); ui.rules.Data = table(); cla(ui.axHs, 'reset'); ui.mass.Data = table();
        ui.frame.Data = table(); ui.optText.Value = {''}; ui.moves.Data = table();
        ui.rows.Data = table(); ui.carSummary.Data = table(); ui.massCheck.Data = table(); ui.cadParts.Data = table(); ui.gaps.Value = {''}; cla(ui.axTop, 'reset');
    end
end

function R = recOf(V)
R = []; if isfield(V, 'record'), R = V.record; end
end

function s = txt(v)
if ischar(v), s = v;
elseif isnumeric(v) && isscalar(v), if isnan(v), s = ''; else, s = sprintf('%.4g', v); end
else, s = mat2str(v, 4);
end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
