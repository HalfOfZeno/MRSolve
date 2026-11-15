function P = pageMass(parent)
%PAGEMASS Mass & layout page of MRSolve (DESIGN.md section 4; milestone M5, 15 Nov 2026).
% Answers: where the frame stations sit, whether the FS 2027 frame rules and the team packaging pass (with the build
% tolerance and as drawn), what the half shafts ask of the CV joints over the wheel travel, the mass properties per
% aero configuration and - for an optimize run - what the station search proposed and what it scored directly.
% Reads the 'layoutMass' stage view (viewLayoutMass via RunStore.view) of run A (run B: its stations / mass beside A).
% Never scores.
g = uigridlayout(parent, [2 1]); g.RowHeight = {30, '1x'};
ui.note = uilabel(g, 'Text', '');
tabs = uitabgroup(g);
t1 = uigridlayout(uitab(tabs, 'Title', 'Stations & rules'), [2 1]); t1.RowHeight = {120, '1x'};
ui.stations = uitable(t1); ui.rules = uitable(t1);
ui.axHs = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Half shafts'), [1 1]));
t3 = uigridlayout(uitab(tabs, 'Title', 'Mass'), [2 1]); t3.RowHeight = {'1x', 90};
ui.mass = uitable(t3); ui.frame = uitable(t3);
t4 = uigridlayout(uitab(tabs, 'Title', 'Optimize'), [2 1]); t4.RowHeight = {130, '1x'};
ui.optText = uitextarea(t4, 'Editable', 'off'); ui.moves = uitable(t4);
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
        V = state.VA;
        ui.note.Text = sprintf('%s | %s | %d rule / packaging rows fail with tolerance (%d as drawn) | half shaft up to %.1f deg (limit %g) %s', ...
            V.specId, V.mode, V.nFail, V.nFailAsDrawn, V.halfShaft.maxArticulation_deg, V.halfShaft.limits.articulationMax_deg, ...
            tern(V.halfShaft.cvOk, 'OK', 'OUTSIDE THE CV LIMIT'));
        fillStations(); fillRules(); drawHs(); fillMass(); fillOpt();
    end

    function fillStations()
        V = state.VA; k = V.keyX; names = fieldnames(k)'; vals = cellfun(@(f) k.(f), names);
        rows = {'A'}; data = vals;
        if ~isempty(state.VB), kb = state.VB.keyX; data = [data; cellfun(@(f) kb.(f), names)]; rows{end + 1} = 'B'; end
        ui.stations.Data = array2table(data, 'VariableNames', names, 'RowNames', rows);
    end

    function fillRules()
        R = state.VA.rules;
        ui.rules.Data = table({R.rule}', {R.check}', [R.value]', {R.limit}', {R.sense}', [R.pass]', [R.passAsDrawn]', {R.kind}', ...
            'VariableNames', {'rule', 'check', 'value', 'limit', 'sense', 'passTol', 'passAsDrawn', 'kind'});
    end

    function drawHs()
        h = state.VA.halfShaft; ax = ui.axHs; cla(ax, 'reset'); hold(ax, 'on');
        yyaxis(ax, 'left'); plot(ax, h.travel_mm, h.articulation_deg, '-', 'LineWidth', 1.5);
        yline(ax, h.limits.articulationMax_deg, '--', sprintf('design %g deg', h.limits.articulationMax_deg));
        yline(ax, h.limits.articulationReport_deg, ':', sprintf('rating %g deg', h.limits.articulationReport_deg));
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
            ui.optText.Value = {'Evaluate mode: the spec''s own stations, no search.', 'Run stage layoutMass with mode ''optimize'' for a proposal.'};
            ui.moves.Data = table(); return
        end
        ui.optText.Value = [o.lines(:); {sprintf('CoP target %.3f; direct re-score (%s): %.2f -> %.2f uncapped, %.2f -> %.2f capped', ...
            o.cop, o.direct.ctx, o.direct.before.uncapped, o.direct.after.uncapped, o.direct.before.capped, o.direct.after.capped)}];
        if isempty(o.moves), ui.moves.Data = table(); else, ui.moves.Data = struct2table(o.moves); end
    end

    function clearAll()
        ui.stations.Data = table(); ui.rules.Data = table(); cla(ui.axHs, 'reset'); ui.mass.Data = table();
        ui.frame.Data = table(); ui.optText.Value = {''}; ui.moves.Data = table();
    end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
