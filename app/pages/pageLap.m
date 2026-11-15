function P = pageLap(parent)
%PAGELAP Lap & events page of MRSolve (DESIGN.md section 4, page 7; milestone M1, 15 Nov 2026).
% Answers: FS 2027 points per event, capped (the competition prediction, A 1.2.8) and uncapped (what an optimiser
% ranks on), against the event maxima and the stretch benchmark; per course, real vs generated layouts. Reads the
% 'score' stage view (viewScore via RunStore.view) of run A and, optionally, run B for comparison. Never scores.
% Telemetry, G-G and track maps arrive when the score stage stores telemetry frames (DESIGN.md 2.2, later step).
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', 150};
bar = uigridlayout(g, [1 4]); bar.ColumnWidth = {120, 200, 170, '1x'}; bar.Padding = [0 0 0 0];
uilabel(bar, 'Text', 'Courses of event:');
ui.event = uidropdown(bar, 'Items', {'Autocross', 'Endurance'});
ui.stretch = uicheckbox(bar, 'Text', 'show stretch benchmark', 'Value', true);
ui.note = uilabel(bar, 'Text', '');
tabs = uitabgroup(g);
ui.axPts = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Points per event'), [1 1]));
ui.axCourse = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Per course (real vs generated)'), [1 1]));
ui.table = uitable(g);
state = struct('VA', [], 'VB', [], 'idA', '', 'idB', '');
ui.event.ValueChangedFcn = @(~, ~) drawCourses();
ui.stretch.ValueChangedFcn = @(~, ~) drawPoints();
P = struct('title', 'Lap & events', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', [], 'idA', runA, 'idB', runB);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [state.VA, st] = store.view(runA, 'score');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage score: %s in run %s.', st, runA); clearAll(); return
        end
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'score');
            if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = state.VA;
        ui.note.Text = sprintf('%s | %s | ctx %s | Tmin %s | %s', V.specId, V.fidelity, V.ctx.name, V.TminSource, V.scoringMode);
        drawPoints(); drawCourses(); fillTable();
    end

    function drawPoints()
        if isempty(state.VA), return, end
        vizScoreEvents(ui.axPts, state.VA, struct('compare', state.VB, 'stretch', logical(ui.stretch.Value), ...
            'labelA', state.idA, 'labelB', state.idB));
    end

    function drawCourses()
        if isempty(state.VA), return, end
        vizCoursePoints(ui.axCourse, state.VA, lower(ui.event.Value));
    end

    function fillTable()
        V = state.VA; e = V.events;
        T = table({e.name}', [e.time_s]', [e.Tmin_s]', [e.pointsCapped]', [e.pointsUncapped]', [e.Pmax]', ...
            [e.stretchPointsCapped]', 'VariableNames', {'event', 'time_s', 'Tmin_s', 'capped', 'uncapped', 'Pmax', 'stretchCapped'});
        T = [T; {'Total', NaN, NaN, V.totals.capped, V.totals.uncapped, V.totals.PmaxDynamic, V.totals.stretchCapped}];
        ui.table.Data = T;
    end

    function clearAll()
        cla(ui.axPts, 'reset'); cla(ui.axCourse, 'reset'); ui.table.Data = table();
    end
end
