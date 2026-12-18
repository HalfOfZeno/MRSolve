function P = pageLap(parent)
%PAGELAP Lap & events page of MRSolve (DESIGN.md section 4, page 7; milestone M1, 15 Nov 2026; telemetry tab 20 Nov 2026).
% Answers: FS 2027 points per event, capped (the competition prediction, A 1.2.8) and uncapped (what an optimiser
% ranks on), against the event maxima and the stretch benchmark; per course, real vs generated layouts. Reads the
% 'score' stage view (viewScore via RunStore.view) of run A and, optionally, run B for comparison. Never scores.
% Telemetry tab (20 Nov 2026): the scorer's own laps of run A's 'lapTraces' stage view (viewLapTraces): track map
% coloured by speed, speed against distance with the gear underneath, the g-g diagram of the lap and a lap summary;
% run B's speed trace of the same event / course is drawn dashed. A run without the stage shows a note in the tab.
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', 150};
bar = uigridlayout(g, [1 4]); bar.ColumnWidth = {120, 200, 170, '1x'}; bar.Padding = [0 0 0 0];
uilabel(bar, 'Text', 'Courses of event:');
ui.event = uidropdown(bar, 'Items', {'Autocross', 'Endurance'});
ui.stretch = uicheckbox(bar, 'Text', 'show stretch benchmark', 'Value', true);
ui.note = uilabel(bar, 'Text', '');
tabs = uitabgroup(g);
ui.axPts = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Points per event'), [1 1]));
ui.axCourse = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Per course (real vs generated)'), [1 1]));
% ---- telemetry
ui.tabTel = uitab(tabs, 'Title', 'Telemetry (lap traces)');
tg = uigridlayout(ui.tabTel, [2 1]); tg.RowHeight = {26, '1x'};
tb = uigridlayout(tg, [1 3]); tb.Padding = [0 0 0 0]; tb.ColumnWidth = {50, 330, '1x'};
uilabel(tb, 'Text', 'Lap');
ui.lap = uidropdown(tb, 'Items', {'-'});
ui.telNote = uilabel(tb, 'Text', '');
tp = uigridlayout(tg, [2 3]); tp.ColumnWidth = {'1.2x', '1.6x', '1x'}; tp.RowHeight = {'1.4x', '1x'};
ui.axMap = uiaxes(tp); ui.axMap.Layout.Row = [1 2]; ui.axMap.Layout.Column = 1;
ui.axSpeed = uiaxes(tp); ui.axSpeed.Layout.Row = 1; ui.axSpeed.Layout.Column = 2;
ui.axGear = uiaxes(tp); ui.axGear.Layout.Row = 2; ui.axGear.Layout.Column = 2;
ui.axGG = uiaxes(tp); ui.axGG.Layout.Row = 1; ui.axGG.Layout.Column = 3;
ui.lapTable = uitable(tp); ui.lapTable.Layout.Row = 2; ui.lapTable.Layout.Column = 3;
ui.table = uitable(g);
state = struct('VA', [], 'VB', [], 'idA', '', 'idB', '', 'TA', [], 'TB', []);
ui.event.ValueChangedFcn = @(~, ~) drawCourses();
ui.stretch.ValueChangedFcn = @(~, ~) drawPoints();
ui.lap.ValueChangedFcn = @(~, ~) drawLap();
P = struct('title', 'Lap & events', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', [], 'idA', runA, 'idB', runB, 'TA', [], 'TB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); clearTel('No run selected.'); return, end
        renderTelemetry(store, runA, runB);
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

    % ------------------------------------------------------------------------------------------------- telemetry
    function renderTelemetry(store, runA, runB)
        [TA, st] = store.view(runA, 'lapTraces');
        if ~strcmp(st, 'ok')
            clearTel(sprintf('Stage lapTraces: %s in run %s (import solveline, stage lapTraces: the scorer''s laps with telemetry).', st, runA)); return
        end
        state.TA = TA;
        if ~isempty(runB)
            [TB, stB] = store.view(runB, 'lapTraces'); if strcmp(stB, 'ok'), state.TB = TB; end
        end
        L = TA.laps;
        ui.lap.ItemsData = []; ui.lap.Items = {L.label}; ui.lap.ItemsData = 1:numel(L);
        k = find(strcmp({L.event}, 'autocross'), 1); if isempty(k), k = 1; end
        ui.lap.Value = k;
        ui.telNote.Text = sprintf('%s | car %s | %d laps from %s | %s', TA.specId, TA.car, numel(L), TA.file, TA.checkText);
        drawLap();
    end

    function drawLap()
        T = state.TA; if isempty(T) || ~isnumeric(ui.lap.Value), return, end
        e = T.laps(ui.lap.Value); kph = e.V * 3.6;
        % track map coloured by speed
        ax = ui.axMap; cla(ax, 'reset');
        scatter(ax, e.x, e.y, 8, kph, 'filled'); axis(ax, 'equal'); grid(ax, 'on'); colormap(ax, turbo);
        cb = colorbar(ax); cb.Label.String = 'speed (km/h)';
        hold(ax, 'on'); plot(ax, e.x(1), e.y(1), 'k>', 'MarkerFaceColor', 'k', 'MarkerSize', 7); hold(ax, 'off');
        xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); title(ax, sprintf('%s: %.3f s', e.label, e.lap_time_s), 'Interpreter', 'none');
        if startsWith(e.xySource, 'DERIVED'), subtitle(ax, 'track drawn from the curvature', 'FontSize', 8); end
        % speed vs distance (run B dashed, same lap label)
        ax = ui.axSpeed; cla(ax, 'reset');
        plot(ax, e.s, kph, '-', 'LineWidth', 1.4, 'Color', [0.20 0.45 0.75], 'DisplayName', ['A ' T.car]);
        b = lapOf(state.TB, e.label);
        if ~isempty(b)
            hold(ax, 'on'); plot(ax, b.s, b.V * 3.6, '--', 'LineWidth', 1.1, 'Color', [0.85 0.45 0.15], 'DisplayName', ['B ' state.TB.car]); hold(ax, 'off');
        end
        grid(ax, 'on'); ylabel(ax, 'speed (km/h)'); legend(ax, 'Location', 'best', 'Interpreter', 'none');
        title(ax, sprintf('top %.1f km/h, lowest %.1f km/h', max(kph), min(kph)));
        % gear underneath
        ax = ui.axGear; cla(ax, 'reset');
        stairs(ax, e.s, e.gear, '-', 'LineWidth', 1.2, 'Color', [0.3 0.3 0.3]);
        grid(ax, 'on'); xlabel(ax, 'distance (m)'); ylabel(ax, 'gear'); ylim(ax, [0.5 max(1, max(e.gear)) + 0.5]);
        ax.XLim = ui.axSpeed.XLim;
        % g-g
        ax = ui.axGG; cla(ax, 'reset');
        scatter(ax, e.lat_g, e.long_g, 6, kph, 'filled'); colormap(ax, turbo); axis(ax, 'equal'); grid(ax, 'on');
        xlabel(ax, 'lateral (g)'); ylabel(ax, 'longitudinal (g)'); title(ax, 'g-g of this lap');
        % summary
        ui.lapTable.Data = table(e.summary(:, 1), e.summary(:, 2), 'VariableNames', {'quantity', 'value'});
    end

    function clearTel(msg)
        for a = [ui.axMap, ui.axSpeed, ui.axGear, ui.axGG], cla(a, 'reset'); end
        ui.lapTable.Data = table(); ui.lap.ItemsData = []; ui.lap.Items = {'-'}; ui.telNote.Text = msg;
    end
end

function b = lapOf(T, label)
b = [];
if isempty(T), return, end
k = find(strcmp({T.laps.label}, label), 1);
if ~isempty(k), b = T.laps(k); end
end
