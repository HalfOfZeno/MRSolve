function P = pageIntakeExhaust(parent)
%PAGEINTAKEEXHAUST Intake & exhaust page of MRSolve (18 Nov 2026, SHADOW; merge to app/pages).
% Answers: where the intake and exhaust intent sits in the frame, how much room each part has to the nearest frame tube
% after the required clearance, and whether the intake is inside the FS 2027 surface envelope (T 1.1.18 / CV 1.3.1) and
% above 350 mm (CV 1.3.2). Reads the 'intakeExhaust' stage view (viewIntakeExhaust via RunStore.view) of run A.
% Run B is not compared on this page yet. Never solves or reads files.
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', 190};
bar = uigridlayout(g, [1 3]); bar.ColumnWidth = {60, 190, '1x'}; bar.Padding = [0 0 0 0];
uilabel(bar, 'Text', 'Runner:');
ui.runner = uidropdown(bar, 'Items', {'200 mm (nominal)', '230 mm (maximum)'}, 'ItemsData', {'200', '230'});
ui.note = uilabel(bar, 'Text', '');
ui.tabs = uitabgroup(g);
ui.tabLayout = uitab(ui.tabs, 'Title', 'Layout (side and top)');
t1 = uigridlayout(ui.tabLayout, [1 2]);
ui.axSide = uiaxes(t1); ui.axTop = uiaxes(t1);
ui.tabMargins = uitab(ui.tabs, 'Title', 'Frame margins');
ui.axMargins = uiaxes(uigridlayout(ui.tabMargins, [1 1]));
ui.table = uitable(g);
state = struct('V', []);
ui.runner.ValueChangedFcn = @(~, ~) draw();
P = struct('title', 'Intake & exhaust', 'render', @render, 'ui', ui);

    function render(store, runA, ~)
        state.V = [];
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [V, st] = store.view(runA, 'intakeExhaust');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage intakeExhaust: %s in run %s.', st, runA); clearAll(); return
        end
        state.V = V;
        ui.note.Text = sprintf('%s | capsules %s | plenum %s | frame %s', V.specId, V.files.ie, V.files.plenum, V.files.skeleton);
        c = V.checks;
        ui.table.Data = table({c.check}', round([c.value]', 2), {c.unit}', {c.limit}', [c.pass]', {c.source}', ...
            'VariableNames', {'check', 'value', 'unit', 'limit', 'ok', 'source'});
        ui.table.ColumnWidth = {'3x', 70, 45, '1x', 40, '2x'};
        draw();
    end

    function draw()
        if isempty(state.V), return, end
        o = struct('runner', ui.runner.Value);
        vizIeLayout(ui.axSide, state.V, 'side', o);
        vizIeLayout(ui.axTop, state.V, 'top', o);
        vizIeMargins(ui.axMargins, state.V, o);
    end

    function clearAll()
        cla(ui.axSide, 'reset'); cla(ui.axTop, 'reset'); cla(ui.axMargins, 'reset'); ui.table.Data = table();
    end
end
