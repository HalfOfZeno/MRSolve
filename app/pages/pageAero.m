function P = pageAero(parent)
%PAGEAERO Aero map page of MRSolve (DESIGN.md section 4, page 6; 18 Nov 2026, SHADOW; merge to app/pages).
% Answers: what each map of the aero family gives over the ride heights (ClA and the centre of pressure), which scored
% configuration wins and by how many points, and where the wings sit against the coded FS 2027 T 8.2 limits.
% Reads the 'aeroPackage' stage view (viewAeroPackage via RunStore.view) of run A. Run B is not compared on this page
% yet. Never scores, solves or reads files.
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', 190};
bar = uigridlayout(g, [1 3]); bar.ColumnWidth = {40, 190, '1x'}; bar.Padding = [0 0 0 0];
uilabel(bar, 'Text', 'Map:');
ui.map = uidropdown(bar, 'Items', {'-'});
ui.note = uilabel(bar, 'Text', '');
ui.tabs = uitabgroup(g);
ui.tabMap = uitab(ui.tabs, 'Title', 'Ride-height map');
t1 = uigridlayout(ui.tabMap, [1 2]);
ui.axClA = uiaxes(t1); ui.axCoP = uiaxes(t1);
ui.tabScores = uitab(ui.tabs, 'Title', 'Scored configurations');
ui.axScores = uiaxes(uigridlayout(ui.tabScores, [1 1]));
ui.tabSide = uitab(ui.tabs, 'Title', 'Side sketch');
ui.axSide = uiaxes(uigridlayout(ui.tabSide, [1 1]));
ui.table = uitable(g);
state = struct('V', []);
ui.map.ValueChangedFcn = @(~, ~) drawMap();
P = struct('title', 'Aero map', 'render', @render, 'ui', ui);

    function render(store, runA, ~)
        state.V = [];
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [V, st] = store.view(runA, 'aeroPackage');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage aeroPackage: %s in run %s.', st, runA); clearAll(); return
        end
        state.V = V;
        ui.map.Items = {V.maps.label}; ui.map.ItemsData = 1:numel(V.maps);
        if ~isempty(V.nominal), ui.map.Value = V.nominal; end
        ui.note.Text = sprintf('%s | %d maps, %s | %s | undertray is a PLACEHOLDER constant', V.specId, numel(V.maps), V.files.index, V.sidecar.basis);
        f = V.facts;
        ui.table.Data = table({f.quantity}', round([f.value]', 3), {f.unit}', {f.source}', 'VariableNames', {'quantity', 'value', 'unit', 'source'});
        ui.table.ColumnWidth = {'3x', 80, 50, '2x'};
        drawMap();
        vizAeroConfigs(ui.axScores, V);
        vizAeroSide(ui.axSide, V);
    end

    function drawMap()
        if isempty(state.V), return, end
        vizAeroMap(ui.axClA, state.V, ui.map.Value, 'ClA');
        vizAeroMap(ui.axCoP, state.V, ui.map.Value, 'CoP');
    end

    function clearAll()
        cla(ui.axClA, 'reset'); cla(ui.axCoP, 'reset'); cla(ui.axScores, 'reset'); cla(ui.axSide, 'reset'); ui.table.Data = table();
    end
end
