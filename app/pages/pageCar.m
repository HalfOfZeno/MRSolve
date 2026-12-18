function P = pageCar(parent)
%PAGECAR Car / spec page of MRSolve (DESIGN.md section 4, page 2; 20 Nov 2026, first cut): the design records of the
% car that are not stage outputs yet (aero rev B, intake / exhaust rev H, cockpit, corners CAD parts, frame r6.3b
% tasks, ...), word for word: the record list (file, date, hash), and per record its tables and numbered / bulleted
% items. Reads the 'designRecords' stage view (viewDesignRecords via RunStore.view) of run A; with run B the record
% list says per file whether B holds the same content. Never solves or reads files.
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', '1.4x'};
ui.note = uilabel(g, 'Text', '');
ui.list = uitable(g, 'ColumnSortable', true);
b = uigridlayout(g, [2 1]); b.RowHeight = {26, '1x'}; b.Padding = [0 0 0 0];
bb = uigridlayout(b, [1 4]); bb.Padding = [0 0 0 0]; bb.ColumnWidth = {50, 360, 45, '1x'};
uilabel(bb, 'Text', 'Record'); ui.record = uidropdown(bb, 'Items', {'-'});
uilabel(bb, 'Text', 'Table'); ui.tableSel = uidropdown(bb, 'Items', {'-'});
tabs = uitabgroup(b);
ui.docTable = uitable(uigridlayout(uitab(tabs, 'Title', 'Table'), [1 1]));
ui.items = uitable(uigridlayout(uitab(tabs, 'Title', 'Flags and list items'), [1 1]));
state = struct('VA', [], 'VB', []);
ui.record.ValueChangedFcn = @(~, ~) fillRecord();
ui.tableSel.ValueChangedFcn = @(~, ~) fillTable();
P = struct('title', 'Car / spec', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [VA, st] = store.view(runA, 'designRecords');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage designRecords: %s in run %s (import solveline, stage designRecords: the design notes, word for word).', st, runA);
            clearAll(); return
        end
        state.VA = VA;
        if ~isempty(runB), [VB, stB] = store.view(runB, 'designRecords'); if strcmp(stB, 'ok'), state.VB = VB; end, end
        L = VA.list;
        T = table({L.topic}', {L.file}', {L.title}', {L.modified}', [L.bytes]', [L.nTables]', [L.nItems]', ...
            'VariableNames', {'topic', 'file', 'title', 'modified', 'bytes', 'tables', 'items'});
        if ~isempty(state.VB)
            LB = state.VB.list; [tf, i] = ismember({L.file}, {LB.file}); c = repmat({'not in B'}, numel(L), 1);
            for k = find(tf), if strcmp(L(k).md5, LB(i(k)).md5), c{k} = 'same'; else, c{k} = 'CHANGED'; end, end
            T.against_run_B = c;
        end
        ui.list.Data = T;
        ui.note.Text = sprintf('%s | %d design records, word for word from their files | %d tables, %d list items', VA.specId, numel(L), sum([L.nTables]), sum([L.nItems]));
        ui.record.ItemsData = []; ui.record.Items = arrayfun(@(k) sprintf('%d  %s  (%s)', k, L(k).topic, L(k).file), 1:numel(L), 'UniformOutput', false);
        ui.record.ItemsData = 1:numel(L); ui.record.Value = 1;
        fillRecord();
    end

    function fillRecord()
        V = state.VA; if isempty(V) || ~isnumeric(ui.record.Value), return, end
        r = V.records(ui.record.Value); T = r.tables;
        if isempty(T)
            ui.tableSel.ItemsData = []; ui.tableSel.Items = {'(no table)'}; ui.docTable.Data = table();
        else
            ui.tableSel.ItemsData = []; ui.tableSel.Items = arrayfun(@(k) sprintf('%d  %s%s  (%d rows)', k, T(k).section, tern(isempty(T(k).sub), '', [' | ' T(k).sub]), size(T(k).rows, 1)), ...
                1:numel(T), 'UniformOutput', false);
            ui.tableSel.ItemsData = 1:numel(T); ui.tableSel.Value = 1; fillTable();
        end
        I = r.items;
        if isempty(I), ui.items.Data = table();
        else
            no = arrayfun(@(x) tern(isnan(x), '', sprintf('%d', x)), [I.no], 'UniformOutput', false);
            ui.items.Data = table(no', {I.title}', {I.text}', {I.group}', {I.section}', 'VariableNames', {'no', 'item', 'detail', 'group', 'section'});
        end
    end

    function fillTable()
        V = state.VA; if isempty(V) || ~isnumeric(ui.record.Value) || ~isnumeric(ui.tableSel.Value), return, end
        T = V.records(ui.record.Value).tables(ui.tableSel.Value);
        ui.docTable.Data = T.rows; ui.docTable.ColumnName = T.columns;
    end

    function clearAll()
        ui.list.Data = table(); ui.docTable.Data = table(); ui.items.Data = table();
        ui.record.ItemsData = []; ui.record.Items = {'-'}; ui.tableSel.ItemsData = []; ui.tableSel.Items = {'-'};
    end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
