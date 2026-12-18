function P = pageExport(parent)
%PAGEEXPORT Export / CAD page of MRSolve (DESIGN.md section 4, page 11; milestone M3; 20 Nov 2026).
% Answers: what was handed to CAD (every file of the package with its size, date and content hash), whether each file
% still equals the working copy it was made from, which flags the package index raises (word for word, numbered as in
% the index), what the index tables say, and how many records of each kind each skeleton CSV holds.
% Reads the 'cadPackage' stage view (viewCadPackage via RunStore.view) of run A; with run B (same stage) the file table
% says per file whether B holds it and whether the content is the same. Never exports, solves or reads files.
% Not on this page (no stage writes them yet): the kinematics sketch preview, the handedness and round-trip checks,
% drawings and renders of the design's stage X.
g = uigridlayout(parent, [2 1]); g.RowHeight = {30, '1x'};
ui.note = uilabel(g, 'Text', '');
ui.tabs = uitabgroup(g);
ui.tabFlags = uitab(ui.tabs, 'Title', 'Flags');
t1 = uigridlayout(ui.tabFlags, [2 1]); t1.RowHeight = {26, '1x'};
b1 = uigridlayout(t1, [1 3]); b1.Padding = [0 0 0 0]; b1.ColumnWidth = {45, 420, '1x'};
uilabel(b1, 'Text', 'Group');
ui.group = uidropdown(b1, 'Items', {'all items'}, 'ItemsData', 0, 'Value', 0);
ui.flagNote = uilabel(b1, 'Text', '');
ui.flags = uitable(t1);
ui.tabFiles = uitab(ui.tabs, 'Title', 'Package files');
t2 = uigridlayout(ui.tabFiles, [2 1]); t2.RowHeight = {'2.2x', '1x'};
ui.files = uitable(t2, 'ColumnSortable', true);
t2b = uigridlayout(t2, [1 2]); t2b.Padding = [0 0 0 0];
ui.folders = uitable(t2b); ui.summary = uitable(t2b);
ui.tabIndex = uitab(ui.tabs, 'Title', 'Index tables');
t3 = uigridlayout(ui.tabIndex, [2 1]); t3.RowHeight = {26, '1x'};
b3 = uigridlayout(t3, [1 2]); b3.Padding = [0 0 0 0]; b3.ColumnWidth = {45, '1x'};
uilabel(b3, 'Text', 'Table');
ui.doc = uidropdown(b3, 'Items', {'-'});
ui.docTable = uitable(t3);
ui.tabSkeleton = uitab(ui.tabs, 'Title', 'Skeleton records');
t4 = uigridlayout(ui.tabSkeleton, [1 2]);
ui.axSkel = uiaxes(t4); ui.skel = uitable(t4);

state = struct('VA', [], 'VB', []);
ui.group.ValueChangedFcn = @(~, ~) fillFlags();
ui.doc.ValueChangedFcn = @(~, ~) fillDoc();
P = struct('title', 'Export / CAD', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', []);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [VA, st] = store.view(runA, 'cadPackage');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage cadPackage: %s in run %s (import solveline, stage cadPackage: the CAD package manifest).', st, runA);
            clearAll(); return
        end
        state.VA = VA;
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'cadPackage'); if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = VA; t = V.totals;
        txt = sprintf('%s | %d files, %.1f MB in %s | %d numbered flags | %d of %d compared files equal their working copy', V.specId, t.nFiles, ...
            t.bytes / 1e6, V.packageDir, nnz(~isnan([V.flags.no])), t.nSameAsSource, t.nWithSource);
        if t.nDifferent > 0, txt = sprintf('%s | %d DIFFER', txt, t.nDifferent); end
        ui.note.Text = txt;
        G = V.flagGroups;
        nm = arrayfun(@(k) sprintf('%s | %s  (%d)', G(k).section, tern(isempty(G(k).group), 'list', G(k).group), G(k).nItems), 1:numel(G), 'UniformOutput', false);
        ui.group.Items = [{sprintf('all items (%d)', numel(V.flags))}, nm]; ui.group.ItemsData = 0:numel(G); ui.group.Value = 0;
        fillFlags(); fillFiles(); fillIndex(); drawSkeleton();
    end

    function fillFlags()
        V = state.VA; if isempty(V), return, end
        f = V.flags; k = ui.group.Value;
        if isnumeric(k) && k > 0
            G = V.flagGroups(k); f = f(strcmp({f.section}, G.section) & strcmp({f.group}, G.group));
        end
        if isempty(f), ui.flags.Data = table(); ui.flagNote.Text = 'No list items in the package index.'; return, end
        no = arrayfun(@(x) tern(isnan(x), '', sprintf('%d', x)), [f.no], 'UniformOutput', false);
        ui.flags.Data = table(no', {f.title}', {f.text}', {f.group}', {f.section}', 'VariableNames', {'no', 'flag', 'detail', 'group', 'section'});
        ui.flags.ColumnWidth = {35, '6x', '20x', '5x', '5x'};
        ui.flagNote.Text = sprintf('%d items shown, word for word from %s', numel(f), V.index.file);
    end

    function fillFiles()
        V = state.VA; F = V.files;
        T = table({F.folder}', {F.name}', {F.kind}', [F.bytes]', {F.modified}', {F.sameAsSource}', {F.source}', {F.md5}', ...
            'VariableNames', {'folder', 'file', 'kind', 'bytes', 'modified', 'equals_working_copy', 'working_copy', 'md5'});
        if ~isempty(state.VB)
            FB = state.VB.files; [tf, i] = ismember({F.path}, {FB.path}); c = repmat({'not in B'}, numel(F), 1);
            for k = find(tf), if strcmp(F(k).md5, FB(i(k)).md5), c{k} = 'same'; else, c{k} = 'CHANGED'; end, end
            T = addvars(T, c, 'After', 'bytes', 'NewVariableNames', 'against_run_B');
        end
        ui.files.Data = T;
        d = V.folders;
        ui.folders.Data = table({d.folder}', [d.nFiles]', [d.bytes]', 'VariableNames', {'folder', 'files', 'bytes'});
        s = V.summary;
        ui.summary.Data = table({s.quantity}', cellfun(@txt, {s.value}', 'UniformOutput', false), {s.unit}', {s.source}', ...
            'VariableNames', {'quantity', 'value', 'unit', 'source'});
    end

    function fillIndex()
        V = state.VA; d = V.tables;
        if isempty(d), ui.doc.Items = {'-'}; ui.docTable.Data = table(); return, end
        nm = arrayfun(@(k) sprintf('%d  %s%s  (%d rows)', k, d(k).section, tern(isempty(d(k).sub), '', [' | ' d(k).sub]), size(d(k).rows, 1)), ...
            1:numel(d), 'UniformOutput', false);
        ui.doc.Items = nm; ui.doc.ItemsData = 1:numel(d); ui.doc.Value = 1;
        fillDoc();
    end

    function fillDoc()
        V = state.VA; if isempty(V) || isempty(V.tables) || ~isnumeric(ui.doc.Value), return, end
        d = V.tables(ui.doc.Value);
        ui.docTable.Data = d.rows; ui.docTable.ColumnName = d.columns;
    end

    function drawSkeleton()
        V = state.VA; ax = ui.axSkel; cla(ax, 'reset'); S = V.skeletons;
        if isempty(S), ui.skel.Data = table(); title(ax, 'no skeleton CSV in the package'); return, end
        rows = cell(0, 3);
        for k = 1:numel(S)
            for q = 1:numel(S(k).counts), rows(end + 1, :) = {S(k).file, S(k).counts(q).tag, S(k).counts(q).n}; end %#ok<AGROW>
        end
        ui.skel.Data = cell2table(rows, 'VariableNames', {'skeleton file', 'record', 'rows'});
        c = S(1).counts;
        bar(ax, [c.n], 'FaceColor', [0.20 0.45 0.75]); ax.XTick = 1:numel(c); ax.XTickLabel = {c.tag}; grid(ax, 'on');
        for q = 1:numel(c), text(ax, q, c(q).n, sprintf('%d', c(q).n), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom'); end
        ylabel(ax, 'rows'); title(ax, sprintf('records in %s', S(1).file), 'Interpreter', 'none');
    end

    function clearAll()
        cla(ui.axSkel, 'reset');
        for t = [ui.flags, ui.files, ui.folders, ui.summary, ui.docTable, ui.skel], t.Data = table(); end
        ui.flagNote.Text = '';
    end
end

function s = txt(v)
if ischar(v), s = v;
elseif isstring(v), s = char(v);
elseif isnumeric(v) && isscalar(v)
    if isnan(v), s = ''; elseif abs(v - round(v)) < 1e-9 && abs(v) < 1e12, s = sprintf('%d', round(v)); else, s = sprintf('%.5g', v); end
else, s = mat2str(v, 4);
end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
