classdef MRSolveDash < handle
%MRSOLVE The MRSolveDash dashboard: a thin, read-only viewer over run records (Visualize solveline; DESIGN.md sections 3-4).
% Milestones M0 (shell, RunStore) and M1 (Runs, Lap & events), 15 Nov 2026. The legacy app (app/MRSolveLegacyApp.m) stays
% launchable until M7.
%
%   app = MRSolveDash                       newest run in <suite>/runs
%   app = MRSolveDash(store)                a RunStore (tests: RunStore(<temporary run root>))
%   app = MRSolveDash(store, runA, runB)    explicit runs (runB = compare, optional; '' = none)
%   app = MRSolveDash(..., struct('visible', false))   hidden window (tests)
%   app.show('Lap'); app.selectRuns(idA, idB); app.refresh(); delete(app)
%
% Never solves, scores or reads files itself (tests/app/test_viz_readonly.m): everything comes through app.store.
% Pages live in app/pages/page<Key>.m: P = page<Key>(parent) -> struct .render(store, runA, runB) (.panel set here).
properties (SetAccess = private)
    fig; store; runA = ''; runB = ''
    pages = struct(); rendered = struct()
end
properties (Constant)
    PAGES = {'Runs', 'Car', 'Corners', 'Setup', 'Mass', 'Aero', 'IntakeExhaust', 'Lap', 'Structure', 'Robustness', 'Revisions', 'Export'}
    TITLES = {'Runs / jobs', 'Car / spec', 'Corners & kinematics', 'Setup', 'Mass & layout', 'Aero map', 'Intake & exhaust', ...
        'Lap & events', 'Structure', 'Robustness', 'Revisions', 'Export / CAD'}
    MILESTONE = {'M1', 'M2', 'M3', 'M6', 'M5', 'M6', 'M6', 'M1', 'M5', 'M2', 'M4', 'M3'}   % DESIGN.md section 9
    IMPLEMENTED = {'Runs', 'Mass', 'Aero', 'IntakeExhaust', 'Lap', 'Robustness'}
end
properties (Access = private)
    grid; nav; host; banner; runDD; cmpDD; statusLbl
end

methods
    function app = MRSolveDash(store, runA, runB, opts)
        if nargin < 1 || isempty(store), store = RunStore(); end
        if nargin < 4 || isempty(opts), opts = struct(); end
        app.store = store;
        T = store.list();
        if nargin >= 2 && ~isempty(runA), app.runA = char(runA);
        elseif height(T) > 0, app.runA = T.runId{1}; end                 % list() is newest first
        if nargin >= 3 && ~isempty(runB), app.runB = char(runB); end
        vis = 'on'; if isfield(opts, 'visible') && ~opts.visible, vis = 'off'; end
        app.build(T, vis);
        app.show('Runs');
    end

    function delete(app)
        if ~isempty(app.fig) && isvalid(app.fig), delete(app.fig); end
    end

    function show(app, key)
        % build the page on first show; render it only when run A / B (or their records) changed since it last drew
        key = char(key);
        if ~any(strcmp(MRSolveDash.PAGES, key)), error('MRSolveDash:page', 'Unknown page %s.', key); end
        if ~isfield(app.pages, key)
            panel = uipanel(app.host, 'BorderType', 'none', 'Units', 'normalized', 'Position', [0 0 1 1], 'Visible', 'off');
            if any(strcmp(MRSolveDash.IMPLEMENTED, key))
                P = feval(['page' key], panel);
            else
                P = pagePending(panel, MRSolveDash.TITLES{strcmp(MRSolveDash.PAGES, key)}, MRSolveDash.MILESTONE{strcmp(MRSolveDash.PAGES, key)});
            end
            P.panel = panel;
            app.pages.(key) = P;
        end
        fn = fieldnames(app.pages);
        for k = 1:numel(fn), app.pages.(fn{k}).panel.Visible = 'off'; end
        app.pages.(key).panel.Visible = 'on';
        stamp = app.stampOf();
        if ~isfield(app.rendered, key) || ~strcmp(app.rendered.(key), stamp)
            try
                app.pages.(key).render(app.store, app.runA, app.runB);
                app.status('');
            catch err
                app.status(sprintf('%s: %s', key, err.message));     % a page error is a note, never a crash
            end
            app.rendered.(key) = stamp;
        end
        app.nav.Value = MRSolveDash.TITLES{strcmp(MRSolveDash.PAGES, key)};
    end

    function selectRuns(app, runA, runB)
        app.runA = char(runA); if nargin > 2, app.runB = char(runB); end
        % keep the dropdowns on the selected runs (15 Nov 2026: a programmatic selection left Run A showing the old run)
        if any(strcmp(app.runDD.Items, app.runA)), app.runDD.Value = app.runA; end
        if any(strcmp(app.cmpDD.Items, app.runB)), app.cmpDD.Value = app.runB; end
        app.refreshBanner();
        app.show(MRSolveDash.PAGES{strcmp(MRSolveDash.TITLES, app.nav.Value)});
    end

    function refresh(app)
        % re-read the run list (new runs, finished stages); pages re-render when their run records changed
        T = app.store.list();
        ids = runIds(T);
        app.runDD.Items = ids; app.runDD.Value = pickItem(ids, app.runA);
        app.cmpDD.Items = [{''}, ids]; app.cmpDD.Value = pickItem([{''}, ids], app.runB);
        app.runA = app.runDD.Value; app.runB = app.cmpDD.Value;
        app.refreshBanner();
        app.show(MRSolveDash.PAGES{strcmp(MRSolveDash.TITLES, app.nav.Value)});
    end

    function t = bannerText(app), t = app.banner.Text; end
    function t = statusText(app), t = app.statusLbl.Text; end
end

methods (Access = private)
    function build(app, T, vis)
        app.fig = uifigure('Name', 'MRSolveDash', 'Position', [60 40 1500 900], 'Visible', vis);
        app.grid = uigridlayout(app.fig, [3 2]); app.grid.ColumnWidth = {190, '1x'}; app.grid.RowHeight = {30, '1x', 22};
        top = uigridlayout(app.grid, [1 6]); top.Layout.Row = 1; top.Layout.Column = [1 2]; top.Padding = [0 0 0 0];
        top.ColumnWidth = {45, 230, 65, 230, 70, '1x'};
        ids = runIds(T);
        uilabel(top, 'Text', 'Run A');
        app.runDD = uidropdown(top, 'Items', ids, 'Value', pickItem(ids, app.runA), ...
            'ValueChangedFcn', @(s, ~) app.selectRuns(s.Value, app.runB));
        uilabel(top, 'Text', 'Compare');
        app.cmpDD = uidropdown(top, 'Items', [{''}, ids], 'Value', pickItem([{''}, ids], app.runB), ...
            'ValueChangedFcn', @(s, ~) app.selectRuns(app.runA, s.Value));
        uibutton(top, 'Text', 'Refresh', 'ButtonPushedFcn', @(~, ~) app.refresh());
        app.banner = uilabel(top, 'Text', '', 'FontWeight', 'bold');
        app.nav = uilistbox(app.grid, 'Items', MRSolveDash.TITLES, 'Value', MRSolveDash.TITLES{1}, ...
            'ValueChangedFcn', @(s, ~) app.show(MRSolveDash.PAGES{strcmp(MRSolveDash.TITLES, s.Value)}));
        app.nav.Layout.Row = 2; app.nav.Layout.Column = 1;
        app.host = uipanel(app.grid, 'BorderType', 'none'); app.host.Layout.Row = 2; app.host.Layout.Column = 2;
        app.statusLbl = uilabel(app.grid, 'Text', '', 'FontColor', [0.75 0.3 0.2]);
        app.statusLbl.Layout.Row = 3; app.statusLbl.Layout.Column = [1 2];
        app.refreshBanner();
    end

    function refreshBanner(app)
        % run A from run.json only: spec, status, ctx, the score stage's summary (never a .mat)
        if isempty(app.runA), app.banner.Text = 'No run records yet: runSolveline(''MR002F'', ''derive'') or submitJob.'; return, end
        try
            R = app.store.run(app.runA);
        catch err
            app.banner.Text = sprintf('Run %s unreadable: %s', app.runA, err.message); return
        end
        txt = sprintf('%s  |  %s %s  |  %s', R.runId, R.spec.id, R.solveline, R.status);
        if ~isempty(R.ctx.name), txt = sprintf('%s  |  ctx %s (%s)', txt, R.ctx.name, R.ctx.hash(1:min(8, end))); end
        k = find(strcmp({R.stages.name}, 'score') & ismember({R.stages.status}, {'done', 'cached'}), 1);
        if ~isempty(k)
            sm = R.stages(k).summary;
            txt = sprintf('%s  |  %s: %.1f capped / %.1f uncapped', txt, sm.fidelity, sm.pointsCapped.total, sm.pointsUncapped.total);
        end
        if isstruct(R.codeVersion) && isfield(R.codeVersion, 'dirty') && isequal(R.codeVersion.dirty, true)
            txt = [txt '  |  code had uncommitted changes'];
        end
        app.banner.Text = txt;
    end

    function s = stampOf(app)
        s = [app.runA '@' app.store.stamp(app.runA) '|' app.runB];
        if ~isempty(app.runB), s = [s '@' app.store.stamp(app.runB)]; end
    end

    function status(app, msg), app.statusLbl.Text = msg; end
end
end

function ids = runIds(T)
if height(T) == 0, ids = {''}; else, ids = reshape(T.runId, 1, []); end
end

function v = pickItem(items, want)
if any(strcmp(items, want)), v = want; else, v = items{1}; end
end
