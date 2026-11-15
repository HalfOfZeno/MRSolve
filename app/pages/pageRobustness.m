function P = pageRobustness(parent)
%PAGEROBUSTNESS Robustness page of MRSolve (DESIGN.md section 4, page 9; milestone M2, 15 Nov 2026).
% Answers: how many points the car scores once its stated uncertainty is admitted (CFD-to-track downforce, CdA, driver
% skill, tyre grip ...), which factor that spread comes from, and whether the response surface behind it held up at
% the scored design points. Reads the 'monteCarlo' stage view (viewMonteCarlo via RunStore.view) of run A and,
% optionally, run B. Never scores.
g = uigridlayout(parent, [3 1]); g.RowHeight = {30, '1x', 170};
bar = uigridlayout(g, [1 3]); bar.ColumnWidth = {80, 120, '1x'}; bar.Padding = [0 0 0 0];
uilabel(bar, 'Text', 'Points:');
ui.metric = uidropdown(bar, 'Items', {'capped', 'uncapped'});
ui.note = uilabel(bar, 'Text', '');
tabs = uitabgroup(g);
ui.axDist = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Score distribution'), [1 1]));
ui.axShare = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Where the spread comes from'), [1 1]));
ui.axLoo = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Surrogate check'), [1 1]));
ui.axSens = uiaxes(uigridlayout(uitab(tabs, 'Title', 'Sensitivities'), [1 1]));   % 15 Nov 2026: stage sensitivities
ui.table = uitable(g);
state = struct('VA', [], 'VB', [], 'idA', '', 'idB', '');
ui.metric.ValueChangedFcn = @(~, ~) drawDist();
P = struct('title', 'Robustness', 'render', @render, 'ui', ui);

    function render(store, runA, runB)
        state = struct('VA', [], 'VB', [], 'idA', runA, 'idB', runB);
        if isempty(runA), ui.note.Text = 'No run selected.'; clearAll(); return, end
        [VS, stS] = store.view(runA, 'sensitivities');
        if strcmp(stS, 'ok'), drawSens(VS); else, cla(ui.axSens, 'reset'); title(ui.axSens, sprintf('stage sensitivities: %s', stS)); end
        [state.VA, st] = store.view(runA, 'monteCarlo');
        if ~strcmp(st, 'ok')
            ui.note.Text = sprintf('Stage monteCarlo: %s in run %s (evaluate solveline).', st, runA); clearAll(); return
        end
        if ~isempty(runB)
            [VB, stB] = store.view(runB, 'monteCarlo');
            if strcmp(stB, 'ok'), state.VB = VB; end
        end
        V = state.VA;
        ui.note.Text = sprintf('%s | %s | ctx %s | surrogate LOO max %.2f pts | %s', V.specId, V.fidelity, V.ctx.name, ...
            V.surrogate.looMaxErr_pts, strjoin(V.warnings, ' | '));
        drawDist(); drawShare(); drawLoo(); fillTable();
    end

    function drawDist()
        if isempty(state.VA), return, end
        vizScoreDistribution(ui.axDist, state.VA, struct('metric', ui.metric.Value, 'compare', state.VB, ...
            'labelA', state.idA, 'labelB', state.idB));
    end

    function drawShare()
        F = state.VA.factors; ax = ui.axShare; cla(ax, 'reset');
        barh(ax, [F.varianceShare], 'FaceColor', [0.20 0.45 0.75]);
        ax.YTick = 1:numel(F); ax.YTickLabel = {F.name}; ax.TickLabelInterpreter = 'none';
        xlabel(ax, 'share of the capped-score variance (one factor varied, the others at their means)');
        xlim(ax, [0 1]); grid(ax, 'on');
    end

    function drawLoo()
        d = state.VA.design; ax = ui.axLoo; cla(ax, 'reset'); hold(ax, 'on');
        plot(ax, [d.uncapped], [d.looErrUncapped], 'o', 'MarkerFaceColor', [0.20 0.45 0.75], 'MarkerEdgeColor', 'none');
        plot(ax, [d.capped], [d.looErrCapped], 's', 'MarkerFaceColor', [0.85 0.45 0.15], 'MarkerEdgeColor', 'none');
        yline(ax, 0, 'k-');
        xlabel(ax, 'real score at the design point (pts)'); ylabel(ax, 'leave-one-out prediction - real (pts)');
        legend(ax, {'uncapped', 'capped'}, 'Location', 'best'); grid(ax, 'on'); hold(ax, 'off');
    end

    function fillTable()
        F = state.VA.factors;
        ui.table.Data = table({F.name}', {F.path}', {F.mode}', {F.dist}', [F.mean]', [F.sd]', [F.lo]', [F.hi]', ...
            [F.varianceShare]', {F.source}', 'VariableNames', {'factor', 'path', 'mode', 'dist', 'mean', 'sd', 'lo', 'hi', 'share', 'source'});
    end

    function drawSens(VS)
        % tornado: points per one step of each lever (uncapped), largest first, with the step in the label
        o = VS.order(end:-1:1); R = VS.rows(o); ax = ui.axSens; cla(ax, 'reset');
        v = [R.perStepU]; v(~isfinite(v)) = 0;
        b = barh(ax, v, 'FaceColor', 'flat'); b.CData = repmat([0.20 0.45 0.75], numel(v), 1); b.CData(v < 0, :) = repmat([0.85 0.45 0.15], nnz(v < 0), 1);
        ax.YTick = 1:numel(R); ax.YTickLabel = arrayfun(@(r) sprintf('%s (+%g %s)', r.name, r.step, r.unit), R, 'UniformOutput', false);
        ax.TickLabelInterpreter = 'none'; grid(ax, 'on'); xline(ax, 0, 'k-');
        xlabel(ax, 'FS points (uncapped) per one step'); 
        title(ax, sprintf('%s, bars %s at %s N m/deg, %s', VS.specId, VS.bars, mat2str(VS.barsAt, 4), VS.ctx.name), 'Interpreter', 'none');
    end

    function clearAll()
        cla(ui.axDist, 'reset'); cla(ui.axShare, 'reset'); cla(ui.axLoo, 'reset'); ui.table.Data = table();
    end
end
