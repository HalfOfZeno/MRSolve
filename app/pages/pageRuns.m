function P = pageRuns(parent)
%PAGERUNS Runs / jobs page of MRSolve (DESIGN.md section 4, page 1; milestone M1, 15 Nov 2026).
% Answers: is the run done, which gates passed, how long it took, what is queued. Reads run.json files and the job
% queue only (RunStore.list / run / jobs); never opens a stage output.
g = uigridlayout(parent, [3 2]); g.RowHeight = {'1x', '1x', 26}; g.ColumnWidth = {'3x', '2x'};
ui.runs = uitable(g, 'ColumnSortable', true); ui.runs.Layout.Row = 1; ui.runs.Layout.Column = [1 2];
ui.stages = uitable(g); ui.stages.Layout.Row = 2; ui.stages.Layout.Column = 1;
ui.jobs = uitable(g); ui.jobs.Layout.Row = 2; ui.jobs.Layout.Column = 2;
ui.note = uilabel(g, 'Text', ''); ui.note.Layout.Row = 3; ui.note.Layout.Column = [1 2];
P = struct('title', 'Runs / jobs', 'render', @render, 'ui', ui);

    function render(store, runA, ~)
        T = store.list();
        if height(T) == 0
            ui.runs.Data = table(); ui.stages.Data = table(); ui.note.Text = 'No run records yet.';
        else
            ui.runs.Data = T(:, {'runId', 'specId', 'solveline', 'status', 'nDone', 'nStages', 'gatePass', 'fidelity', ...
                'pointsCapped', 'pointsUncapped', 'ctxName', 'wall_s', 'created', 'gitRev', 'dirty'});
        end
        if ~isempty(runA)
            R = store.run(runA);
            s = R.stages; sel = [s.selected];
            s = s(sel);
            gp = arrayfun(@(x) gateText(x.gate), s, 'UniformOutput', false);
            ui.stages.Data = table({s.name}', {s.label}', {s.status}', [s.wall_s]', [s.cacheHit]', gp(:), ...
                'VariableNames', {'stage', 'label', 'status', 'wall_s', 'cacheHit', 'gate'});
            msg = sprintf('Run %s: %s, %d of %d selected stages finished.', R.runId, R.status, ...
                nnz(ismember({s.status}, {'done', 'cached'})), numel(s));
            if ~isempty(R.error.message), msg = sprintf('%s  Error in stage %s: %s', msg, R.error.stage, R.error.message); end
            if ~isempty(R.warnings), msg = sprintf('%s  Warnings: %s', msg, strjoin(R.warnings, ' | ')); end
            ui.note.Text = msg;
        end
        Q = store.jobs();
        J = [Q.queue, Q.running, Q.done, Q.failed, Q.cancelled];
        if isempty(J)
            ui.jobs.Data = table({'(job queue empty)'}, 'VariableNames', {'jobs'});
        else
            ui.jobs.Data = struct2table(J(:), 'AsArray', true);
        end
        if ~isempty(Q.workers)
            w = Q.workers{1};
            if isfield(w, 'state'), ui.note.Text = sprintf('%s  Worker: %s.', ui.note.Text, char(w.state)); end
        end
    end
end

function t = gateText(g)
if ~isstruct(g) || ~isfield(g, 'pass') || isempty(g.pass), t = '-';
elseif g.pass, t = ['pass: ' char(g.message)];
else, t = ['FAIL: ' char(g.message)]; end
end
