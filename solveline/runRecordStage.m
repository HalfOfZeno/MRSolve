function st = runRecordStage(row)
%RUNRECORDSTAGE One stage entry of a run record (every entry has exactly these fields, in this order).
%
%   st = runRecordStage(row)      row = one row of solvelineStages(which)
%
% FIELDS (units: s; times ISO 8601 UTC; hashes 16 hex)
%   .name .label .planNo .step .implemented (row.fn non-empty) .selected
%   .status      'pending' | 'running' | 'done' | 'cached' | 'failed' | 'gateFailed' | 'cancelled' | 'skipped' (not
%                selected) | 'notRun' (selected, not reached because an earlier stage failed / failed its gate) |
%                'interrupted' (the MATLAB running it was stopped mid-stage)
%   .started .finished .wall_s       wall time of this stage in this run (a cache hit costs the load time only)
%   .inputsHash  contentHash of the stage's inputs (spec hash, upstream cache keys, the stage's own input key)
%   .codeHash .codeFiles             hash and number of files of the stage file + its declared dependencies
%   .cacheKey    stageCache key = hash(name, codeHash, inputsHash)
%   .cacheHit    true when the output came from the cache; .cachedFrom = run id that computed it
%   .outputsPath the stored output, relative to the run root (runs/_cache/<stage>/<key>.mat)
%   .gate        .pass (true | false | [] not evaluated) .message .metrics (struct)
%   .summary     small JSON-safe digest of the output (the stage's summary function)
%   .warnings    cellstr
%   .error       .identifier .message (empty strings when none)
%   .progress    .fraction (0..1) .message .time
st = struct();
st.name = row.name;
st.label = row.label;
st.planNo = row.planNo;
st.step = row.step;
st.implemented = ~isempty(row.fn);
st.selected = true;
st.status = 'pending';
st.started = '';
st.finished = '';
st.wall_s = NaN;
st.inputsHash = '';
st.codeHash = '';
st.codeFiles = 0;
st.cacheKey = '';
st.cacheHit = false;
st.cachedFrom = '';
st.outputsPath = '';
st.gate = struct('pass', [], 'message', '', 'metrics', struct());
st.summary = struct();
st.warnings = {};
st.error = struct('identifier', '', 'message', '');
st.progress = struct('fraction', 0, 'message', '', 'time', '');
end
