function stageNotImplemented(row, which)
%STAGENOTIMPLEMENTED The stub every not-yet-built stage runs: it ERRORS, naming the stage and the step that builds it.
%
%   stageNotImplemented(row, which)     row = solvelineStages(which) entry with an empty .fn
%
% Error id MRSolve:notImplemented, message "... is not implemented (Step N)". runSolveline records it as the stage's
% error in run.json (status 'failed') and rethrows it, so a solveline never silently skips a stage it was asked to run.
% Run only the implemented stages with opts.stages (e.g. {'score'}).
error('MRSolve:notImplemented', ['Stage ''%s'' (%s, plan stage %s of the %s solveline) is not implemented (Step %d). ' ...
    'Select implemented stages with opts.stages, e.g. runSolveline(spec, ''derive'', struct(''stages'', {{''score''}})).'], ...
    row.name, row.label, row.planNo, which, row.step);
end
