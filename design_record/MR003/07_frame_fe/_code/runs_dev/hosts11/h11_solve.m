% H11_SOLVE (script; 19 Nov 2026): the full ranked ACTUATION-ONLY solve of one axle on the real frame r6.1.
% Needs AXLE ('front' | 'rear'), LABEL ('F04G' | 'R05B') and the seeds H11_HPF / H11_HPR (h11_setup) in the workspace.
% Solver settings = the reference jobs (tests/results/solve_F04F_job.m, runs/_dev/hosts10/R06A_solve_job.m): mode
% optimize on the L04B layout, nStarts 12, direct lap-sim score, rankedStages 'actuation', seed 'car', ranking_v2c,
% default budget and tolerances (lexOptimize: swarm 60 x 80, up to 6 + 1 swarms per stage, SQP polish 8000 evaluations,
% constraint tolerance 1e-6); no pivot-load-ratio cap (row inactive).
h11_setup;
h11_fid = fopen(fullfile(H11, [LABEL '_solve.txt']), 'w');
fprintf(h11_fid, '%s: %s actuation-only solve on frame r6.1, %s\nlayout run %s\nevaluateCornerR: %s\nevaluateActuationR: %s\nrows: %s; %d tubes, %d i/e capsules\n', ...
    LABEL, AXLE, char(datetime('now')), LAYOUT_RUN, which('evaluateCornerR'), which('evaluateActuationR'), cc.actuationExtra.(AXLE).rowsVersion, ...
    size(cc.actuationExtra.(AXLE).realFrame.T, 1), numel(cc.actuationExtra.(AXLE).realFrame.ie));
try
    h11_t0 = tic;
    so = struct('mode', 'optimize', 'layoutRun', LAYOUT_RUN, 'nStarts', 12, 'direct', true, 'axles', {{AXLE}}, 'rankedStages', 'actuation', 'seed', 'car', 'cc', cc, ...
        'rankingFile', fullfile(root, 'reports', 'ranking', 'ranking_v2c.mat'), 'carSet', {cs});
    h11_run = runSolveline('MR002G', 'derive', struct('stages', {{'corners'}}, 'stageOpts', struct('corners', so)));
    h11_s = h11_run.stages(strcmp({h11_run.stages.name}, 'corners'));
    fprintf(h11_fid, '%s %s (%.0f s)\n%s\n', h11_run.runId, h11_run.status, toc(h11_t0), h11_s.gate.message); fprintf(h11_fid, '  %s\n', h11_s.warnings{:});
    h11_Qo = load(fullfile(root, h11_s.outputsPath)); h11_o = h11_Qo.out;
    fprintf(h11_fid, '  %s actuation: solver feasible %g, gMax %.3g; report feasible %g, gMax %.3g (%d rows violated)\n  %s\n', AXLE, h11_o.solve.(AXLE).feasible, h11_o.solve.(AXLE).gMax, ...
        h11_o.(AXLE).feasible, h11_o.(AXLE).gMax, h11_o.(AXLE).nViolated, jsonencode(h11_o.(AXLE).actuation));
    h11_st = h11_o.solve.(AXLE).actuationStages;
    for h11_k = 1:numel(h11_st), fprintf(h11_fid, '  stage %d %s: value %.4f target %.4f error %.4f (tol %.3g)\n', h11_k, h11_st(h11_k).metric, h11_st(h11_k).value, h11_st(h11_k).target, h11_st(h11_k).error, h11_st(h11_k).tol); end
    h11_res = struct('label', LABEL, 'axle', AXLE, 'runId', h11_run.runId, 'status', h11_run.status, 'gate', h11_s.gate, 'hp', h11_o.hp.(AXLE), 'solve', h11_o.solve.(AXLE), ...
        'report', h11_o.(AXLE), 'direct', h11_o.direct, 'outputsPath', h11_s.outputsPath, 'time_s', toc(h11_t0));
    save(fullfile(H11, [LABEL '_result.mat']), 'h11_res');
catch h11_e
    fprintf(h11_fid, 'ERROR %s\n', getReport(h11_e, 'extended', 'hyperlinks', 'off'));
end
fprintf(h11_fid, 'done\n'); fclose(h11_fid);
