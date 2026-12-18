% pr_solveonly.m (script; SHADOW runs/_dev/pullrod): solve job from a saved seed (LABEL_seed.mat). Needs LABEL, PR_PULL, PR_MU. Same solver settings as h11_solve.
pr_Z = load(fullfile('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod', [LABEL '_seed.mat'])); H11_HPF = pr_Z.pr_hpS;
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_setup.m'); cc.actuationExtra.front.minTransmissionAngle_deg = PR_MU; if exist('PR_MIS', 'var') && ~isempty(PR_MIS), cc.actuationExtra.front.rodEndMisalign = PR_MIS; end; if exist('PR_MRLO', 'var') && ~isempty(PR_MRLO), cc.actuationExtra.front.motionRatioAbs = [PR_MRLO 1.3]; end; cs(strcmp(cs(:, 1), 'geometry.hpFront'), 2) = {pr_Z.pr_hpS};
pr_fid = fopen(fullfile(PR, [LABEL '_solve_report.txt']), 'w'); pr_t0 = tic; pr_car = h11_car(Lq, S, cs, cc); pr_rp = rankedParams(pr_car, 'front');
try
    so = struct('mode', 'optimize', 'layoutRun', LAYOUT_RUN, 'nStarts', 12, 'direct', true, 'axles', {{'front'}}, 'rankedStages', 'actuation', 'seed', 'car', 'cc', cc, ...
        'rankingFile', fullfile(root, 'reports', 'ranking', 'ranking_v2c.mat'), 'carSet', {cs});
    pr_run = runSolveline('MR002G', 'derive', struct('stages', {{'corners'}}, 'stageOpts', struct('corners', so)));
    pr_s = pr_run.stages(strcmp({pr_run.stages.name}, 'corners')); pr_o = getfield(load(fullfile(root, pr_s.outputsPath)), 'out');
    fprintf(pr_fid, '%s %s (%.0f s) | solver feasible %g gMax %.3g | %s\n', pr_run.runId, pr_run.status, toc(pr_t0), pr_o.solve.front.feasible, pr_o.solve.front.gMax, pr_s.gate.message);
    st = pr_o.solve.front.actuationStages; for k = 1:numel(st), fprintf(pr_fid, '  stage %d %s: value %.4f target %.4f error %.4f\n', k, st(k).metric, st(k).value, st(k).target, st(k).error); end
    pr_hpR = pr_o.hp.front; fprintf(pr_fid, '  direct score: %s\n', jsonencode(pr_o.direct));
catch pr_e, fprintf(pr_fid, 'SOLVE ERROR %s\n', getReport(pr_e, 'extended', 'hyperlinks', 'off')); pr_hpR = pr_Z.pr_hpS; end
pr_cX = hpToCorner(pr_hpR, pr_rp, 'front'); pr_tag = 'SOLVE RESULT'; pr_metrics; fclose(pr_fid);
save(fullfile(PR, [LABEL '_result.mat']), 'pr_hpR'); type(fullfile(PR, [LABEL '_solve_report.txt']));
