function log = mr002f_corner_job(env, logName)
%MR002F_CORNER_JOB (5 Nov 2026) run tests/dev/dev_mr002f_corner.m on a pool worker with the given environment
% env = {'MR002F_AXLE','front', 'MR002F_RNG','61', ...}; every MR002F_* variable not given is cleared first, so a worker
% never inherits a previous job's settings. The log goes to reports/MR002F/<logName>.log
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(genpath(root)); cd(root);
for v = {'MR002F_AXLE','MR002F_SEED','MR002F_NSTARTS','MR002F_RNG','MR002F_STAGES','MR002F_KW','MR002F_BEND','MR002F_RACK', ...
         'MR002F_SEEDFILE','MR002F_TAG','MR002F_ACK','MR002F_ACKLO','MR002F_BSTOL','MR002F_DRY','MR002F_TLSIDE','MR002F_TLX', ...
         'MR002F_LOWBASE','MR002F_PLANAR','MR002F_TIEACK'}
    setenv(v{1}, '');
end
for k = 1:2:numel(env), setenv(env{k}, env{k + 1}); end
log = evalc('run(fullfile(root, ''tests'', ''dev'', ''dev_mr002f_corner.m''))');
fid = fopen(fullfile(root, 'reports', 'MR002F', [logName '.log']), 'w'); fprintf(fid, '%s', log); fclose(fid);
end
