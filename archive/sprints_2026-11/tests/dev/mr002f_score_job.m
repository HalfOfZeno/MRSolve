function log = mr002f_score_job(front, rear)
%MR002F_SCORE_JOB (5 Nov 2026) background FS-points score of one corner pair (dev_mr002f_score) on a pool worker.
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(genpath(root)); cd(root);
setenv('MR002F_FRONT', front); setenv('MR002F_REAR', rear);
log = evalc('run(fullfile(root, ''tests'', ''dev'', ''dev_mr002f_score.m''))');
[~, nr] = fileparts(rear);
fid = fopen(fullfile(root, 'reports', 'MR002F', ['score_' nr '.log']), 'w'); fprintf(fid, '%s', log); fclose(fid);
end
