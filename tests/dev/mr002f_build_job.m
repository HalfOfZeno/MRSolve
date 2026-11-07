function log = mr002f_build_job(fronts, rears)
%MR002F_BUILD_JOB (5 Nov 2026) package build (dev_mr002f_build, cached scores, no re-score) + README on a pool worker.
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(genpath(root)); cd(root);
setenv('MR002F_FRONTS', fronts); setenv('MR002F_REARS', rears); setenv('MR002F_SKIPSCORE', '1'); setenv('MR002F_TEST', '');
log = evalc('run(fullfile(root, ''tests'', ''dev'', ''dev_mr002f_build.m'')); run(fullfile(root, ''tests'', ''dev'', ''dev_mr002f_readme.m''))');
fid = fopen(fullfile(root, 'reports', 'MR002F', 'CAD', 'MR002F_build.log'), 'w'); fprintf(fid, '%s', log); fclose(fid);
end
