function log = mr002f_tl_job(side, rngSeed)
%MR002F_TL_JOB (5 Nov 2026) rear re-solve with the toe-link inner box (frameTabCheck: RTLI was inside its post).
% Local re-solve from r91 (seed 'car'), MR002E wheel rates, both stages; writes solve_rear_car_r<rng>_kw_tl<side>.mat
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(genpath(root)); cd(root);
setenv('MR002F_AXLE', 'rear'); setenv('MR002F_SEEDFILE', 'solve_rear_car_r91_kw.mat'); setenv('MR002F_KW', 'ref');
setenv('MR002F_DRY', ''); setenv('MR002F_TLSIDE', side); setenv('MR002F_RNG', num2str(rngSeed));
setenv('MR002F_TAG', ['_kw_tl' side]); setenv('MR002F_NSTARTS', '10');
log = evalc('run(fullfile(root, ''tests'', ''dev'', ''dev_mr002f_corner.m''))');
fid = fopen(fullfile(root, 'reports', 'MR002F', sprintf('solve_rear_tl%s_r%d.log', side, rngSeed)), 'w'); fprintf(fid, '%s', log); fclose(fid);
end
