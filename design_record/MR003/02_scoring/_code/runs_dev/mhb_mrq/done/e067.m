% e067: front steering-only re-solve, SOLVE job, re-run (e066 ran a cached copy of the old st_solve.m: clear + rehash first)
clear st_solve st_eval st_setup st_seed; rehash; fprintf('st_solve.m modified %s\n', char(datetime(dir('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_solve.m').datenum, 'ConvertFrom', 'datenum')));
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_solve.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
