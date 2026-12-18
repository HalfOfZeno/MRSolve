% e066: front steering-only re-solve, SOLVE job, re-run (e065 stopped on the FEAS label helper; runs/_dev/steer/st_solve.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_solve.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
