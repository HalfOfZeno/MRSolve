% e064: front steering-only re-solve, SEED job, re-run (e063 stopped on a script-order bug in the print helper; runs/_dev/steer/st_seed.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
