% e073: front steering-only re-solve, pass 3 (steering arm past the rotor plane relaxation; runs/_dev/steer/st_solve3.m)
clear st_solve3 st_eval st_setup; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_solve3.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
