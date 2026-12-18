% e069: front steering-only re-solve, SOLVE pass 2 (TRO box opened to the upright design space; max-Ackermann pass; runs/_dev/steer/st_solve2.m)
clear st_solve2 st_eval st_setup; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_solve2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
