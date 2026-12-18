% e111: (c) aero map r3 re-score (parts in BA1 + family route) and (d) RH1 recommendation + FW ClA x1.35 / CoP 0.45 on car (c) (runs/_dev/mhb/rad/r3score.m)
clear r3score; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\r3score.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
