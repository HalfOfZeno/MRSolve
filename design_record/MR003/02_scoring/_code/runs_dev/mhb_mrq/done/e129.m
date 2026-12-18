% e129: FW r4 candidates (parts blocks L/M/H/M-noskirt, RW H) on car (d1) h 65 (runs/_dev/mhb/rad/r4score.m)
clear r4score; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\r4score.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
