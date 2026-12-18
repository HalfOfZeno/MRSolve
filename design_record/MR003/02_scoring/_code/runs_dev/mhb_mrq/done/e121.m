% e121: Monte Carlo on the corrected car (d1) FW h 80 (runs/_dev/mhb/rad/mc_mr003_d1.m)
clear mc_mr003_d1; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003_d1.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
