% e117: job 5 - Monte Carlo on car (d) (runs/_dev/mhb/rad/mc_mr003_d.m = mc_mr003.m with the fixed mcApply)
clear mc_mr003_d; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003_d.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
