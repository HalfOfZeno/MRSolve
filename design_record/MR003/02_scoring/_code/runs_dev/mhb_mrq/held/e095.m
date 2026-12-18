% e095 (= e088 / e090 / e092, re-queued last): queue item 7 - Monte Carlo robustness of the ITEM-6 r1 MR003 car (mass_r6p3e_r1.mat if present), stageMonteCarlo method and spreads (runs/_dev/mhb/rad/mc_mr003.m)
clear mc_mr003; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
