% e092 (= e088 / e090, re-queued behind e089 and e091): queue item 7 - Monte Carlo robustness of the item-6 MR003 car, stageMonteCarlo method and spreads (runs/_dev/mhb/rad/mc_mr003.m)
clear mc_mr003; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
