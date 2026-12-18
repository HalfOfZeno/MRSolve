% e059: radiator Config A vs B1 / B2 on the BA1 car, for the bodywork-r1 agent (shadow script runs/_dev/mhb/rad/rad_AB_r0.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\rad_AB_r0.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
