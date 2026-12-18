% e108: item 7 Monte Carlo on car (b) (mass_r6p3e_r2.mat) with the FIXED mcApply (CdA factor scales the aero-map CdA tables) and the CdA lo / hi pre-test (runs/_dev/mhb/rad/mc_mr003.m)
clear mc_mr003; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
