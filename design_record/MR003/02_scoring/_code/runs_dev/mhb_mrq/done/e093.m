% e093: radiator agent r1 - A / B1 / B2 re-score with the corrected bodywork r1 + radiator r1 rows, A exit sweep (0.0560), and the ITEM-6 r1 car (runs/_dev/mhb/rad/rad_AB_r1.m)
clear rad_AB_r1; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\rad_AB_r1.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
