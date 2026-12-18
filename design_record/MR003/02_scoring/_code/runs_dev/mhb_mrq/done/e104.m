% e104: item-6 mass AUDIT + reconciliation (LV battery, seat shell CG) + systems r2 rows + low-CG layout rows, re-scored (runs/_dev/mhb/rad/mass_r2.m)
clear mass_r2; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mass_r2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
