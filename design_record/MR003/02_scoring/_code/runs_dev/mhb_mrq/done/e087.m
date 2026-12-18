% e087: queue item 6 - MR003 mass roll-up (r6.3e + designed parts, rows with basis) and full re-score (runs/_dev/mhb/rad/mass_r6p3e.m)
clear mass_r6p3e; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mass_r6p3e.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
