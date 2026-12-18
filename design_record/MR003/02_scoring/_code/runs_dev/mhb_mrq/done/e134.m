try, writelines("MRQ busy e134 " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e134: Monte Carlo on car (d2) (dash3 fork, 22 Nov 2026)
clear mc_mr003_d2; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\mc_mr003_d2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end

close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e134) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
