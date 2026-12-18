try, writelines("MRQ busy e146 " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e146: d2data re-run on the new (d2) (dash3 fork, 22 Nov 2026)
clear d2data; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash3\d2data.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e146) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
