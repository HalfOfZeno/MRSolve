try, writelines("MRQ busy e144 " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e144: skirt +8 bound, new car (d2) = midpoint, clearance table (dash3 fork, 22 Nov 2026)
clear d2skirt; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash3\d2skirt.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e144) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
