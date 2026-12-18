try, writelines("MRQ busy e147 " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e147: floor_study (rpm floor vs gearing; dash3 fork restart, 22 Nov 2026)
clear floor_study; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash3\perf\floor_study.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e147) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
