try, writelines("MRQ busy e142 " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e142: imp3 (dash3 fork, 22 Nov 2026)
clear imp3; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash3\imp3.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
close all force;

close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e142) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
