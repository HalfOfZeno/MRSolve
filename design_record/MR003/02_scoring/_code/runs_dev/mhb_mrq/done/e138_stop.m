try, writelines("MRQ busy e138_stop " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
% e138: no-op (stop moved to the end of the perf jobs, dash3 22 Nov)
disp('e138 no-op');

close all force; clearvars -except mrq*;
try, writelines("MRQ idle (after e138_stop) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
