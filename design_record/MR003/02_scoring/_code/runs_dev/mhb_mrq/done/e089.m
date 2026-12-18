% e089: rear rocker PARALLEL-TO-CU-PM concept seed (RR4): ear host saddle 10 / Lmax 45 / centre 18 / forks off + axis within 3 deg of CU-PM, both ears on CU-PM (runs/_dev/rearact4/rr_seed4.m)
clear rr_seed4 rr_setup evaluateActuationR evaluateActuationR_eh; rehash; RR_EH = struct('saddle', 10, 'Lmax', 45, 'centre', 18, 'forks', false); RR_EH.axisTube = {'CU', 'PM'}; RR_EH.axisTol = 3; RR_LABEL = 'RR4';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact4\rr_seed4.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
try, rmpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact4'); catch, end
