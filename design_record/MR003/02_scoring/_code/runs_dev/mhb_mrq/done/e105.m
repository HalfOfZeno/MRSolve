% e105: (1) footwell r2 re-check with the REAL NARRco r0 boxes (st_fw.m); (2) TRI Y 144.75 variant: FE with the moved rack, pickup + front upright loads, hardpoints (st_issue.m, ST_V, NOT issued)
clear st_fw st_issue st_setup st_eval fwCheck upLoads; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_fw.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
clear st_issue st_setup st_eval fwCheck upLoads; rehash; ST_KO = ''; ST_ISSUE = false; ST_TAG = 'variant144'; ST_V = [-122.72 144.75 309.1408 -104.81906 554.83373 340.32774];
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_issue.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
clear ST_V ST_TAG;
