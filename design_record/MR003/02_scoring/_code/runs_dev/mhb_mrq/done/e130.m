% e130: RR5 ISSUE - FE on the e128 point + hardpoints / loads CSVs (runs/_dev/rearact5/rr5_issue.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5_issue.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
