% e091: adopted steering (e083 balanced, footwell >= 17) on r6.3e - footwell re-check (current capsules), FE with the moved rack, pickup + front upright loads (runs/_dev/steer/st_issue.m), NOT issued
clear st_issue st_setup st_eval upLoads; rehash; ST_KO = ''; ST_ISSUE = false;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_issue.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
