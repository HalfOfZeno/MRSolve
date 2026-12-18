% e128: RR5 POLISH from the e115 seed-2 point (same rows, no relaxation) (runs/_dev/rearact5/rr5p_polish.m)
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; AXLE = 'rear'; clear evaluateActuationR evaluateActuationR_h11;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5p_polish.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
