% e122: RR5c rear rocker ears - COMPACT rear-face bridge plate at PM, seeds RR5 v1 / RR5b
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; AXLE = 'rear'; clear evaluateActuationR evaluateActuationR_h11;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5c_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
