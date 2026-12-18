% e118: RR5b rear rocker ears - REAR-FACE bridge plate at PM (one ear on the plate, one on a tube), seeds from RR5 / RR3 / R05B
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; AXLE = 'rear'; clear evaluateActuationR evaluateActuationR_h11;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5b_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
