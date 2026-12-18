% e124: RR5d rear rocker ears - FRONT-face bridge plate at PM (front ear on the plate, rear ear on PB-PM), seed RR5 v1
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; AXLE = 'rear'; clear evaluateActuationR evaluateActuationR_h11;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5d_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
