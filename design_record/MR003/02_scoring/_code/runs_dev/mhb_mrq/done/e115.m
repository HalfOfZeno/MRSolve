% e115: RR5 rear rocker ears - bridge plate at PM seed (retry of e114 with hosts11 on the path)
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; AXLE = 'rear';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
