% e068: REAR actuation re-solve with the lead's ear-host rule, SEED job (runs/_dev/rearact/rr_seed.m)
clear rr_setup rr_seed evaluateActuationR evaluateActuationR_h11; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
