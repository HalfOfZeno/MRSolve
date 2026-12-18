% e071: rear ear-host SEED variant RR2 (saddle 10, lever <= 45: a plain-plate ear like the front F05C ears, lever 31-34 + saddle); starts RR1 minimax point + r6.3e corner
clear rr_setup rr_seed2 evaluateActuationR evaluateActuationR_h11; rehash; RR_EH = struct('saddle', 10, 'Lmax', 45); RR_LABEL = 'RR2';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_seed2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
