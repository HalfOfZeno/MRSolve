% e076: rear ear-host SEED variant RR3: saddle 10, lever <= 45, load line within 18 mm of the bearing mid-point (HK1516 centres 30.4 apart:
% B2 = R (0.5 + e / 30.4) -> raw s0 = C0 / B2 >= 2.1 at the R05B pivot load, systems r1 sec. 7 method), fork-clearance row off
clear rr_setup rr_seed2 evaluateActuationR evaluateActuationR_h11; rehash; RR_EH = struct('saddle', 10, 'Lmax', 45, 'centre', 18, 'forks', false); RR_LABEL = 'RR3';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_seed2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
