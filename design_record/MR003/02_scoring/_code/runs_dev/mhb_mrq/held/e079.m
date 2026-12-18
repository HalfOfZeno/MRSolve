% e079: job 4 - pushrod-on-upright study, REAR (runs/_dev/pushup/pu_study.m; rear corner = r6.3e FINAL; ear-host rows reported, not applied)
clear pu_study pu_kin rr_setup evaluateActuationR evaluateActuationR_h11; rehash; PU_AXLE = 'rear'; clear RR_EH H11_HPR;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pushup\pu_study.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
