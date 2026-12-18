% e078: job 4 - pushrod-on-upright study, FRONT (runs/_dev/pushup/pu_study.m)
clear pu_study pu_kin st_eval st_setup; rehash; PU_AXLE = 'front'; clear RR_EH H11_HPR;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pushup\pu_study.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
