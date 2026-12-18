% e103: RP1 - rear PULLROD actuation seed on r6.3e (rod on the upper wishbone, low rocker on PB / DLa / DLb / CL, damper low), R05B quality rows (runs/_dev/rearact4/rp_seed.m)
clear rp_seed rr_setup evaluateActuationR evaluateActuationR_h11; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact4\rp_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
