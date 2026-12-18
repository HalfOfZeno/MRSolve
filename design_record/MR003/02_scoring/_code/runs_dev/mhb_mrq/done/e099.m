% e099: REAR-STEER rack screen on r6.3e (lead): sign check of the lock rows, rack-station grid with TRO / TRI Y solve, T 4.2.1 band, column UJ, ergonomics r2 capsules (runs/_dev/steer/rs_screen.m)
clear rs_screen st_setup st_eval fwCheck; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\rs_screen.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
