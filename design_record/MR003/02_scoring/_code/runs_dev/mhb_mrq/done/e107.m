% e107: RH1 ride height / springing with the T 2.2.1 dynamic clearance row (+ FW static height and FW ClA scale to CoP 0.45 at the RH1 pick) on car (b) (runs/_dev/mhb/rad/rh1.m)
clear rh1; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\rh1.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
