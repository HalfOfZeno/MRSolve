% e120: RH1 FW-height redo (T 2.1.4: FW >= 80), 4-corner packers, car (d1) = FW h 80 (runs/_dev/mhb/rad/rh3.m)
clear rh3; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\rh3.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
