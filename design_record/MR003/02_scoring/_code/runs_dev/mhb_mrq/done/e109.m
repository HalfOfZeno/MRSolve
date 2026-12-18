% e109: ergonomics r3 compact-rack candidates J1..J4 (kinematics, lock / c-factor, r3 capsules) + pose B with raised clamps (runs/_dev/steer/st_r3.m)
clear st_r3 st_setup st_eval fwCheck; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_r3.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
