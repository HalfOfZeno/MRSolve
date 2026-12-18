% e100 (= e094 / e097): item 5 re-run - CoP / FW-height sweep with T 2.2.1 static + dynamic pitch / heave clearance on the ITEM-6 r1 car, option (b) FW ClA (runs/_dev/mhb/rad/aero_cop_r1.m)
clear aero_cop_r1; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\aero_cop_r1.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
