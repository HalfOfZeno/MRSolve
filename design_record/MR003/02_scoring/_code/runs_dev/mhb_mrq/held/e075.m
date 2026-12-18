% e075: queue item 5 - aero balance: MRSolve optimum CoP + cheapest physical change (runs/_dev/mhb/rad/aero_cop_r0.m)
clear aero_cop_r0; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\aero_cop_r0.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
