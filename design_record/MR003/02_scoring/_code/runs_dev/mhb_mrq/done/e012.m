% e012 (task 4): run the shadow script mhbLight2.m (revised load set, re-size, gusset trade, subset search, 180 MPa comparison)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbLight2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
