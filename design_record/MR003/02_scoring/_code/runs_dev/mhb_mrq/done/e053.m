% e053: r6.3d frame FE (shadow script mhbR63d.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbR63d.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
