% e047: r6.3c FE + pass rules + r6p3c_final.mat (shadow script mhbR63c.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbR63c.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
