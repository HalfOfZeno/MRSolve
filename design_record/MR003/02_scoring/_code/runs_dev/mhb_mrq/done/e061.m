% e061: OPTION FE on r6.3e: rear posts PB-PM 31.75 x 2.108 (shadow script mhbR63eOpt.m; nothing issued)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbR63eOpt.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
