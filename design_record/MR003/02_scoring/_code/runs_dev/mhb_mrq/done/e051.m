% e051: r6.3c FE with F05C + rocker bracket on BX-PU (shadow script mhbF05Cbracket.m); stops the queue at the end
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbF05Cbracket.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, mrqStop = true; end
