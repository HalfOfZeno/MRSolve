% e022: lap traces MR003A + aero rev B RB (shadow script mhbLapTraces.m)
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbLapTraces.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
