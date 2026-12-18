% e102 (= e096 with the REAL NARRco r0 solids as boxes in fwCheck): ergonomics r2 footwell re-check of adopted / variant / as-issued front-steer points (runs/_dev/steer/st_fw.m)
clear st_fw st_setup st_eval fwCheck; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_fw.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
