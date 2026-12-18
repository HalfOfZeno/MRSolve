% e096: ergonomics r2 footwell re-check (tapered capsules, 3 poses, both sides, full rack travel x heave) of the adopted steering, the TRI Y 144.75 variant and r6.3e as issued (runs/_dev/steer/st_fw.m)
clear st_fw st_setup st_eval fwCheck; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_fw.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
