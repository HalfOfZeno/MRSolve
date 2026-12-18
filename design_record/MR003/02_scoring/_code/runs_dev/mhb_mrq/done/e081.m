% e081: ergonomics A2 scoring, part 1 - steering feasibility with the rack forward (runs/_dev/a2/a2_steer.m); nothing issued
clear a2_steer st_eval st_setup; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\a2\a2_steer.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
