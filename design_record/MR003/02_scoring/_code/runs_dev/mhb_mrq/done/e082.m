% e082: ergonomics A2 scoring, part 2 - stretched-frame FE estimate, mass / CG / yaw inertia, lap-sim points vs r6.3e (runs/_dev/a2/a2_score.m); nothing issued
clear a2_score aeroMapPartsWB; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\a2\a2_score.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
