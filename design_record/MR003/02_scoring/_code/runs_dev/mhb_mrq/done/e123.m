% e123: RR5 frame / host FE on the RR5c points
RR5_FILE = 'RR5c_seed.mat';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5_fe.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
clear RR5_FILE;
