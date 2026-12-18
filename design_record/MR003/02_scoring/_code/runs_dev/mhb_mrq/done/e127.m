% e127: RR5 frame / host FE on the RR5 (v1) seed-2 points = RR5 design (front ear on an ear-plane bridge plate at PM, rear ear on PB-PM)
RR5_FILE = 'RR5_seed.mat';
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5\rr5_fe.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, fclose('all'); catch, end, end
clear RR5_FILE;
