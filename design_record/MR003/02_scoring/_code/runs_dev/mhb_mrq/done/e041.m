% e041: re-run of e040 with the frame tools back on the path (the actuation set-up h11_setup removes runs\_dev\frame and frame2 from the path in this instance)
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame', '-begin'); addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2', '-begin'); addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb', '-begin'); rehash path;
fprintf('bfeGussetCredit: %s | mhbStrength: %s | aeroMountLoads: %s\n', which('bfeGussetCredit'), which('mhbStrength'), which('aeroMountLoads'));
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\amr\MR003_aero_mounts_FE_job_r0.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
