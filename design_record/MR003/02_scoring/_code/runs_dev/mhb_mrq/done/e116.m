% e116: job 4 - RH1 re-run on car (d) (runs/_dev/mhb/rad/rh2.m; packer clearance-model + shadow heave_travel sensitivity)
clear rh2; rehash;
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\rh2.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, try, setappdata(0, 'MR_PACKER', []); rmpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\rad\packer'); catch, end, try, fclose('all'); catch, end, end
