% e040: aero mounts r0 FE job (author: aero-mounts agent; checked: writes only runs\_dev\amr\, reads the tracked structure\aeroMountLoads.m, edits no tracked file).
% Copied from the macro folder into runs\_dev\amr\ and run as a script file (it has a local function). One change for the queue: the node-load print is in try / catch.
A40 = struct(); A40.D = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\amr'; if ~isfolder(A40.D), mkdir(A40.D); end
copyfile('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\amr\MR003_aero_mounts_FE_job_r0.m', fullfile(A40.D, 'MR003_aero_mounts_FE_job_r0.m'));
try, run(fullfile(A40.D, 'MR003_aero_mounts_FE_job_r0.m')); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
