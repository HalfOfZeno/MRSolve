% e055: three tab fixes on r6.3d (shadow script mhbTabFix63d.m: ear re-check at +-31 with FE AND skeleton levers, FDCP cross-check of the cloud port, FLRAI 2.0), then copy the cloud tab pack to C:\MR003_CAD\; stops the queue at the end
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabFix63d.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
src5 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3d_fix';
for f5 = {'MR003_tabs_r6p3d_fix.step', 'MR003_tabs_r6p3d_fix_rh.step', 'MR003_tabs_r6p3d_fix.csv'}, [ok5, msg5] = copyfile(fullfile(src5, f5{1}), fullfile('C:\MR003_CAD', f5{1}), 'f'); fprintf('copy %s: %d %s\n', f5{1}, ok5, msg5); end
mrqStop = true;
