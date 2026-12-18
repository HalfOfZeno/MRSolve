% e054: copy the issued r6.3d skeleton and the F05C rocker-ear STEPs to C:\MR003_CAD\, then stop this queue instance
s = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros'; d = 'C:\MR003_CAD';
for f = {'MR003_frame_r6p3d_skeleton.csv', 'MR003_F05C_rocker_ears_r6p3d_rh.step', 'MR003_F05C_rocker_ears_r6p3d.step'}, copyfile(fullfile(s, f{1}), fullfile(d, f{1})); fprintf('copied %s\n', fullfile(d, f{1})); end
mrqStop = true;
