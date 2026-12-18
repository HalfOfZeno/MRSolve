% e048: copy the issued r6.3c skeleton to C:\MR003_CAD\ (lead's target) and stop this queue instance
s = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\MR003_frame_r6p3c_skeleton.csv'; d = 'C:\MR003_CAD';
if isfolder(d), copyfile(s, fullfile(d, 'MR003_frame_r6p3c_skeleton.csv')); fprintf('copied to %s\n', fullfile(d, 'MR003_frame_r6p3c_skeleton.csv')); else, fprintf('C:\\MR003_CAD does not exist: not created, not copied\n'); end
mrqStop = true;
