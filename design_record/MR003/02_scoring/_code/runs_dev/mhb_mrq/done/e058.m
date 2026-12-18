% e058: transfer copies of the e057 r6.3e CSVs to the connected OneDrive view folder (for the cloud skeleton writer); no computation
s8 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\final'; d8 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\r6p3e_transfer'; if ~isfolder(d8), mkdir(d8); end
for f8 = {'r6p3e_fe_members.csv', 'r6p3e_hot_ends.csv', 'r6p3e_engine_end_forces.csv'}, [ok8, m8] = copyfile(fullfile(s8, f8{1}), fullfile(d8, f8{1}), 'f'); fprintf('copy %s: %d %s\n', f8{1}, ok8, m8); end
