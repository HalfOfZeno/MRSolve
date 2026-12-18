% e016 (task 1): copy the r6.3b tab pack files to the laptop macro folder (subfolder tabs_r6p3b) for the STEP build and for SOLIDWORKS
S16 = struct(); S16.s = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b'; S16.d = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3b'; if ~isfolder(S16.d), mkdir(S16.d); end
for f = {'tabs.csv', 'tabs_plates.csv', 'step_input_tabs.csv', 'skeleton_TAB_rows_r6p3b.csv'}, copyfile(fullfile(S16.s, f{1}), fullfile(S16.d, f{1})); fprintf('%s copied\n', f{1}); end
