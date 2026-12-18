% e019: copy the report and the tab pack files from the macro folder into runs\_dev\mhb and runs\_dev\cadpack\tabs_r6p3b, then stop this queue instance
S19 = struct(); S19.m = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros'; S19.t = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b'; S19.h = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb';
copyfile(fullfile(S19.m, 'tabs_r6p3b', 'MR003_r6p3b_tasks_r0.md'), fullfile(S19.h, 'MR003_r6p3b_tasks_r0.md'));
for f = {'tabs.md', 'tabs_r6p3b.py', 'MR003_frame_r6p3b_skeleton_forSTEP.csv'}, copyfile(fullfile(S19.m, 'tabs_r6p3b', f{1}), fullfile(S19.t, f{1})); end
for f = {'MR003_Tabs_r6p3b.step', 'MR003_Tabs_r6p3b_report.txt'}, copyfile(fullfile(S19.m, f{1}), fullfile(S19.t, f{1})); end
d = dir(S19.t); fprintf('%s\n', strjoin({d(~[d.isdir]).name}, ' ')); fprintf('report copied: %d\n', isfile(fullfile(S19.h, 'MR003_r6p3b_tasks_r0.md')));
mrqStop = true;
