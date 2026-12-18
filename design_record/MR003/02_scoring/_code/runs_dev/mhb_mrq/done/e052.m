% e052: copy the F05C rocker bracket STEPs and the tab-change CSV to C:\MR003_CAD\, then stop this queue instance
s = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros'; d = 'C:\MR003_CAD';
for f = {'MR003_F05C_rocker_bracket_rh.step', 'MR003_F05C_rocker_bracket.step', fullfile('tabs_r6p3b', 'MR003_F05C_tab_changes.csv')}, [~, nm, ex] = fileparts(f{1}); copyfile(fullfile(s, f{1}), fullfile(d, [nm ex])); fprintf('copied %s\n', fullfile(d, [nm ex])); end
mrqStop = true;
