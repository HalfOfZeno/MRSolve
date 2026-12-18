% e050: copy the F05C front actuation STEPs to C:\MR003_CAD\ and stop this queue instance
s = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros'; d = 'C:\MR003_CAD';
for f = {'MR003_actuation_front_F05C_rh.step', 'MR003_actuation_front_F05C.step'}, copyfile(fullfile(s, f{1}), fullfile(d, f{1})); fprintf('copied %s\n', fullfile(d, f{1})); end
mrqStop = true;
