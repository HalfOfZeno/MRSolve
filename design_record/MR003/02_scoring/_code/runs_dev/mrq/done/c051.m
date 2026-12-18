CP = fullfile(R0, 'runs', '_dev', 'cadpack'); PD = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package';
sub = {'1_frame', '2_tabs', '3_engine_diff', '4_actuation', '5_intake_exhaust_aero'}; for k = 1:numel(sub), if ~isfolder(fullfile(PD, sub{k})), mkdir(fullfile(PD, sub{k})); end, end
cp = {fullfile(CP, 'engine_diff', 'engine_diff_mounts.md'), '3_engine_diff'; fullfile(CP, 'engine_diff', 'engine_diff_points.csv'), '3_engine_diff'; fullfile(CP, 'engine_diff', 'carrier_plate_left.png'), '3_engine_diff';
      fullfile(CP, 'engine_diff', 'carrier_plate_right.png'), '3_engine_diff'; fullfile(CP, 'engine_diff', 'front_tab_left.png'), '3_engine_diff'; fullfile(CP, 'engine_diff', 'front_tab_right.png'), '3_engine_diff';
      fullfile(CP, 'ie_aero', 'ie_aero_reference.md'), '5_intake_exhaust_aero'; fullfile(CP, 'ie_aero', 'MR003_aero_reference_r6p1.csv'), '5_intake_exhaust_aero'; fullfile(CP, 'ie_aero', 'MR003_ie_capsules_revG.csv'), '5_intake_exhaust_aero';
      fullfile(CP, 'ie_aero', 'MR003_diffuser_r2_rear.png'), '5_intake_exhaust_aero'; fullfile(CP, 'ie_aero', 'MR003_diffuser_r2_side.png'), '5_intake_exhaust_aero'; fullfile(CP, 'ie_aero', 'MR003_ie_revG_side.png'), '5_intake_exhaust_aero';
      fullfile(CP, 'ie_aero', 'MR003_ie_revG_top.png'), '5_intake_exhaust_aero'; fullfile(CP, 'actuation', 'actuation_F04G_R05B.md'), '4_actuation'; fullfile(CP, 'actuation', 'actuation_points_F04G_R05B.csv'), '4_actuation';
      fullfile(CP, 'score_MR003A_r6p2_both.txt'), '1_frame'; fullfile(CP, 'frame', 'MR003_frame_r6p2_members.csv'), '1_frame'};
for k = 1:size(cp, 1), [ok, msg] = copyfile(cp{k, 1}, fullfile(PD, cp{k, 2})); d = dir(cp{k, 1}); fprintf('%d %8d  %s -> %s %s\n', ok, d.bytes, d.name, cp{k, 2}, msg); end
