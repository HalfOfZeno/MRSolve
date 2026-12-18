% e015 (task 1): slim copy of tabs_r6p3b\tabs.csv for the STEP generator (geometry columns only); e014 stopped on a string cut
S15 = struct(); S15.D = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b'; T = readtable(fullfile(S15.D, 'tabs.csv'), 'TextType', 'string', 'Delimiter', ',');
c = {'pickup', 'side', 'kind', 'host_tube', 'host_OD_mm', 'surface_to_bolt_mm', 'hole_mm', 'tab_t_mm', 'width_mm', 'foot_len_mm', 'x', 'y', 'z', 'ax', 'ay', 'az'}; T = T(:, c);
writetable(T, fullfile(S15.D, 'step_input_tabs.csv')); fprintf('%d rows\n', height(T));
