% v001 (r6.3 tab pack): new folder with copies of the r6.2 pack; facts needed for the re-oriented wishbone tabs
TD2 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p2'; TD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3';
if ~isfolder(TD), mkdir(TD); end; if ~isfolder(fullfile(TD, 'jobs')), mkdir(fullfile(TD, 'jobs')); end
for f = {'tabCheck.m', 'tabPickupLoads.m', 'tabCsvNodeName.m', 'bfeExportSkeletonTabs.m', 'tab_loads.mat', 'tab_geom.mat', 'pickup_loads_by_case.csv', 'MR003_frame_r6p2_skeleton.csv'}
    if ~isfile(fullfile(TD, f{1})), copyfile(fullfile(TD2, f{1}), fullfile(TD, f{1})); end
end
copyfile(fullfile(TD2, 'tabs.csv'), fullfile(TD, 'tabs_r6p2_reference.csv')); copyfile(fullfile(TD2, 'tab_design.mat'), fullfile(TD, 'tab_design_r6p2_reference.mat'));
a = fileread(fullfile(TD2, 'tabCheck.m')); b = fileread(fullfile(TD, 'tabCheck.m')); fprintf('tabCheck copy identical: %d\n', isequal(a, b));
addpath('runs\_dev\frame', '-begin'); addpath('runs\_dev\frame2', '-begin'); addpath(TD, '-begin'); rehash; fprintf('which tabCheck: %s\n', which('tabCheck'));
u_S = load('runs\_dev\cadpack\frame\r6p2_export_inputs.mat'); r62 = u_S.r62; Me = u_S.Me; carN = u_S.carN;
FR = bfeBuild(Me); [hpF, hpR] = carHardpoints(carN);
disp(fieldnames(hpF.lower)'); disp(hpF.lower);
fprintf('%d elements, %d nodes\n', size(FR.E, 1), size(FR.X, 1)); fprintf('%s | ', FR.lab{:}); fprintf('\n');
L = readlines(fullfile(TD, 'MR003_frame_r6p2_skeleton.csv')); disp(L(contains(L, "BJO") & startsWith(L, "POINT"))); disp(L(startsWith(L, "LINK") & contains(L, "_L")));
