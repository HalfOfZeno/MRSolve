% e070: queue item 8 - per-case chassis pickup load table of r6.3e FINAL (tabPickupLoads, runs/_dev/cadpack/tabs_r6p2; r6p3e_final car = F05C + R05B with the rear pivot pair +24.5 mm, TRI 144.75; true-mass RB cases)
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0_); addpath(fullfile(R0_, 'runs', '_dev', 'cadpack', 'tabs_r6p2'), '-begin'); rehash;
E8 = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e');
T8 = tabPickupLoads(E8.car, E8.cases); f8 = 1.5 * strcmp(T8.kind, 'ggv') + 1.15 * strcmp(T8.kind, 'design');
T8.factor = f8; T8.Fx_design = T8.Fx .* f8; T8.Fy_design = T8.Fy .* f8; T8.Fz_design = T8.Fz .* f8; T8.F_design = T8.F_N .* f8;
o8 = fullfile(R0_, 'runs', '_dev', 'mhb', 'final', 'r6p3e_pickup_loads_by_case.csv'); writetable(T8, o8);
copyfile(o8, fullfile('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\r6p3e_transfer', 'r6p3e_pickup_loads_by_case.csv'), 'f');
u8 = unique(T8.pickup, 'stable'); fprintf('%d rows, %d cases, %d pickups\n', height(T8), numel(unique(T8.case)), numel(u8));
for k = 1:numel(u8), r = strcmp(T8.pickup, u8{k}); [m, i] = max(T8.F_design(r)); cs = T8.case(r); fprintf('  %-8s max design %6.0f N (%s)\n', u8{k}, m, cs{i}); end
