% d1h65.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - car (d1) per the lead: "FW 80" = TRUE static -> d1 = (d) + RH1 (front springs x1.5, front +10,
% 4-corner packers 25 mm clearance-only) + FW h 65 (map-reference low point; true static 80.4 on the raised car). The rh3 h-80 car is kept as mass_r6p3e_r3_d1_h80.mat.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
if ~isfile(fullfile(RD, 'mass_r6p3e_r3_d1_h80.mat')), copyfile(fullfile(RD, 'mass_r6p3e_r3_d1.mat'), fullfile(RD, 'mass_r6p3e_r3_d1_h80.mat')); end
Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); c = Ld.cM; P3 = Ld.P3; c.setup.springRateFront_Npmm = c.setup.springRateFront_Npmm * 1.5;
c.aero.maps.full = aeroMapParts(info0.m0f, P3, 'full', 65, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P3, 'wings', 65, 'BA0');
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - 10; c.aero.maps.(mf{i}) = m; end, end
cM = c; SM = fsScoreCar(cM, ctx, 'qss'); save(fullfile(RD, 'mass_r6p3e_r3_d1.mat'), 'cM', 'SM', 'P3');
fprintf('car (d1) = (d) + RH1 + FW h 65 (true 80.4) saved: capped %.3f uncapped %.4f FSG %.4f | times %s\n', SM.pointsCapped.total, SM.pointsUncapped.total, SM.stretch.pointsCapped.total, mat2str(round(SM.times(:)', 3)));
