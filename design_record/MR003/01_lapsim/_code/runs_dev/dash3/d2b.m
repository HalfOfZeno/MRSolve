% d2b.m (22 Nov 2026, SHADOW runs/_dev/dash3) - car (d2b) = car (d2) with the ISSUED actuation and steering points: front F05C (skeleton r6.3e
% POINT rows, rocker axis = TAB FBCP) + variant144 tie rods (lead: issue now, 22 Nov), rear RR5 (rearact5/issue hardpoints, e128). The scored
% (d1) / (d2) cars still carry F04G + R05B (cadpack/actuation/hp_F04G_R05B.mat values). Only geometry.hpFront / hpRear change.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(R0, 'runs', '_dev', 'body', 'work', 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin'); rehash;
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); c2 = L2.cM; S2 = L2.SM; K = load(fullfile(DD, 'd2data.mat'), 'hpF', 'hpR');
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
cM = c2; cM.geometry.hpFront = K.hpF; cM.geometry.hpRear = K.hpR;
d0 = carDerive(c2); d1 = carDerive(cM); g = @(d, f) d.derived.(f);
for f = {'wheelRateFront_Npmm', 'wheelRateRear_Npmm'}, try, fprintf('%s: (d2) %.2f -> (d2b) %.2f\n', f{1}, g(d0, f{1}), g(d1, f{1})); catch, end, end
t0 = tic; SM = fsScoreCar(cM, ctx, 'qss');
fprintf('(d2) %s | (d2b) %s | delta %s (capped / uncapped / FSG) | times d2b %s (%.0f s)\n', mat2str(round(pts(S2), 3)), mat2str(round(pts(SM), 3)), mat2str(round(pts(SM) - pts(S2), 3)), mat2str(round(SM.times(:)', 3)), toc(t0));
note = sprintf('car (d2b) = (d2) with issued F05C + variant144 front and RR5 rear hardpoints, %s', char(datetime('now'))); P4 = L2.P4;
save(fullfile(RD, 'mass_r6p3e_r3_d2b.mat'), 'cM', 'SM', 'P4', 'note'); disp('d2b DONE');
