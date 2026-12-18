% b015: BA1 = BA0 with 10 mm build margins at the two rule lines (floor LE behind the front-tyre LE, diffuser end)
rehash;
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin'); W_ = fullfile(BD, 'work');
r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
C25 = struct('n', 2, 'W', 0.33, 'H', 0.35, 'Fd', 0.032, 'rin', 0.6, 'rex', 0.45);
FBA1 = struct('x_le', -0.2515, 'x_d', 1.40, 'th1_deg', 4, 'th2_deg', 20, 'x_e', 2.0515, 'outerExtra_m', 0.26, 'nTunnels', 2);
dzBA1 = struct('trace', tr, 'cool', C25, 'floor', FBA1);
t0 = tic; [cBA1, recBA1] = bodyBuildCar(car0, info0, dzBA1); SBA1 = fsScoreCar(cBA1, ctx, 'qss');
fprintf('BA1: capped %.3f uncapped %.4f FSG %.4f | dU %+.3f | times %s | bars %s (%.0f s)\n', SBA1.pointsCapped.total, SBA1.pointsUncapped.total, SBA1.stretch.pointsCapped.total, ...
    SBA1.pointsUncapped.total - S0.pointsUncapped.total, mat2str(round(SBA1.times(:)', 3)), mat2str(round(SBA1.bars)), toc(t0));
fprintf('per event capped %s uncapped %s FSG capped %s FSG uncapped %s\n', mat2str(SBA1.pointsCapped.perEvent, 5), mat2str(SBA1.pointsUncapped.perEvent, 5), mat2str(SBA1.stretch.pointsCapped.perEvent, 5), mat2str(SBA1.stretch.pointsUncapped.perEvent, 5));
fprintf('static ClA %.4f CdA %.4f CoP %.4f; floor %.4f / %.4f @ %.4f zD %.4f area %.3f kSpan %.3f dxcp %.3f; mass %.2f\n', recBA1.static, recBA1.floorClA, recBA1.floorCdA, recBA1.floorXcp, recBA1.floorZd, recBA1.floorArea, recBA1.shape.kSpan, recBA1.shape.dxcp, recBA1.mass);
disp(recBA1.rules.rows);
fl = recBA1.floor; [Lg, ~, Xg] = aeroFloor(fl, [30 40 35 35 25 45], [45 45 40 50 35 55]); fprintf('floor RH: %s xcp %s\n', mat2str(round(Lg, 3)), mat2str(round(Xg, 3)));
[~, ~, ~, ~, zi] = aeroFloor(fl, 35, 45); for k = 1:numel(zi.zones{1}), z = zi.zones{1}(k); fprintf('  zone %s ClA %.3f CdA %.4f Cpt %.2f eta %.3f kred %.2f AR %.2f\n', z.name, z.ClA, z.CdA, z.Cpt, z.eta, z.kred, z.AR); end
m = cBA1.aero.maps.full;
T = table(repelem(m.hF_mm(:), numel(m.hR_mm)), repmat(m.hR_mm(:), numel(m.hF_mm), 1), reshape(m.ClA', [], 1), reshape(m.CdA', [], 1), reshape(m.CoP', [], 1), ...
    reshape(m.ClA_F', [], 1), reshape(m.ClA_R', [], 1), reshape(m.zDrag_m', [], 1), 'VariableNames', {'hF_mm', 'hR_mm', 'ClA', 'CdA', 'CoP', 'ClA_F', 'ClA_R', 'z_drag_m'});
writetable(T, fullfile(W_, 'aero_map_MR003_BA1_full_FW90_FMRM.csv'));
[HR_, HF_] = meshgrid(m.hR_mm, m.hF_mm); [Lf, Df, Xf, Zf] = aeroFloor(fl, HF_, HR_);
writetable(table(HF_(:), HR_(:), Lf(:), Df(:), Xf(:), Zf(:), 'VariableNames', {'hF_mm', 'hR_mm', 'ClA_floor_raw', 'CdA_floor', 'xcp_m', 'zDrag_m'}), fullfile(W_, 'floor_map_MR003_BA1.csv'));
P_BA1 = recBA1.P; save(fullfile(W_, 'b015_BA1.mat'), 'SBA1', 'recBA1', 'P_BA1', 'dzBA1', 'FBA1', 'C25');
% the parts for the tracked data file (no study helpers needed to rebuild the maps): rev B wing tables + floor + body
MR003_body_aero_r0 = struct('P', P_BA1, 'floorDesign', FBA1, 'cooling', C25, 'coolingDesign', recBA1.cool, 'body', recBA1.body, ...
    'massRows', struct('Radiator_cooling_kg', recBA1.cool.mRow_kg, 'Undertray_sidepods_bodywork_kg', 12 + 2.0 * (recBA1.floorArea - 2.3230 * 2 * 0.4755)), ...
    'hFW0_mm', 90, 'note', 'MR003 body / cooling / undertray r0 (21 Nov 2026): maps = aeroMapParts(m0, P, config, 90, label) on the rev B grid (FW90 FM RM)');
save(fullfile(W_, 'MR003_body_aero_r0.mat'), 'MR003_body_aero_r0');
