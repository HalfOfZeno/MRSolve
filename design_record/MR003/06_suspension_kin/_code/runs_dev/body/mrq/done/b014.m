% b014: the chosen design BA0 (floor A3 + 2 tunnels, cooling C25): score, sensitivities, records for the spec
rehash;
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin'); W_ = fullfile(BD, 'work');
r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
C25 = struct('n', 2, 'W', 0.33, 'H', 0.35, 'Fd', 0.032, 'rin', 0.6, 'rex', 0.45);
FBA = struct('x_d', 1.40, 'th1_deg', 4, 'th2_deg', 20, 'outerExtra_m', 0.26, 'nTunnels', 2);
dzBA = struct('trace', tr, 'cool', C25, 'floor', FBA);
t0 = tic; [cBA, recBA] = bodyBuildCar(car0, info0, dzBA); SBA = fsScoreCar(cBA, ctx, 'qss');
fprintf('BA0: capped %.3f uncapped %.4f FSG %.4f | dU %+.3f | times %s | bars %s (%.0f s)\n', SBA.pointsCapped.total, SBA.pointsUncapped.total, SBA.stretch.pointsCapped.total, ...
    SBA.pointsUncapped.total - S0.pointsUncapped.total, mat2str(round(SBA.times(:)', 3)), mat2str(round(SBA.bars)), toc(t0));
fprintf('per event capped %s uncapped %s FSG capped %s\n', mat2str(SBA.pointsCapped.perEvent, 5), mat2str(SBA.pointsUncapped.perEvent, 5), mat2str(SBA.stretch.pointsCapped.perEvent, 5));
fprintf('times raw: accel %.3f skid %.3f AX %s END %s\n', SBA.timesRaw.accel_s, SBA.timesRaw.skidpad_s, mat2str(SBA.timesRaw.autocross_s, 5), mat2str(SBA.timesRaw.endurance_s, 5));
fprintf('warnings: %s\n', strjoin(SBA.warnings, ' | '));
fprintf('static full map ClA %.4f CdA %.4f CoP %.4f (raw; cfdFactor %.2f on lift); mass %.2f kg\n', recBA.static, cBA.aero.cfdFactor, recBA.mass);
fprintf('floor at 35/45: ClA %.4f CdA %.4f xcp %.4f zD %.4f area %.3f kSpan %.3f dxcp %.3f\n', recBA.floorClA, recBA.floorCdA, recBA.floorXcp, recBA.floorZd, recBA.floorArea, recBA.shape.kSpan, recBA.shape.dxcp);
fl = recBA.floor; [Lg, Dg, Xg] = aeroFloor(fl, [30 40 35 35 25 45], [45 45 40 50 35 55]);
fprintf('floor ride height: hF 30/40 @hR45: %.3f / %.3f; hR 40/50 @hF35: %.3f / %.3f; heave -10 (25/35): %.3f; +10 (45/55): %.3f\n', Lg);
fprintf('  dClA/dhF %.4f /mm, dClA/dhR %.4f /mm; xcp %s\n', (Lg(2) - Lg(1)) / 10, (Lg(4) - Lg(3)) / 10, mat2str(round(Xg, 3)));
m = cBA.aero.maps.full; iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45);
fprintf('car map around static: CoP hF 30/40: %.4f / %.4f; hR 40/50: %.4f / %.4f\n', interp2(m.hR_mm, m.hF_mm, m.CoP, 45, 30), interp2(m.hR_mm, m.hF_mm, m.CoP, 45, 40), interp2(m.hR_mm, m.hF_mm, m.CoP, 40, 35), interp2(m.hR_mm, m.hF_mm, m.CoP, 50, 35));
disp(recBA.rules.rows); disp(recBA.body.rows(:, 1:4)); fprintf('body CdA %.4f z %.3f wheel share %.2f\n', recBA.body.CdA, recBA.body.z_m, recBA.body.wheelShare);
d = recBA.cool; fprintf('cooling: n %d face %.4f m2 Qavg %.2f kW CdA %.4f (q-avg %.4f) Vf@20 %.2f Vex@20 %.2f mdot@20 %.3f mRad %.2f mRow %.2f podFront %.4f\n', d.nRad, d.Aface_m2, d.Qavg_W / 1e3, d.CdA_m2, d.CdAavg_m2, d.Vf_ref, d.Vex_ref, d.mdot_ref, d.mRad_kg, d.mRow_kg, d.podFront_m2);
disp(d.table);
for e_ = 1:numel(L0.endurance), r_ = L0.endurance{e_}; dd = aeroCoolingDesign(d.cd, 2, r_.t, r_.V); fprintf('  END %d Qavg %.2f kW\n', e_, dd.Qavg_W / 1e3); end
dfan = d.cd; dfan.fan.dp0_Pa = 250; r0 = aeroCoolingDuct(0.5, dfan); fprintf('fan only (car at 0.5 m/s): Q %.2f kW per radiator, Vf %.2f\n', r0.Q / 1e3, r0.Vf);
T = table(repelem(m.hF_mm(:), numel(m.hR_mm)), repmat(m.hR_mm(:), numel(m.hF_mm), 1), reshape(m.ClA', [], 1), reshape(m.CdA', [], 1), reshape(m.CoP', [], 1), ...
    reshape(m.ClA_F', [], 1), reshape(m.ClA_R', [], 1), reshape(m.zDrag_m', [], 1), 'VariableNames', {'hF_mm', 'hR_mm', 'ClA', 'CdA', 'CoP', 'ClA_F', 'ClA_R', 'z_drag_m'});
writetable(T, fullfile(W_, 'aero_map_MR003_BA0_full_FW90_FMRM.csv'));
[HR_, HF_] = meshgrid(m.hR_mm, m.hF_mm); [Lf, Df, Xf, Zf] = aeroFloor(fl, HF_, HR_);
T2 = table(HF_(:), HR_(:), Lf(:), Df(:), Xf(:), Zf(:), 'VariableNames', {'hF_mm', 'hR_mm', 'ClA_floor_raw', 'CdA_floor', 'xcp_m', 'zDrag_m'}); writetable(T2, fullfile(W_, 'floor_map_MR003_BA0.csv'));
writetable(recBA.body.rows, fullfile(W_, 'body_drag_MR003_BA0.csv')); writetable(d.table, fullfile(W_, 'cooling_MR003_BA0.csv'));
P_BA0 = recBA.P; save(fullfile(W_, 'b014_BA0.mat'), 'SBA', 'recBA', 'P_BA0', 'dzBA', 'FBA', 'C25');
