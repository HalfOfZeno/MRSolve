% floor_study.m (22 Nov 2026, SHADOW runs/_dev/dash3/perf) - QSS low-speed rpm floor study for car (d2), lead / coordinator request.
% MODEL FACT: powertrain/driveline/wheel_force_at_speed.m (launch branch) holds the engine at ep.launch_rpm by clutch slip whenever
% 1st gear's natural rpm is below it - not only at the standing start. build_vehicle.m (launch_rpm_auto = true) sets launch_rpm to the
% restricted-torque peak (11,101 rpm on (d2)), so every corner below 47.5 km/h (13/52) is driven at peak torque.
% REALISTIC variant B: launch_rpm_auto = false, launch_rpm = min_usable_rpm + 1 (4001): clutch engaged except below ~17 km/h, the engine
% runs at its natural 1st-gear rpm. The ACCELERATION event keeps model A (a real standing start is a clutch-slip launch at peak torque).
% Nothing tracked is edited; only fields of the scored car struct change.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); W_ = fullfile(R0, 'runs', '_dev', 'body', 'work'); PD = fullfile(R0, 'runs', '_dev', 'dash3', 'perf');
FD = fullfile(R0, 'runs', '_dev', 'dash3', 'deck_figs'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin'); rehash;
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); c0 = L2.cM; S0 = L2.SM;
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
dl = c0.powertrain.driveline; Rw = c0.geometry.wheelRadius_m; e0 = c0.powertrain.engine;
pc = @(S) S.pointsCapped.perEvent(:)'; pu = @(S) S.pointsUncapped.perEvent(:)'; ps = @(S) S.stretch.pointsCapped.perEvent(:)';
LRPM = 11101;  % launch rpm of (d2) as built (restricted-torque peak; d2 traces) [C]
rear = [48 50 52 54 56 58 60]; R = table();
for zr = rear
    c = c0; c.powertrain.driveline.rearSprocketTeeth = zr; c.powertrain.driveline.final_drive = zr / dl.frontSprocketTeeth;
    t0 = tic;
    if zr == dl.rearSprocketTeeth, SA = S0; else, SA = fsScoreCar(c, ctx, 'qss'); end
    SB = fsScoreCar(realCar(c, e0.min_usable_rpm + 1), ctx, 'qss');
    a = pc(SA); b = pc(SB); cap = [a(1) b(2:4)]; a = pu(SA); b = pu(SB); unc = [a(1) b(2:4)]; a = ps(SA); b = ps(SB); fsg = [a(1) b(2:4)];
    G1 = dl.primary_reduction * dl.gear_ratios(1) * zr / dl.frontSprocketTeeth; vSync = LRPM * 2 * pi / 60 * Rw / G1;
    R = [R; table(zr, zr / dl.frontSprocketTeeth, vSync * 3.6, sum(pc(SA)), sum(pu(SA)), sum(ps(SA)), sum(cap), sum(unc), sum(fsg), ...
        SA.times(1), SB.times(2), SB.times(3), SB.times(4), SA.times(3), SA.times(4), ...
        'VariableNames', {'rear_T', 'final', 'vSync_kph', 'A_capped', 'A_uncapped', 'A_FSG', 'B_capped', 'B_uncapped', 'B_FSG', ...
        't_accel', 'tB_skid', 'tB_AX', 'tB_EN', 'tA_AX', 'tA_EN'})]; %#ok<AGROW>
    fprintf('13/%d (%.3f) vSync %.1f km/h | A (slip floor) %s | B (clutch engaged) %s | AX %.3f -> %.3f s, EN lap %.3f -> %.3f s (%.0f s)\n', zr, zr / 13, vSync * 3.6, ...
        mat2str(round([sum(pc(SA)) sum(pu(SA)) sum(ps(SA))], 3)), mat2str(round([sum(cap) sum(unc) sum(fsg)], 3)), SA.times(3), SB.times(3), SA.times(4), SB.times(4), toc(t0));
end
writetable(R, fullfile(PD, 'floor_gear_sweep.csv')); copyfile(fullfile(PD, 'floor_gear_sweep.csv'), fullfile(FD, 'F10_floor_gear_sweep.csv'));
% sensitivity at the base ratio: partial in-corner slip rpm (driver feathering the clutch)
SL = table();
for lr = [6000 8000]  % 4001 = model B at 13/52 above
    S = fsScoreCar(realCar(c0, lr), ctx, 'qss');
    a = pc(S0); b = pc(S); x1 = sum([a(1) b(2:4)]); a = pu(S0); b = pu(S); x2 = sum([a(1) b(2:4)]); a = ps(S0); b = ps(S); x3 = sum([a(1) b(2:4)]);
    SL = [SL; table(lr, x1, x2, x3, S.times(3), S.times(4), 'VariableNames', {'slip_rpm', 'capped', 'uncapped', 'FSG', 't_AX', 't_EN'})]; %#ok<AGROW>
    fprintf('13/52 in-corner slip rpm %d: %s | AX %.3f EN %.3f\n', lr, mat2str(round(SL{end, 2:4}, 3)), S.times(3), S.times(4));
end
writetable(SL, fullfile(PD, 'floor_slip_rpm.csv')); copyfile(fullfile(PD, 'floor_slip_rpm.csv'), fullfile(FD, 'F10_floor_slip_rpm.csv'));
% figure
f = figure('Visible', 'off', 'Color', 'w', 'Units', 'inches', 'Position', [0 0 10.667 6]); tiledlayout(1, 2, 'TileSpacing', 'compact');
nexttile; plot(R.final, R.A_uncapped, '-o', 'LineWidth', 1.8); hold on; plot(R.final, R.B_uncapped, '-s', 'LineWidth', 1.8); xline(4.0, ':k', '13/52');
xlabel('Final drive (13 T front)'); ylabel('Uncapped points'); legend('A: slip held at 11,100 rpm below sync', 'B: clutch engaged (realistic)', 'Location', 'best'); title('Final drive with and without the low-speed rpm floor'); grid on;
nexttile; yyaxis left; plot(R.final, R.tA_AX, '-o', R.final, R.tB_AX, '-s', 'LineWidth', 1.6); ylabel('Autocross time (s)'); yyaxis right; plot(R.final, R.vSync_kph, '--', 'LineWidth', 1.4); ylabel('1st-gear sync speed at 11,100 rpm (km/h)');
xlabel('Final drive (13 T front)'); legend('AX, model A', 'AX, model B', 'sync speed', 'Location', 'best'); title('Autocross time and sync speed'); grid on;
sgtitle('MR003 (d2): QSS low-speed rpm floor (wheel\_force\_at\_speed launch branch) vs gearing', 'FontSize', 15, 'FontWeight', 'bold');
exportgraphics(f, fullfile(FD, 'F10_floor_gearing.png'), 'Resolution', 150, 'BackgroundColor', 'white'); close(f);
save(fullfile(PD, 'floor_study.mat'), 'R', 'SL'); disp('floor_study DONE');
function c = realCar(c, lr)
c.powertrain.engine.launch_rpm_auto = false; c.powertrain.engine.launch_rpm = lr;
end
