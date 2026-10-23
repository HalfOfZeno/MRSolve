%DEMO_LLTD_SWEEP Demonstrates the new lateral-load-transfer feature by
%sweeping veh.LLTD_front (the front/rear roll-stiffness-distribution
%stand-in) and showing its effect on Skidpad lap time and the handling-
%balance indicator. THIS is the design question the feature exists to
%answer: "if I stiffen the front anti-roll bar (raising LLTD_front),
%what happens to lap time and to understeer/oversteer?"
%
% Run `setup_paths` first.

clear; clc; close all;

LLTD_values = 0.30:0.05:0.70;
n = numel(LLTD_values);
lap_times = zeros(1, n);
balance_at_skidpad_speed = zeros(1, n);

tracks = tracks_fsae();
skidpad = tracks.skidpad;

fprintf('%-12s %-14s %-20s\n', 'LLTD_front', 'Skidpad t [s]', 'Balance @ skidpad V');
for i = 1:n
    veh = build_vehicle('LLTD_front', LLTD_values(i));
    ggv = build_ggv(veh, 0:0.25:45);   % full envelope incl. (V, ay) surface
    res = lap_sim(skidpad, veh, ggv, 3);
    lap_times(i) = res.lap_time;

    V_skid = mean(res.V);
    bal = interp1(ggv.V, ggv.balance_indicator, V_skid, 'linear', 'extrap');
    balance_at_skidpad_speed(i) = bal;

    fprintf('%-12.2f %-14.3f %-+20.2f%%\n', LLTD_values(i), lap_times(i), bal*100);
end

fig = figure('Color', 'w', 'Position', [100 100 900 400]);
subplot(1,2,1);
plot(LLTD_values, lap_times, 'o-', 'LineWidth', 1.5, 'MarkerFaceColor', 'b');
xlabel('LLTD_{front}', 'Interpreter', 'none'); ylabel('Skidpad lap time [s]');
grid on; title('Lap time vs. front lateral load transfer');

subplot(1,2,2);
hold on; grid on;
plot(LLTD_values, balance_at_skidpad_speed*100, 'ro-', 'LineWidth', 1.5, 'MarkerFaceColor', 'r');
yline(0, 'k--');
xlabel('LLTD_{front}', 'Interpreter', 'none'); ylabel('Balance indicator [%]');
title('Understeer(+) / Oversteer(-) vs. LLTD_{front}');

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
exportgraphics(fig, fullfile(outdir, 'demo_LLTD_sweep.png'), 'Resolution', 150);
fprintf('\nSaved plot to results/demo_LLTD_sweep.png\n');

[~, i_min] = min(lap_times);
fprintf('\nFastest Skidpad time in this sweep: LLTD_front = %.2f -> %.3f s\n', ...
    LLTD_values(i_min), lap_times(i_min));
fprintf('(Skidpad is symmetric left/right, so the fastest setting here is\n');
fprintf(' whichever LLTD_front keeps BOTH axles working close to their own\n');
fprintf(' capacity -- neither one hitting its limit long before the other.)\n');
