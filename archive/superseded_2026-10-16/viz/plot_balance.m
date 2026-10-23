function fig = plot_balance(ggv, veh)
%PLOT_BALANCE Visualize the handling-balance diagnostics from build_ggv.m
%-- the direct, actionable output of the lateral-load-transfer feature.
%
%   plot_balance(ggv, veh)
%
% Top panel: front axle's share of total cornering grip CAPACITY (blue)
% vs. the share of lateral force the front MUST carry in steady cornering
% (black dashed): yaw-moment equilibrium fixes it at b/L =
% veh.weight_dist_front, independent of speed and aero (downforce adds
% grip, not lateral inertial force). Where the blue line sits BELOW
% the black one, the front has less capacity than it needs relative to
% the rear, so the FRONT saturates first: UNDERSTEER. Blue ABOVE black =
% the front has spare grip and the REAR saturates first: OVERSTEER.
% (Corrected 2026-09-24, solver code review finding L1 -- this comment
% and the indicator's sign were previously inverted.)
%
% Bottom panel: the single balance_indicator number (front weight share
% minus front grip share, see build_ggv.m) vs. speed, with the neutral
% (=0) line and understeer (+) / oversteer (-) zones shaded and labeled.
%
% This is the plot to re-generate every time veh.LLTD_front (or spring/
% ARB design, once modeled) changes -- see demo_LLTD_sweep.m for a worked
% example sweeping LLTD_front and watching this indicator move.

fig = figure('Color', 'w', 'Position', [100 100 800 650]);

subplot(2,1,1);
hold on; grid on;
plot(ggv.V*3.6, ggv.front_grip_share*100, 'b-', 'LineWidth', 2);
plot(ggv.V*3.6, ggv.front_weight_share*100, 'k--', 'LineWidth', 1.5);
xlabel('Speed [km/h]'); ylabel('Front axle share [%]');
legend({'Front share of cornering grip capacity', 'Front share required (b/L, yaw balance)'}, 'Location', 'best');
title(sprintf('Handling balance (LLTD_{front} = %.2f)', veh.LLTD_front), 'Interpreter', 'none');

subplot(2,1,2);
hold on; grid on;
yl = [-1 1] * max(0.05, 1.2*max(abs(ggv.balance_indicator))) * 100;
xl = [ggv.V(1), ggv.V(end)]*3.6;
patch([xl(1) xl(2) xl(2) xl(1)], [0 0 yl(2) yl(2)], [1 0.9 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.6);
patch([xl(1) xl(2) xl(2) xl(1)], [yl(1) yl(1) 0 0], [0.85 0.9 1], 'EdgeColor', 'none', 'FaceAlpha', 0.6);
plot(ggv.V*3.6, ggv.balance_indicator*100, 'r-', 'LineWidth', 2);
yline(0, 'k-', 'LineWidth', 1);
text(xl(1)+0.02*range(xl), yl(2)*0.85, 'UNDERSTEER tendency', 'FontWeight', 'bold', 'Color', [0.6 0.3 0]);
text(xl(1)+0.02*range(xl), yl(1)*0.85, 'OVERSTEER tendency', 'FontWeight', 'bold', 'Color', [0 0.2 0.6]);
xlim(xl); ylim(yl);
xlabel('Speed [km/h]'); ylabel('Balance indicator [%]');
title('Front weight share minus front grip share (+ = front saturates first)');

end
