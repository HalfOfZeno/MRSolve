function H = vizBalance(ax, ggv, veh)
%VIZBALANCE Handling balance vs speed: balance indicator (+ = front axle
% saturates first = limit understeer) with shaded understeer/oversteer
% regions and the front grip-share vs required-share lines.
c = vizColors();
cla(ax); hold(ax, 'on');
v = ggv.V*3.6; b = ggv.balance_indicator*100;
yl = [-1 1] * max(5, 1.2*max(abs(b)));
yregion(ax, 0, yl(2), 'FaceColor', c.rear, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
yregion(ax, yl(1), 0, 'FaceColor', c.front, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
H.line = plot(ax, v, b, '-', 'Color', c.warn, 'LineWidth', 2, 'DisplayName', 'balance indicator');
yline(ax, 0, '-', 'Color', c.neutral);
text(ax, v(1) + 0.02*range(v), yl(2)*0.85, 'UNDERSTEER (front saturates first)', 'FontSize', 8, 'Color', c.rear, 'FontWeight', 'bold');
text(ax, v(1) + 0.02*range(v), yl(1)*0.85, 'OVERSTEER (rear saturates first)', 'FontSize', 8, 'Color', c.front, 'FontWeight', 'bold');
ylim(ax, yl); xlim(ax, [v(1) v(end)]);
xlabel(ax, 'speed [km/h]'); ylabel(ax, 'front weight share - front grip share [%]'); grid(ax, 'on'); box(ax, 'on');
title(ax, sprintf('Balance  (LLTD_{front} %.2f, total front transfer share %.2f)', veh.LLTD_front, ggv.LLTD_total_front), 'FontWeight', 'normal');
end
