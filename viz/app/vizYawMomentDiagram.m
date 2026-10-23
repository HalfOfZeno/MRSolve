function H = vizYawMomentDiagram(ax, mmd)
%VIZYAWMOMENTDIAGRAM Milliken Moment (yaw moment vs lateral acceleration)
% diagram from yawMomentDiagram.m: constant-steer lines (blue), constant-
% sideslip lines (orange), the trimmed (N = 0) locus and the limit.
c = vizColors();
cla(ax); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
CN = mmd.CN; ay = mmd.ay_g;
for iD = 1:numel(mmd.delta_deg)
    plot(ax, ay(:, iD), CN(:, iD), '-', 'Color', [c.front 0.55], 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
for iB = 1:numel(mmd.beta_deg)
    plot(ax, ay(iB, :), CN(iB, :), '-', 'Color', [c.rear 0.55], 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
plot(ax, NaN, NaN, '-', 'Color', c.front, 'DisplayName', 'constant steer \delta');
plot(ax, NaN, NaN, '-', 'Color', c.rear, 'DisplayName', 'constant sideslip \beta');
ok = isfinite(mmd.trim.ay_g);
plot(ax, mmd.trim.ay_g(ok), zeros(1, nnz(ok)), 'o', 'MarkerFaceColor', c.ok, 'MarkerEdgeColor', 'k', 'MarkerSize', 6, 'DisplayName', 'trimmed (N = 0)');
yline(ax, 0, '-', 'Color', c.neutral, 'HandleVisibility', 'off');
xline(ax, mmd.ayMaxTrim_g, '--', 'Color', c.ok, 'Label', sprintf('trimmed limit %.2f g', mmd.ayMaxTrim_g), 'HandleVisibility', 'off');
xline(ax, -mmd.ayMaxTrim_g, '--', 'Color', c.ok, 'HandleVisibility', 'off');
% annotate a few delta / beta values at the line ends
for iD = 1:4:numel(mmd.delta_deg)
    text(ax, ay(end, iD), CN(end, iD), sprintf(' \\delta=%.1f', mmd.delta_deg(iD)), 'FontSize', 7, 'Color', c.front);
end
for iB = 1:4:numel(mmd.beta_deg)
    text(ax, ay(iB, end), CN(iB, end), sprintf(' \\beta=%.1f', mmd.beta_deg(iB)), 'FontSize', 7, 'Color', c.rear);
end
xlabel(ax, 'lateral acceleration [g]'); ylabel(ax, 'yaw moment coefficient C_N = N / (m g L)');
ug = mmd.understeerGradient_degPerG;
if isfinite(ug), ugs = sprintf('understeer gradient %+.2f deg/g; ', ug); else, ugs = ''; end
title(ax, sprintf('Yaw-moment diagram at %.0f km/h   (%sdN/d\\beta at limit %+.0f N m/deg)', mmd.V*3.6, ugs, mmd.stabilityIndexAtLimit), 'FontWeight', 'normal');
legend(ax, 'Location', 'northwest');
H = struct('ax', ax);
end
