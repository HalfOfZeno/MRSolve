function h = vizAeroSide(ax, V, hFW_mm)
%VIZAEROSIDE Side sketch of the wing envelopes on the frame skeleton with the coded FS 2027 T 8.2 limits (18 Nov 2026,
% SHADOW; merge to viz/app).
%
%   h = vizAeroSide(ax, V)            V = viewAeroPackage payload; front wing at its lowest setting
%   h = vizAeroSide(ax, V, hFW_mm)    front-wing ground clearance setting, mm
% Each wing is drawn only by the edges the sources give: its X extent at its lowest point (front blue, rear orange). The
% top edge and the aerofoil shapes are not in the sources read, so they are not drawn. The limits are the ones
% aero/designAero.m codes. Seen from the car's left: X rearward to the right. Draws only.
S = V.side;
if nargin < 3 || isempty(hFW_mm), hFW_mm = min(S.fwSettings); end
cF = [0.20 0.45 0.75]; cR = [0.85 0.45 0.15]; cG = [0.40 0.42 0.46];
cla(ax, 'reset'); hold(ax, 'on');
plot(ax, S.X, S.Z, '-', 'Color', cG, 'LineWidth', 1, 'DisplayName', 'frame tube centre-lines');
a = linspace(0, 2 * pi, 73);
for xc = [0 S.wheelbase], plot(ax, xc + S.tyreR * cos(a), S.tyreZ + S.tyreR * sin(a), '-', 'Color', [0.65 0.65 0.67], 'HandleVisibility', 'off'); end
yline(ax, 0, '-', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
tk = 45;
h.fw = plot(ax, [S.fw.x(1) S.fw.x(1) S.fw.x(2) S.fw.x(2)], hFW_mm + [tk 0 0 tk], '-', 'Color', cF, 'LineWidth', 2.5, ...
    'DisplayName', sprintf('front wing: %d elements, chord %g mm, lowest point at the %g mm setting', S.fw.elements, S.fw.chord, hFW_mm));
h.rw = plot(ax, [S.rw.x(1) S.rw.x(1) S.rw.x(2) S.rw.x(2)], S.rw.zLow + [tk 0 0 tk], '-', 'Color', cR, 'LineWidth', 2.5, ...
    'DisplayName', sprintf('rear wing: %d elements, chord %g mm along the inclined chord line, lowest point Z %g', S.rw.elements, S.rw.chord, S.rw.zLow));
text(ax, mean(S.fw.x), hFW_mm - 45, sprintf('X %g to %g', S.fw.x), 'Color', 'k', 'FontSize', 8, 'HorizontalAlignment', 'center');
text(ax, mean(S.rw.x), S.rw.zLow + 75, sprintf('X %g to %g (design line %g)', S.rw.x, S.rw.designX), 'Color', 'k', 'FontSize', 8, 'HorizontalAlignment', 'center');
M = [S.mounts.FW; S.mounts.RW];
h.mounts = plot(ax, M(:, 1), M(:, 3), 's', 'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k', 'MarkerSize', 5, ...
    'DisplayName', ['wing mount nodes ' strjoin(S.mounts.names, ', ')]);
r = S.rule;
h.rule = plot(ax, [r.xFront r.xFront NaN r.xRear r.xRear NaN S.wheelbase - S.tyreR, r.xRear NaN r.xFront, -S.tyreR], ...
    [0 r.frontMaxZ NaN 0 r.rearMaxZ NaN r.rearMaxZ r.rearMaxZ NaN r.frontMaxZ r.frontMaxZ], 'k--', 'LineWidth', 1.1, ...
    'DisplayName', ['FS 2027 T 8.2 limits as coded in ' r.source]);
text(ax, r.xFront + 10, r.frontMaxZ + 35, sprintf('T 8.2.3: X %.0f; T 8.2.1 a: %g mm', r.xFront, r.frontMaxZ), 'FontSize', 8);
text(ax, r.xRear - 10, r.rearMaxZ + 35, sprintf('T 8.2.1 b: %g mm; T 8.2.3: X %.0f', r.rearMaxZ, r.xRear), 'FontSize', 8, 'HorizontalAlignment', 'right');
xlim(ax, [r.xFront - 120, r.xRear + 120]); ylim(ax, [-40 1450]); daspect(ax, [1 1 1]);
xlabel(ax, 'X (mm, rearward from the front axle)'); ylabel(ax, 'Z (mm, up from the ground)');
title(ax, 'Side sketch from the left: wing extents at their lowest points (top edges not in the sources)', 'FontWeight', 'normal');
legend(ax, 'Location', 'southoutside', 'Interpreter', 'none', 'FontSize', 8); grid(ax, 'on'); box(ax, 'on'); hold(ax, 'off');
end
