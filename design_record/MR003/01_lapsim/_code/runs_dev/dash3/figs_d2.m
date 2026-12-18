% figs_d2.m (22 Nov 2026, SHADOW runs/_dev/dash3) - deck figures for car (d2); every figure has its CSV in deck_figs\ (written here or by d2data / sens_d2).
% Off-screen standard figures + exportgraphics (no uifigure, no exportapp). 1600 x 900 px (10.667 x 6 in at 150 dpi), white background.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); FD = fullfile(DD, 'deck_figs'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
set(groot, 'defaultAxesFontSize', 15, 'defaultTextFontSize', 14, 'defaultAxesFontName', 'Arial', 'defaultLineLineWidth', 2.2, 'defaultAxesBox', 'on', 'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on');
C = [0.10 0.33 0.62; 0.85 0.40 0.10; 0.20 0.60 0.30; 0.55 0.20 0.55; 0.50 0.50 0.50];
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); S = L2.SM; car = L2.cM; D = load(fullfile(DD, 'd2data.mat')); out = {};
ttl = @(t) title(t, 'FontSize', 18, 'FontWeight', 'bold');
%% F1 score by event
en = string(S.eventNames(:)'); pc = S.pointsCapped.perEvent(:)'; pu = S.pointsUncapped.perEvent(:)'; ps = S.stretch.pointsCapped.perEvent(:)';
T = table(en', pc', pu', ps', 'VariableNames', {'event', 'capped', 'uncapped', 'FSG'}); writetable(T, fullfile(FD, 'F01_score_by_event.csv'));
f = newfig(); b = bar(categorical(en, en), [pc; pu; ps]', 'grouped'); for k = 1:3, b(k).FaceColor = C(k, :); end
for k = 1:3, xt = b(k).XEndPoints; text(xt, b(k).YData + 4, compose('%.1f', b(k).YData), 'HorizontalAlignment', 'center', 'FontSize', 12); end
legend(sprintf('Capped (FS Alpe Adria 2026 ref.) %.1f', S.pointsCapped.total), sprintf('Uncapped %.1f', S.pointsUncapped.total), sprintf('FSG 2026 stretch %.1f', S.stretch.pointsCapped.total), 'Location', 'northwest');
ylabel('Points'); ttl('MR003 (d2): predicted dynamic-event points by event'); out{end + 1} = save1(f, FD, 'F01_score_by_event');
%% F2 Monte Carlo
M = load(fullfile(RD, 'mc_mr003_d2.mat')); q = @(x, p) qq(x, p);
f = newfig(); tiledlayout(1, 3, 'TileSpacing', 'compact');
for j = 1:2
    nexttile; if j == 1, x = M.cp; nmj = 'Capped'; else, x = M.uc; nmj = 'Uncapped'; end
    histogram(x, 60, 'FaceColor', C(j, :), 'EdgeColor', 'none', 'Normalization', 'probability'); hold on; yl = ylim;
    for p = [0.1 0.5 0.9], v = q(x, p); plot([v v], yl, 'k--', 'LineWidth', 1.4); text(v, yl(2) * 0.95, sprintf(' P%d %.1f', round(100 * p), v), 'FontSize', 12, 'Rotation', 90, 'VerticalAlignment', 'top'); end
    xlabel([nmj ' points']); ylabel('Share of 20 000 samples'); title(sprintf('%s: mean %.1f, sd %.1f', nmj, mean(x), std(x)));
end
nexttile; nmF = {M.F.name}; barh(categorical(nmF, nmF), M.vs / sum(M.vs), 'FaceColor', C(3, :)); xlabel('Share of capped-score variance'); title('Where the spread comes from'); xlim([0 1]);
sgtitle('MR003 (d2): Monte Carlo on aero (CFD factor, CdA) and driver skill', 'FontSize', 18, 'FontWeight', 'bold');
writetable(table(M.cp, M.uc, 'VariableNames', {'capped', 'uncapped'}), fullfile(FD, 'F02_mc_samples.csv'));
writetable(table(string(nmF)', (M.vs / sum(M.vs))', 'VariableNames', {'factor', 'variance_share_capped'}), fullfile(FD, 'F02_mc_variance_share.csv'));
out{end + 1} = save1(f, FD, 'F02_monte_carlo');
%% F3 tornado
R = readtable(fullfile(FD, 'd2_sensitivity_tornado.csv'), 'TextType', 'string');
f = newfig(); tiledlayout(1, 2, 'TileSpacing', 'compact'); cols = {'capped', 'uncapped'};
for j = 1:2
    nexttile; lo = R.([cols{j} '_lo']) - R.(['base_' cols{j}]); hi = R.([cols{j} '_hi']) - R.(['base_' cols{j}]); [~, o] = sort(max(abs(lo), abs(hi))); yy = 1:numel(o);
    barh(yy, lo(o), 'FaceColor', C(1, :)); hold on; barh(yy, hi(o), 'FaceColor', C(2, :)); set(gca, 'YTick', yy, 'YTickLabel', R.param(o)); xline(0, 'k');
    xlabel(sprintf('\\Delta %s points vs (d2)', cols{j})); title(sprintf('%s (base %.1f)', [upper(cols{j}(1)) cols{j}(2:end)], R.(['base_' cols{j}])(1)));
    if j == 2, legend('low end of range', 'high end of range', 'Location', 'southeast'); end
end
sgtitle('MR003: one-at-a-time sensitivities on (d2) with the skirt at the old line (deltas; ranges in the CSV)', 'FontSize', 18, 'FontWeight', 'bold'); out{end + 1} = save1(f, FD, 'F03_tornado');
%% F4 speed traces + track maps
ev = D.ev; ia = find(strcmp({ev.event}, 'autocross')); ie = find(strcmp({ev.event}, 'endurance')); [~, a1] = max([ev(ia).weight]); [~, e1] = max([ev(ie).weight]); pick = [ia(a1) ie(e1)];
f = newfig(); tiledlayout(2, 2, 'TileSpacing', 'compact');
for k = 1:2
    E = ev(pick(k)); T_ = E.T; nexttile; plot(T_.s_m, T_.V_kph, 'Color', C(k, :)); xlabel('Distance (m)'); ylabel('Speed (km/h)');
    title(sprintf('%s %s: lap %.2f s, mean %.1f km/h', E.event, E.slug, E.lap_time_s, mean(T_.V_kph)), 'Interpreter', 'none');
    nexttile; scatter(T_.x_m, T_.y_m, 10, T_.V_kph, 'filled'); axis equal; colormap(gca, turbo); cb = colorbar; cb.Label.String = 'km/h'; xlabel('x (m)'); ylabel('y (m)'); title('Track map coloured by speed');
end
sgtitle('MR003 (d2): QSS lap-sim speed traces (highest-weight autocross and endurance courses)', 'FontSize', 18, 'FontWeight', 'bold'); out{end + 1} = save1(f, FD, 'F04_speed_traces');
%% F5 g-g
f = newfig(); hold on; lg = {};
for k = [ia ie], T_ = ev(k).T; s_ = 1:3:height(T_); scatter(T_.lat_g(s_), T_.long_g(s_), 6, C(1 + any(k == ie), :), 'filled', 'MarkerFaceAlpha', 0.25); end
ix = find(strcmp({ev.event}, 'accel')); T_ = ev(ix).T; plot(T_.lat_g, T_.long_g, '.', 'Color', C(3, :), 'MarkerSize', 10);
ix = find(strcmp({ev.event}, 'skidpad')); T_ = ev(ix).T; plot(T_.lat_g, T_.long_g, '.', 'Color', C(4, :), 'MarkerSize', 10);
axis equal; xlabel('Lateral acceleration (g)'); ylabel('Longitudinal acceleration (g)'); legend({'autocross', 'endurance', 'acceleration', 'skidpad'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
ttl('MR003 (d2): g-g diagram from the lap sims (all autocross and endurance courses)'); out{end + 1} = save1(f, FD, 'F05_gg_diagram');
%% F6 suspension kinematics
KF = D.K.F; KR = D.K.R; f = newfig(); tiledlayout(2, 3, 'TileSpacing', 'compact');
pl = {{'camber_deg', 'Camber (deg)'}, {'toe_deg', 'Toe (deg, + = toe-in)'}, {'MR', 'Motion ratio (damper / wheel)'}, {'rcHeight_mm', 'Roll-centre height (mm)'}, {'caster_deg', 'Caster (deg)'}};
for k = 1:5
    nexttile; plot(KF.wheelTravel_mm, KF.(pl{k}{1}), 'Color', C(1, :)); hold on; plot(KR.wheelTravel_mm, KR.(pl{k}{1}), 'Color', C(2, :));
    xline(0, ':k'); xline(25, '--', 'packer', 'LabelVerticalAlignment', 'bottom', 'FontSize', 11); xlabel('Wheel travel (mm, + = bump)'); ylabel(pl{k}{2});
    if k == 1, legend('Front F05C', 'Rear RR5', 'Location', 'best'); end
end
nexttile; aL = D.dL; aR = D.dR; plot(D.rk, aL, 'Color', C(1, :)); hold on; plot(D.rk, aR, 'Color', C(2, :)); xlabel('Rack travel (mm)'); ylabel('Road-wheel angle (deg)'); legend('Left', 'Right', 'Location', 'northwest');
title('Steering (variant144, NARRco T15)');
sgtitle('MR003: suspension kinematics in heave (front F05C + variant144 tie rods, rear RR5)', 'FontSize', 18, 'FontWeight', 'bold'); out{end + 1} = save1(f, FD, 'F06_kinematics');
%% F7 mass breakdown
T_ = readtable(fullfile(FD, 'd2_mass_components.csv'), 'TextType', 'string'); [~, o] = sort(T_.mass_kg); T_ = T_(o, :); m = T_.mass_kg;
f = newfig(); barh(categorical(T_.name, T_.name), m, 'FaceColor', C(1, :)); xlabel('Mass (kg)');
for k = 1:height(T_), text(m(k) + 0.5, k, sprintf('%.1f', m(k)), 'FontSize', 10, 'VerticalAlignment', 'middle'); end
set(gca, 'FontSize', 10); xg = sum(m .* T_.x_mm) / sum(m); zg = sum(m .* T_.z_mm) / sum(m);
ttl(sprintf('MR003 (d2): mass %.1f kg in %d rows, CG X %.0f mm / Z %.0f mm (front share %.3f)', sum(m), height(T_), xg, zg, 1 - xg / 1550)); out{end + 1} = save1(f, FD, 'F07_mass_breakdown');
%% F8 rpm histogram + torque
H = readtable(fullfile(FD, 'd2_rpm_histogram.csv')); Cv = readmatrix(fullfile(R0, 'runs', '_dev', 'ie2', 'h005_revH_curves.csv')); B0 = readmatrix(fullfile(R0, 'runs', '_dev', 'ie2', 'h002_base_curve.csv'));
f = newfig(); yyaxis left; rc = (H.rpm_lo + H.rpm_hi) / 2; bar(rc, [H.share_fullThrottle_AX H.share_fullThrottle_EN] * 100, 1.0, 'grouped', 'EdgeColor', 'none'); ylabel('Full-throttle time share (%)');
yyaxis right; plot(B0(:, 1), B0(:, 2), '-', 'Color', [0.3 0.3 0.3]); hold on; plot(Cv(:, 1), Cv(:, 2), '-', 'Color', C(2, :)); ylabel('Torque (N m)');
xlabel('Engine speed (rpm)'); legend('autocross (d2)', 'endurance (d2)', 'restricted model, no tuning (h002)', 'tuned 200 mm runners / 4-2-1 (h005 G nom)', 'Location', 'northwest');
writetable(table(Cv(:, 1), interp1(B0(:, 1), B0(:, 2), Cv(:, 1)), Cv(:, 2), 'VariableNames', {'rpm', 'torque_base_Nm', 'torque_tuned_Nm'}), fullfile(FD, 'F08_torque_curves.csv'));
ttl('MR003: where the engine runs on track, against the restricted torque curve'); out{end + 1} = save1(f, FD, 'F08_rpm_torque');
%% F9 aero map
A1 = readtable(fullfile(FD, 'd2_aero_vs_hF_hR45.csv')); A2 = readtable(fullfile(FD, 'd2_aero_vs_hR_hF35.csv'));
f = newfig(); tiledlayout(1, 3, 'TileSpacing', 'compact'); vv = {'ClA', 'ClA (m^2)'; 'CdA', 'CdA (m^2)'; 'CoP', 'Front share of downforce'};
for k = 1:3
    nexttile; plot(A1.hF_mm - 35, A1.(vv{k, 1}), 'Color', C(1, :)); hold on; plot(A2.hR_mm - 45, A2.(vv{k, 1}), 'Color', C(2, :)); xline(0, ':k', 'static');
    xlabel('Ride-height change from static (mm)'); ylabel(vv{k, 2}); if k == 1, legend('front (rear at static)', 'rear (front at static)', 'Location', 'best'); end
end
sgtitle('MR003 (d2): aero map of the scored car (FW r4 hole L, RW r3 M, BA1 floor; before the 0.8 CFD factor)', 'FontSize', 17, 'FontWeight', 'bold'); out{end + 1} = save1(f, FD, 'F09_aero_map');
fprintf('%s\n', out{:}); disp('figs_d2 DONE');
function v = qq(x, p)
x = sort(x(:)); n = numel(x); r = min(max(p * n + 0.5, 1), n); lo = floor(r); hi = ceil(r); v = (1 - (r - lo)) * x(lo) + (r - lo) * x(hi);
end
function f = newfig()
f = figure('Visible', 'off', 'Color', 'w', 'Units', 'inches', 'Position', [0 0 10.667 6]);
end
function p = save1(f, FD, nm)
p = fullfile(FD, [nm '.png']); exportgraphics(f, p, 'Resolution', 150, 'BackgroundColor', 'white'); close(f);
end
