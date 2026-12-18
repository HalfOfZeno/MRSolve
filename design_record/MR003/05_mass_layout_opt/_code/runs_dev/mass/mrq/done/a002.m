% aero rev B study: baseline (a001 stopped at the 'front' map select; same try/catch as mrq c050)
cA = c0; for cf = {'full','front','wings'}, try, cA.aero.maps.(cf{1}) = aeroMapSelect(famA, cf{1}, 90, 'M', 'M'); catch e_, fprintf('select %s: %s\n', cf{1}, e_.message); end, end
ap = cA.aero; fn = fieldnames(ap);
for i = 1:numel(fn), v = ap.(fn{i}); if isnumeric(v) && isscalar(v), fprintf('aero.%s = %g\n', fn{i}, v); elseif ischar(v), fprintf('aero.%s = %s\n', fn{i}, v); else, fprintf('aero.%s : %s %s\n', fn{i}, class(v), mat2str(size(v))); end, end
disp(fieldnames(cA.aero.maps));
for i = 1:numel(mc), if any(strncmpi(mc(i).name, {'Front wing','Rear wing','Undertray','Chassis f'}, 9)), fprintf('mass row %-32s %.2f kg x %.0f z %.0f\n', mc(i).name, mc(i).mass_kg, mc(i).x_mm, mc(i).z_mm); end, end
fprintf('car mass %.2f kg, WB %.3f, tracks %.3f %.3f, tyre width %.4f\n', sum([mc.mass_kg]), c0.geometry.wheelbase_m, c0.geometry.trackFront_m, c0.geometry.trackRear_m, c0.geometry.tireSectionWidth_m);
disp(ctx);
t0 = tic; S0 = fsScoreCar(cA, ctx, 'qss'); fprintf('score %.0f s\n', toc(t0)); disp(S0); try, disp(S0.stretch); catch, end
fprintf('baseline main cap %.2f unc %.3f %s | stretch %.3f %s | times %s\n', S0.pointsCapped.total, S0.pointsUncapped.total, mat2str(round(S0.pointsUncapped.perEvent(:)', 2)), S0.stretch.pointsUncapped.total, mat2str(round(S0.stretch.pointsUncapped.perEvent(:)', 2)), mat2str(round(S0.times(:)', 3)));
% sensitivities: +5 % ClA, +5 % CdA, CoP +0.02 / -0.02 (all maps of the car)
a2Row('ClA x1.05', a2Scale(cA, 1.05, 1, 0), ctx);
a2Row('CdA x1.05', a2Scale(cA, 1, 1.05, 0), ctx);
a2Row('CoP +0.02', a2Scale(cA, 1, 1, 0.02), ctx);
a2Row('CoP -0.02', a2Scale(cA, 1, 1, -0.02), ctx);
a2Row('ClA x0.90', a2Scale(cA, 0.90, 1, 0), ctx);
a2Row('CdA x0.90', a2Scale(cA, 1, 0.90, 0), ctx);
