% n009: QSS longitudinal shadow (brake-bias migration, DRS): neutrality, aero configs, ideal brake bias map, DRS acceleration check, inventory
cS = aeroConfig(carB, 'full', struct()); cS.structure.compliance.model = 'rigid'; cS.powertrain.engine.redline_rpm = 14400;
vS = build_vehicle(cS); Vg = [8 10 12 15 18 20 22 25 28 31];
[aa0, ab0, d0] = solve_ax_limits(vS, Vg, 0); [aa0c, ab0c] = solve_ax_limits(vS, Vg, 10);
eval(fileread(fullfile(NV, 'nvInstall2.m')));
[aa1, ab1, d1] = solve_ax_limits(vS, Vg, 0); [aa1c, ab1c] = solve_ax_limits(vS, Vg, 10);
fprintf('shadow neutral: accel %d brake %d (ay 0), accel %d brake %d (ay 10)\n', isequal(aa0, aa1), isequal(ab0, ab1), isequal(aa0c, aa1c), isequal(ab0c, ab1c));
% ---- aero configurations of the family at 20 m/s (converged ride height) ----
cfs = {'full', 'front', 'wings'}; AE = struct();
for k = 1:3
    try
        cc = aeroConfig(carB, cfs{k}, struct()); cc.structure.compliance.model = 'rigid'; vv = build_vehicle(cc); q = 0.5 * vv.aero.rho_air * 20^2;
        [Fdn, Fdr, hh, cop] = aero_converged(vv, 20, 0); AE.(cfs{k}) = cc.aero;
        fprintf('aero %-6s @20 m/s: ClA %.3f CdA %.3f CoP %.3f  ride h %s mm | downforce %.0f N drag %.0f N\n', cfs{k}, Fdn / q, Fdr / q, cop, mat2str(round(hh, 1)), Fdn, Fdr);
    catch e, fprintf('aero %s: %s\n', cfs{k}, e.message); end
end
% ---- brake bias: fixed (scoring car) against the best fixed bias per speed and the ideal distribution ----
bs = 0.50:0.005:0.90; fprintf('brake bias of the car %.4f; hardware caps [F R] %s N\n', vS.brake_bias_front, mat2str(round(d0.brake_hw_axle_force_N)));
for ayq = [0 8 14]
    AB = zeros(numel(bs), numel(Vg));
    for j = 1:numel(bs), v = vS; v.brake_bias_front = bs(j); [~, AB(j, :)] = solve_ax_limits(v, Vg, ayq, d0.engine); end
    [abB, jB] = max(AB, [], 1); [~, abF, dF] = solve_ax_limits(vS, Vg, ayq, d0.engine);
    vI = vS; vI.car.novel.brakeBiasIdeal = true; [~, abI] = solve_ax_limits(vI, Vg, ayq, d0.engine);
    fprintf('ay %4.1f m/s2 | V %s\n   decel fixed bias  %s m/s2 (front binding %s, util %s)\n   best fixed bias   %s -> decel %s\n   ideal (bound)     %s  gain over fixed %s %%\n', ayq, mat2str(Vg), mat2str(round(abF, 2)), mat2str(double(dF.brake_front_binding)), mat2str(round(dF.brake_utilization, 3)), ...
        mat2str(bs(jB)), mat2str(round(abB, 2)), mat2str(round(abI, 2)), mat2str(round(100 * (abI ./ abF - 1), 2)));
    if ayq == 0, biasTab = [abB; bs(jB)]; end
end
[~, o] = unique(biasTab(1, :)); biasTab = biasTab(:, o); disp(biasTab);
vT = vS; vT.car.novel.brakeBiasVsDecel = biasTab; [~, abT] = solve_ax_limits(vT, Vg, 0, d0.engine); [~, abT8] = solve_ax_limits(vT, Vg, 8, d0.engine); [~, abF8] = solve_ax_limits(vS, Vg, 8, d0.engine);
fprintf('bias-vs-decel schedule: decel ay 0 %s | ay 8: %s (fixed %s)\n', mat2str(round(abT, 2)), mat2str(round(abT8, 2)), mat2str(round(abF8, 2)));
% ---- DRS: forward acceleration closed / open (open = the 'front' configuration: rear wing contribution removed) ----
if isfield(AE, 'front')
    for fr = [1 0.5]
        vD = vS; vD.car.novel.drs = struct('aero', AE.front, 'frac', fr, 'ayMax_mps2', Inf); aaD = solve_ax_limits(vD, Vg, 0, d0.engine); aaD6 = solve_ax_limits(vD, Vg, 6, d0.engine); aa6 = solve_ax_limits(vS, Vg, 6, d0.engine);
        fprintf('DRS frac %.1f: ax closed %s | open-or-closed %s m/s2 (ay 0) ; ay 6: %s -> %s\n', fr, mat2str(round(aa1, 2)), mat2str(round(aaD, 2)), mat2str(round(aa6, 2)), mat2str(round(aaD6, 2)));
    end
end
% ---- inventory for the next job ----
disp(carB.powertrain.driveline.lsd); disp(carB.brakes); disp(ctx.barSearch); disp(ctx.Vc);
try, disp(carB.powertrain.control), catch e, disp(e.message), end
fprintf('unsprung per corner %.2f kg; fuel fields: %s\n', carB.mass.unsprungPerCorner_kg, strjoin(fieldnames(carB.mass).', ' '));
save(fullfile(NV, 'n009.mat'), 'AE', 'biasTab', 'Vg');
