% b007: cooling trade + floor trade (model + measured scorer sensitivities); scoring of the best rows follows in b008
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
WB = 1.55; S5 = load(fullfile(BD, 'work', 'b005_sens.mat')); R5 = S5.R5; U0 = S0.pointsUncapped.total;
mf = car0.aero.maps.full; mw = car0.aero.maps.wings; iF = find(mf.hF_mm == 35); iR = find(mf.hR_mm == 45);
st = @(m) [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)]; sf = st(mf); sw = st(mw);
fprintf('static raw: full %s  wings %s\n', mat2str(sf, 5), mat2str(sw, 5));
sens = struct('dPdCdA', (R5(1).S.pointsUncapped.total - U0) / (0.03 * sf(2)), 'dPdClA', (R5(2).S.pointsUncapped.total - U0) / (0.03 * sf(1)), ...
    'dPdCoP', (R5(3).S.pointsUncapped.total - U0) / 0.02, 'dPdkg', (R5(4).S.pointsUncapped.total - U0) / 5);
disp(sens)
r9 = L0.endurance{9}; trace = struct('t', r9.t, 'V', r9.V);
t0 = tic; Tc = bodyCoolTrade(car0, trace, sens, struct('Qreq_W', 25e3)); fprintf('cooling trade ram: %d rows (%.0f s)\n', height(Tc), toc(t0));
ok = Tc(Tc.ok, :); disp(ok(1:min(12, height(ok)), :));
t0 = tic; Tf = bodyCoolTrade(car0, trace, sens, struct('Qreq_W', 25e3, 'fan', true)); fprintf('cooling trade fan: (%.0f s)\n', toc(t0));
okf = Tf(Tf.ok, :); disp(okf(1:min(6, height(okf)), :));
T20 = Tc(Tc.Qavg_kW >= 20, :); fprintf('ram, 20 kW requirement: best\n'); disp(T20(1:min(4, height(T20)), :));
save(fullfile(BD, 'work', 'b007_cool.mat'), 'Tc', 'Tf', 'sens', 'trace');
% ---- floor trade: base = wings map static (body placeholder 0.50 inside; the body is a separate row), raw values
B = aeroBodyDrag(car0); fprintf('body CdA %.4f (placeholder 0.50)\n', B.CdA);
base = struct('ClA', sw(1), 'CdA', sw(2), 'CoP', sw(3), 'WB_m', WB, 'CoPref', sf(3), 'floorRef', struct('ClA', 1.90, 'CdA', 0.16, 'xcp', 0.55 * WB, 'area_m2', 2.3230 * 2 * 0.4755));
t0 = tic; Tfl = bodyFloorTrade(base, sens, struct('cfd', 1)); fprintf('floor trade: %d rows (%.0f s)\n', height(Tfl), toc(t0));
disp(Tfl(1:20, :)); rb = Tfl(Tfl.rhRobust >= 0.75, :); fprintf('robust rows (rhRobust >= 0.75):\n'); disp(rb(1:min(12, height(rb)), :));
save(fullfile(BD, 'work', 'b007_floor.mat'), 'Tfl', 'base', 'sens');
