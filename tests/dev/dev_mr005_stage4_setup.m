% dev_mr004_stage4_setup (4 Nov 2026, copy of dev_mr003_stage4_setup, AFTER the CAD package): per-event setups for MR005 (opt/perEventSetup.m) on the FS
% objective, the setup sheet and the adjustment ranges the hardware must cover (ARB, camber shims, toe). Not on the CAD
% critical path: run once stage 3 has written the CAD export.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o3 = fullfile(root, 'reports', 'MR003');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin', 'TE'); Tmin = J.Tmin;
car3 = carMR005(); car3.structure.compliance.model = 'rigid'; car3.powertrain.engine.redline_rpm = 14400;
if isfield(car3.powertrain, 'control'), car3.powertrain = rmfield(car3.powertrain, 'control'); end
c = aeroConfig(car3, 'full');
[T, S] = perEventSetup(c, ctx); [Pt, per] = fsScore2027(T, Tmin);
fprintf('per-event setups: times %s -> FS points %.2f %s\n', mat2str(T, 5), Pt, mat2str(per, 4)); disp(S);
writetable(S, fullfile(out, 'MR005_setup_sheet.csv'), 'WriteRowNames', true);
% ---- dampers on the MEASURED TTX25 MkII C12/R12 curves (MR005 spec audit: kinematics/data/TTX25MkII_C12R12_*.csv) ----
% Low-speed damping sets body control in roll / pitch transients, the knee-to-peak slope the wheel's response over kerbs
% and bumps (Milliken RCVD ch. 16; Smith, Tune to Win ch. 8). Each measured setting is reduced to a WHEEL damping ratio
% zeta = c_wheel / (2 sqrt(k_wheel m_corner)), c_wheel = c_damper MR^2 (Dixon, The Shock Absorber Handbook ch. 3): c_damper
% from the curve's slope 0..25 mm/s (low speed, body motion) and 25..250 mm/s (high speed, wheel motion). The ride-damping
% band of race practice is zeta_LS 0.65..0.75 (body control without dead-beat harshness, Milliken RCVD 16.3) and the
% high-speed slope ~ half the low-speed one (digressive valving keeps tyre load variation down over kerbs); the setting
% nearest zeta_LS 0.7 with zeta_HS <= zeta_LS is recommended, front and rear separately. A prior, not a tune: it is the
% starting setting for the shaker / track test, and the 7-DOF realism check runs on it.
cs = car3; cs = carDerive(cs); d = cs.derived;
mr = [getfield_or(d, 'motionRatioFront', NaN), getfield_or(d, 'motionRatioRear', NaN)];
kw = [d.wheelRateFront_Npmm, d.wheelRateRear_Npmm];   % N/mm
mc = [d.sprungCornerMassFront_kg, d.sprungCornerMassRear_kg];
Fd = dir(fullfile(root, 'kinematics', 'data', 'TTX25MkII_C12R12_*.csv')); rows = cell(0, 7);
for i = 1:numel(Fd)
    D = readmatrix(fullfile(Fd(i).folder, Fd(i).name)); v = D(:, 1); fc = D(:, 2);
    cLS = interp1(v, fc, 25) / 25; cHS = (interp1(v, fc, 250) - interp1(v, fc, 25)) / 225;          % N s/mm at the damper
    for ax = 1:2
        z = @(c) c * mr(ax)^2 / (2 * sqrt(kw(ax) * 1000 * mc(ax))) * 1000;                         % c [N s/mm] -> N s/m
        rows(end + 1, :) = {erase(erase(Fd(i).name, 'TTX25MkII_C12R12_'), '.csv'), ax, cLS, cHS, z(cLS), z(cHS), abs(z(cLS) - 0.7) + 10 * max(z(cHS) - z(cLS), 0)}; %#ok<AGROW>
    end
end
DT = cell2table(rows, 'VariableNames', {'setting', 'axle', 'cLS_Nspmm', 'cHS_Nspmm', 'zetaLS', 'zetaHS', 'score'});
for ax = 1:2
    Q = DT(DT.axle == ax, :); [~, ib] = min(Q.score);
    fprintf('%s dampers: MR %.3f, wheel rate %.1f N/mm, sprung corner %.1f kg -> recommended %s (zeta LS %.2f, HS %.2f)\n', ...
        ternary(ax == 1, 'front', 'rear'), mr(ax), kw(ax), mc(ax), Q.setting{ib}, Q.zetaLS(ib), Q.zetaHS(ib));
    damperPick{ax} = Q.setting{ib}; %#ok<SAGROW>
end
writetable(DT, fullfile(out, 'MR005_damper_settings.csv'));
save(fullfile(out, 'stage4_setup.mat'), 'T', 'S', 'Pt', 'per', 'DT', 'damperPick');
fprintf('STAGE4 DONE %s\n', datestr(now));
function y = ternary(c, a, b), if c, y = a; else, y = b; end, end
