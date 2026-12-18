% sens_d2.m (22 Nov 2026, SHADOW runs/_dev/dash3) - one-at-a-time sensitivity (tornado) of car (d2), fsScoreCar 'qss', same ctx as the score.
% Ranges [A] = the MC spreads where the car carries them (driver skill, CFD downforce factor -> ClA, CdA band) and the handoff engine ranges
% (restrictor Cd 0.95-0.99, eta_rec 0.75-0.90, pulse 0.88-0.95, beta 0.82-0.90); mass +-5 kg at the car CG; CoP (front share) +-0.02 at constant ClA.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); FD = fullfile(DD, 'deck_figs');
addpath(fullfile(R0, 'runs', '_dev', 'body', 'work', 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin'); rehash;
L2 = load(fullfile(R0, 'runs', '_dev', 'mhb', 'rad', 'mass_r6p3e_r3_d2.mat')); c0 = L2.cM; S0 = L2.SM;
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
e = c0.powertrain.engine; du = c0.driver.skillUncertainty;
fprintf('base (d2) %s | skill %.3f (MC %.3f +- %.3f on [%.3f %.3f]) | Cd %.3f eta %.3f pulse %.3f beta %.3f | cfdFactor %.3f\n', mat2str(round(pts(S0), 3)), c0.driver.skill, du.mean, du.sd, du.lo, du.hi, ...
    e.restrictor_Cd, e.eta_rec, e.pulse_factor, e.beta, c0.aero.cfdFactor);
P = {'mass +-5 kg', @(c, s) addMass(c, 5 * s), -1, 1, 'kg', -5, 5;
     'CdA +-10 %', @(c, s) scaleMap(c, 'CdA', 1 + 0.10 * s), -1, 1, '%', -10, 10;
     'ClA +-10 %', @(c, s) scaleMap(c, 'ClA', 1 + 0.10 * s), -1, 1, '%', -10, 10;
     'CoP (front share) +-0.02', @(c, s) shiftCoP(c, 0.02 * s), -1, 1, '-', -0.02, 0.02;
     'driver skill (MC sd)', @(c, s) setf(c, 'driver.skill', min(max(du.mean + s * du.sd, du.lo), du.hi)), -1, 1, '-', du.mean - du.sd, du.mean + du.sd;
     'restrictor Cd 0.95-0.99', @(c, s) setf(c, 'powertrain.engine.restrictor_Cd', 0.97 + 0.02 * s), -1, 1, '-', 0.95, 0.99;
     'diffuser eta_rec 0.75-0.90', @(c, s) setf(c, 'powertrain.engine.eta_rec', 0.825 + 0.075 * s), -1, 1, '-', 0.75, 0.90;
     'pulse factor 0.88-0.95', @(c, s) setf(c, 'powertrain.engine.pulse_factor', 0.915 + 0.035 * s), -1, 1, '-', 0.88, 0.95;
     'beta 0.82-0.90', @(c, s) setf(c, 'powertrain.engine.beta', 0.86 + 0.04 * s), -1, 1, '-', 0.82, 0.90};
R = table('Size', [size(P, 1) 10], 'VariableTypes', [{'string', 'string'}, repmat({'double'}, 1, 8)], ...
    'VariableNames', {'param', 'unit', 'lo', 'hi', 'capped_lo', 'capped_hi', 'uncapped_lo', 'uncapped_hi', 'fsg_lo', 'fsg_hi'});
for i = 1:size(P, 1)
    t0 = tic; a = pts(fsScoreCar(P{i, 2}(c0, -1), ctx, 'qss')); b = pts(fsScoreCar(P{i, 2}(c0, 1), ctx, 'qss'));
    R(i, :) = {P{i, 1}, P{i, 5}, P{i, 6}, P{i, 7}, a(1), b(1), a(2), b(2), a(3), b(3)};
    fprintf('%-28s lo %s hi %s (%.0f s)\n', P{i, 1}, mat2str(round(a, 3)), mat2str(round(b, 3)), toc(t0));
end
R.base_capped(:) = S0.pointsCapped.total; R.base_uncapped(:) = S0.pointsUncapped.total; R.base_fsg(:) = S0.stretch.pointsCapped.total;
writetable(R, fullfile(FD, 'd2_sensitivity_tornado.csv')); disp('sens_d2 DONE');
function c = setf(c, path, v)
p = strsplit(path, '.'); S = struct('type', repmat({'.'}, 1, numel(p)), 'subs', p); c = subsasgn(c, S, v);
end
function c = addMass(c, dm)
m = c.mass.components; M = [m.mass_kg]; k = numel(m) + 1; m(k) = m(1);
for f = fieldnames(m)', v = m(1).(f{1}); if isnumeric(v), m(k).(f{1}) = 0 * v; end, end
m(k).name = 'sensitivity point mass'; m(k).mass_kg = dm; m(k).x_mm = sum(M .* [m(1:k-1).x_mm]) / sum(M); m(k).y_mm = 0; m(k).z_mm = sum(M .* [m(1:k-1).z_mm]) / sum(M);
if isfield(m, 'sprung'), m(k).sprung = true; end; c.mass.components = m;
end
function c = scaleMap(c, fld, k)
mf = fieldnames(c.aero.maps);
for q = 1:numel(mf), m = c.aero.maps.(mf{q}); if ~isstruct(m) || ~isfield(m, fld), continue, end
    m.(fld) = m.(fld) * k; if strcmp(fld, 'ClA'), for g = {'ClA_F', 'ClA_R'}, if isfield(m, g{1}), m.(g{1}) = m.(g{1}) * k; end, end, end; c.aero.maps.(mf{q}) = m; end
end
function c = shiftCoP(c, dc)
mf = fieldnames(c.aero.maps);
for q = 1:numel(mf), m = c.aero.maps.(mf{q}); if ~isstruct(m) || ~isfield(m, 'CoP'), continue, end
    m.CoP = m.CoP + dc; if isfield(m, 'ClA_F'), m.ClA_F = m.ClA .* m.CoP; m.ClA_R = m.ClA .* (1 - m.CoP); end; c.aero.maps.(mf{q}) = m; end
end
