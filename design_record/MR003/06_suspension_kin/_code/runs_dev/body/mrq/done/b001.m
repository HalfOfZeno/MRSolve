% b001: build the base car, dump the fields the body / cooling / floor models need, then reproduce the record.
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
[car0, info0] = bodyBaseCar(); save(fullfile(BD, 'work', 'base_car.mat'), 'car0', 'info0');
g = car0.geometry; disp(g)
fprintf('aero fields: %s\n', strjoin(fieldnames(car0.aero)', ' '));
a = car0.aero; fprintf('A %.4f rho %.4f CL %.4f CD %.4f CoP %.4f hF %g hR %g cfd %g\n', a.A, a.rho_air, a.CL, a.CD, a.CoP_front_frac, a.rideHeightFront_mm, a.rideHeightRear_mm, getfield_or(a, 'cfdFactor', NaN));
mf = a.maps.full; fprintf('map full fields: %s\n', strjoin(fieldnames(mf)', ' ')); fprintf('hF %s\nhR %s\n', mat2str(mf.hF_mm(:)'), mat2str(mf.hR_mm(:)'));
fprintf('map convention %s\n', char(getfield_or(mf, 'convention', 'cop')));
mc = car0.mass.components; for k = 1:numel(mc), fprintf('%-28s %7.2f kg  x %7.1f y %6.1f z %6.1f\n', mc(k).name, mc(k).mass_kg, mc(k).x_mm, getfield_or(mc(k), 'y_mm', NaN), mc(k).z_mm); end
fprintf('top-level fields: %s\n', strjoin(fieldnames(car0)', ' '));
t = car0.tire; fprintf('tire fields: %s\n', strjoin(fieldnames(t)', ' '));
try, fprintf('powertrain fields: %s\n', strjoin(fieldnames(car0.powertrain)', ' ')); catch, end
try, fprintf('engine fields: %s\n', strjoin(fieldnames(car0.engine)', ' ')); catch, end
try, disp(car0.sim), catch, end
Cc = load('C:\Users\yoges\Documents\FSAE_SimSuite\data\scoring\FS2027_ctx_v2c.mat'); fc = fieldnames(Cc); ctx = Cc.(fc{1});
t0 = tic; S0 = fsScoreCar(car0, ctx, 'qss');
fprintf('BASE: capped %.3f uncapped %.4f stretch %.4f times %s bars %s (%.0f s)\n', S0.pointsCapped.total, S0.pointsUncapped.total, S0.stretch.pointsCapped.total, mat2str(round(S0.times(:)', 3)), mat2str(round(S0.bars)), toc(t0));
fprintf('per event capped %s uncapped %s stretch %s\n', mat2str(S0.pointsCapped.perEvent, 5), mat2str(S0.pointsUncapped.perEvent, 5), mat2str(S0.stretch.pointsCapped.perEvent, 5));
save(fullfile(BD, 'work', 'base_score.mat'), 'S0');
