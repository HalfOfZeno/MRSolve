% b002: powertrain fields, then reproduce the record with the base car.
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body';
fprintf('tires fields: %s\n', strjoin(fieldnames(car0.tires)', ' '));
p = car0.powertrain; fprintf('powertrain fields: %s\n', strjoin(fieldnames(p)', ' '));
fn = fieldnames(p); for k = 1:numel(fn), v = p.(fn{k}); if isnumeric(v) && numel(v) <= 6, fprintf('  %s = %s\n', fn{k}, mat2str(v, 5)); elseif ischar(v), fprintf('  %s = %s\n', fn{k}, v); end, end
fprintf('sim fields: %s\n', strjoin(fieldnames(car0.sim)', ' '));
Cc = load('C:\Users\yoges\Documents\FSAE_SimSuite\data\scoring\FS2027_ctx_v2c.mat'); fc = fieldnames(Cc); ctx = Cc.(fc{1});
t0 = tic; S0 = fsScoreCar(car0, ctx, 'qss');
fprintf('BASE: capped %.3f uncapped %.4f stretch %.4f times %s bars %s (%.0f s)\n', S0.pointsCapped.total, S0.pointsUncapped.total, S0.stretch.pointsCapped.total, mat2str(round(S0.times(:)', 3)), mat2str(round(S0.bars)), toc(t0));
fprintf('per event capped %s uncapped %s stretch %s\n', mat2str(S0.pointsCapped.perEvent, 5), mat2str(S0.pointsUncapped.perEvent, 5), mat2str(S0.stretch.pointsCapped.perEvent, 5));
save(fullfile(BD, 'work', 'base_score.mat'), 'S0');
L0 = fsLapTraces(car0, ctx, S0); save(fullfile(BD, 'work', 'base_laps.mat'), 'L0');
for k = 1:numel(L0.endurance), r = L0.endurance{k}; t = r.t(:); V = r.V(:); dt = diff(t); Vm = 0.5 * (V(1:end-1) + V(2:end));
    fprintf('END %d: lap %.2f s, mean V %.2f m/s, time-mean V^0.6 %.3f, V^0.8 %.3f, min %.1f max %.1f, P10 %.1f\n', k, r.lap_time, sum(Vm .* dt) / sum(dt), (sum(Vm.^0.6 .* dt) / sum(dt))^(1/0.6), (sum(Vm.^0.8 .* dt) / sum(dt))^(1/0.8), min(V), max(V), prctile(V, 10)); end
fprintf('lap fields: %s\n', strjoin(fieldnames(L0.endurance{1})', ' '));
