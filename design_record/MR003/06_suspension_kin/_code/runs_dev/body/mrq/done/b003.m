% b003: suspension hardpoints (for the exposed-link drag) and tyre data
for ax_ = {'hpFront', 'hpRear'}
    h = car0.geometry.(ax_{1}); fn = fieldnames(h); fprintf('%s:\n', ax_{1});
    for k = 1:numel(fn), v = h.(fn{k}); if isnumeric(v), fprintf('  %s = %s\n', fn{k}, mat2str(v, 6)); else, fprintf('  %s (%s)\n', fn{k}, class(v)); end, end
end
t = car0.tires; fprintf('tire R0 %g unloadedDiameter %g treadWidth %g rim %g\n', t.R0, t.unloadedDiameter_mm, t.treadWidth_mm, t.rimWidth_in);
fprintf('chassis fields: %s\n', strjoin(fieldnames(car0.chassis)', ' '));
fprintf('structure fields: %s\n', strjoin(fieldnames(car0.structure)', ' '));
e = car0.powertrain.engine; fprintf('engine fields: %s\n', strjoin(fieldnames(e)', ' '));
