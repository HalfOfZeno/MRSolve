warning('off', 'all'); out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24'); if ~isfolder(out), mkdir(out); end
car = carDefault(); car = carDerive(car);
t0 = tic; if isfile(fullfile(out, 'mass_layout.mat')), m = load(fullfile(out, 'mass_layout.mat'), 'R'); map = m.R.map; else, map = []; end
[car2, R] = optimizeMassLayout(car, struct('map', map)); fprintf('layout %.0fs\n', toc(t0));
fprintf('%s\n', R.lines{:}); disp(R.moves);
disp('points map (rows cgH, cols frontFrac)'); disp(R.map.cgH'); disp(R.map.frontFrac); disp(R.map.points);
save(fullfile(out, 'mass_layout.mat'), 'R', 'car2');
disp('DONE');
