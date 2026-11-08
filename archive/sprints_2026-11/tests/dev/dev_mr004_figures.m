% dev_mr004_figures (4 Nov 2026): the MR004 design-review figures from the stage-3 results (viz/app layer), PNG in
% reports/MR004/figures/: frame by tube size, frame by stress ratio, tube order, unsprung build-up.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); fd = fullfile(out, 'figures');
if ~isfolder(fd), mkdir(fd); end
F = load(fullfile(out, 'MR004_frame.mat')); R = F.R;
set(groot, 'DefaultFigureVisible', 'off');
shots = {'sku', 'frame_by_size'; 'stress', 'frame_by_stress'};
for k = 1:size(shots, 1)
    f = figure('Position', [0 0 1400 800], 'Color', 'w'); ax = axes(f);
    try, vizFrameMembers(ax, R, shots{k, 1}); catch err, text(ax, 0.1, 0.5, err.message); end
    exportgraphics(f, fullfile(fd, ['MR004_' shots{k, 2} '.png']), 'Resolution', 150); close(f);
end
f = figure('Position', [0 0 1000 600], 'Color', 'w'); ax = axes(f);
try, vizFrameSkus(ax, R); catch err, text(ax, 0.1, 0.5, err.message); end
exportgraphics(f, fullfile(fd, 'MR004_tube_order.png'), 'Resolution', 150); close(f);
f = figure('Position', [0 0 1000 600], 'Color', 'w'); ax = axes(f);
try, vizUnsprung(ax, unsprungModel(carMR004(struct('frame', false)))); catch err, text(ax, 0.1, 0.5, err.message); end
exportgraphics(f, fullfile(fd, 'MR004_unsprung.png'), 'Resolution', 150); close(f);
set(groot, 'DefaultFigureVisible', 'on');
fprintf('FIGURES DONE %s\n', datestr(now));
