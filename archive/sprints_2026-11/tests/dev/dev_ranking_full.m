% dev_ranking_full: the full ranking study on the suite's default car
% (opt/rankingStudy.m) -> reports/ranking/ranking.mat + ranking.png.
% Launch with runInBackground('tests/dev/dev_ranking_full.m') - it is
% 30-60 min of lap simulations. Log: tests/results/dev_ranking_full.log
setup;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
car = carDefault();
t0 = tic;
ranking = rankingStudy(car, struct('outFile', fullfile(root, 'reports', 'ranking', 'ranking.mat')));
fprintf('ranking study done in %.0f s\n', toc(t0));
fig = figure('Visible', 'off', 'Position', [100 100 1200 600], 'Color', 'w');
vizRanking(axes(fig), ranking);
exportgraphics(fig, fullfile(root, 'reports', 'ranking', 'ranking.png'), 'Resolution', 140);
close(fig);
T = rankedTargets(car);
fprintf('ranked stage order, front: %s\n', strjoin({T.front.corner.metric}, ' > '));
fprintf('ranked stage order, rear : %s\n', strjoin({T.rear.corner.metric}, ' > '));
