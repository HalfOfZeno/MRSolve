% dev_verify_tracks_mc (24 Oct 2026): course generator vs D.11.1.1 / D.12.2.2 + Monte Carlo discrimination
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24');
S = load(fullfile(out, 'setup_fresh.mat'), 'car'); car = S.car;
for ev = {'autocross', 'endurance'}
    [tracks, summary] = trackEnsemble(ev{1}, 8, car, struct('seed', 2024));
    fprintf('\n== %s ensemble (8 courses)\n', ev{1}); disp(summary);
    f = tracks{1}.features; fprintf('course 1 features (%d rows), all pass = %d\n', height(f), all(f.pass));
    disp(f(1:min(10, height(f)), :));
end
car0 = carDefault();   % v6 + old setup, the baseline the fresh design replaced
mc = monteCarloTracks(car, struct('n', 10, 'compare', struct('name', 'v6 baseline', 'car', car0), 'seed', 7));
disp(mc.summary); fprintf('%s\n', mc.report{:});
fig = figure('Visible', 'off', 'Position', [0 0 1400 900]);
subplot(2,2,1); plot(mc.tracks.autocross.tracks{1}.x, mc.tracks.autocross.tracks{1}.y, 'k'); axis equal; title('autocross course 1');
subplot(2,2,2); plot(mc.tracks.endurance.tracks{1}.x, mc.tracks.endurance.tracks{1}.y, 'k'); axis equal; title('endurance course 1');
subplot(2,2,3); histogram(mc.autocross.time_s(1,:), 8); hold on; histogram(mc.autocross.time_s(2,:), 8); legend('fresh', 'v6'); title('autocross time over courses');
subplot(2,2,4); histogram(mc.endurance.time_s(1,:), 8); hold on; histogram(mc.endurance.time_s(2,:), 8); legend('fresh', 'v6'); title('endurance lap over courses');
exportgraphics(fig, fullfile(out, 'tracks_mc_check.png'), 'Resolution', 110);
disp('DONE');
