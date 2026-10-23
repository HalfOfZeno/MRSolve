cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/opt_car6.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
S = load('tests/results/opt_both_car2.mat'); car = S.c3;                    % front (140 mm rack, outer-wheel steer + Ackermann band) + rear optimized geometry
car.steering.rackTravel_mm = 140;                                             % the rack travel that geometry was optimized for
t0 = tic;
o = struct('stages', {{'setup', 'dampers'}}, 'quick', false, ...
    'setup', struct('maxEvals', 100, 'method', 'surrogateopt'), ...
    'dampers', struct('lsClicks', [0 4 10 15 25], 'hsTurns', [0 1 2 3 4.3]), ...
    'progress', @(f, m) writelines(sprintf('%5.1f%%  %s', 100 * f, m), logf, 'WriteMode', 'append'));
[car2, r] = optimizeCar(car, o);
lg(sprintf('--- optimizeCar done in %.0f s, accepted %d', toc(t0), r.accepted));
for k = 1:numel(r.report), lg(r.report{k}); end
b = r.before; a = r.after;
lg(sprintf('events before %s | after %s', mat2str(b.times, 4), mat2str(a.times, 4)));
lg(sprintf('K15 %.2f -> %.2f deg/g | ayMaxTrim15 %.3f -> %.3f g | static margin 20 %.0f -> %.0f | trail overshoot %.1f -> %.1f %% | late limit %.1f -> %.1f m', ...
    b.stability.understeerGradient_degPerG, a.stability.understeerGradient_degPerG, b.stability.ayMaxTrim15_g, a.stability.ayMaxTrim15_g, ...
    b.stability.staticMargin20_NmPerDeg, a.stability.staticMargin20_NmPerDeg, b.stability.trailOvershoot_pct, a.stability.trailOvershoot_pct, ...
    b.stability.trailLateLimit_m, a.stability.trailLateLimit_m));
if isfield(r.stages, 'setup'), s = r.stages.setup; lg(sprintf('setup vars: %s', strjoin(cellfun(@(v, x0, x) sprintf('%s %.4g -> %.4g', v, x0, x), s.labels, num2cell(s.x0), num2cell(s.x), 'UniformOutput', false), '; '))); end
save('tests/results/opt_car6_result.mat', 'car2', 'r');
catch ME
lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
