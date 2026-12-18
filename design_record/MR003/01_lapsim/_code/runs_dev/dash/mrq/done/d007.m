cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
dash = fullfile(pwd, 'runs', '_dev', 'dash'); addpath(fullfile(dash, 'code')); addpath(fullfile(dash, 'test'));
% two small source fixes in my own files (text background is RGB only; no trailing slash in a front-only label)
f = fullfile(dash, 'code', 'vizIeLayout.m'); s = fileread(f); s = strrep(s, '[1 1 1 0.7]', '[1 1 1]'); fid = fopen(f, 'w'); fwrite(fid, s); fclose(fid);
f = fullfile(dash, 'code', 'viewAeroPackage.m'); s = fileread(f);
s = strrep(s, 'M(k).label = strtrim(sprintf(''%s FW%g %s/%s'', M(k).config, M(k).hFW0_mm, M(k).fwHole, M(k).rwHole));', ...
    'M(k).label = regexprep(sprintf(''%s FW%g %s/%s'', M(k).config, M(k).hFW0_mm, M(k).fwHole, M(k).rwHole), ''/$'', '''');');
fid = fopen(f, 'w'); fwrite(fid, s); fclose(fid); rehash;
t0 = tic; [app, run] = dashLaunch(false); fprintf('launch %.1f s, run %s status %s\n', toc(t0), run.runId, run.status);
for k = 1:numel(run.stages), fprintf('stage %s: %s | gate %d %s\n', run.stages(k).name, run.stages(k).status, run.stages(k).gate.pass, run.stages(k).gate.message); disp(run.stages(k).warnings(:)); end
S = RunStore(fullfile(dash, 'root'));
[V, st] = S.view(run.runId, 'intakeExhaust'); disp(st);
c = V.checks; for k = 1:numel(c), fprintf('%-95s %9.2f %-4s %-28s %d %s\n', c(k).check, c(k).value, c(k).unit, c(k).limit, c(k).pass, c(k).source); end
it = V.items; for k = 1:numel(it), fprintf('%2d %-48s %8.1f %-12s env %7.1f zmin %7.1f\n', k, it(k).name, it(k).margin_mm, it(k).member, it(k).envDepth_mm, it(k).zMin_mm); end
[W, st] = S.view(run.runId, 'aeroPackage'); disp(st);
c = W.facts; for k = 1:numel(c), fprintf('%-95s %10.3f %-4s %s\n', c(k).quantity, c(k).value, c(k).unit, c(k).source); end
d = dir(fullfile(dash, 'root', 'runs', '_cache', '*', '*.view.mat')); for k = 1:numel(d), fprintf('%s %d bytes\n', d(k).name, d(k).bytes); end
files = dashSnapshots(app, fullfile(dash, 'snapshots')); fprintf('%s\n', files{:});
fprintf('status [%s]\n', app.statusText());
delete(app);
