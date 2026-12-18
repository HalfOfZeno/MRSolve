cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
dash = fullfile(pwd, 'runs', '_dev', 'dash'); addpath(fullfile(dash, 'code')); addpath(fullfile(dash, 'test'));
E = {'test', 'dashSnapshots.m', 'pp = app.pages.(plan{k, 1}).panel; drawnow; pp.Units', ...
        'pp = app.pages.(plan{k, 1}).panel; for w = 1:40, drawnow; if pp.Parent.InnerPosition(3) > 600, break, end, pause(0.25); end, pp.Units'
     'code', 'viewAeroPackage.m', 'front wing mount design load (skeleton META wing_loads)', 'front wing mount design force, skeleton META wing_loads'
     'code', 'viewAeroPackage.m', 'rear wing mount design load (skeleton META wing_loads)', 'rear wing mount design force, skeleton META wing_loads'};
for k = 1:size(E, 1)
    f = fullfile(dash, E{k, 1}, E{k, 2}); s = fileread(f);
    if ~contains(s, E{k, 3}), fprintf('PATCH %d NOT FOUND in %s\n', k, E{k, 2}); continue, end
    s = strrep(s, E{k, 3}, E{k, 4}); fid = fopen(f, 'w'); fwrite(fid, s); fclose(fid);
end
rehash;
t0 = tic; [app, run] = dashLaunch(false); fprintf('run %s %s, launch %.0f s\n', run.runId, run.status, toc(t0));
drawnow; pause(2);
files = dashSnapshots(app, fullfile(dash, 'snapshots')); fprintf('snapshots %.0f s, status [%s]\n', toc(t0), app.statusText());
delete(app);
dst = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\dash';
for k = 1:numel(files), copyfile(files{k}, dst); d = dir(files{k}); fprintf('%s %d\n', d.name, d.bytes); end
% the real lint's own comment stripping is close to this one: scan every shadow page / viz / view file
deny = {'load', 'readtable', 'save', 'writetable', 'fopen'};
for f = {'pageIntakeExhaust', 'pageAero', 'vizIeLayout', 'vizIeMargins', 'vizAeroMap', 'vizAeroConfigs', 'vizAeroSide', 'viewIntakeExhaust', 'viewAeroPackage'}
    s = regexprep(fileread(which(f{1})), '%[^\n]*', '');
    hit = deny(cellfun(@(n) ~isempty(regexp(s, ['(?<![\w.])' n '\s*\('], 'once')), deny));
    fprintf('%s: %s\n', f{1}, strjoin([hit, {'-'}], ' '));
end
