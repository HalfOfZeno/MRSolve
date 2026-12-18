cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
dash = fullfile(pwd, 'runs', '_dev', 'dash'); addpath(fullfile(dash, 'code')); addpath(fullfile(dash, 'test'));
E = {'vizIeMargins.m', '(tightest at the bottom)', '(tightest at the top)'
     'vizIeLayout.m', '''LabelHorizontalAlignment'', ''left''', '''LabelHorizontalAlignment'', ''right'''
     'vizIeLayout.m', '    if side, c = it(k).cSide; else, c = it(k).cTop; end', sprintf('    if ~side && strcmp(key{q, 2}, ''throttle''), continue, end      %% hidden under the plenum label in the plan view\n    if side, c = it(k).cSide; else, c = it(k).cTop; end')
     'vizAeroSide.m', 'hFW_mm + 70, sprintf(''X %g to %g'', S.fw.x)', 'hFW_mm - 45, sprintf(''X %g to %g'', S.fw.x)'
     'vizAeroSide.m', 'S.rw.zLow - 45, sprintf(', 'S.rw.zLow + 75, sprintf('};
for k = 1:size(E, 1)
    f = fullfile(dash, 'code', E{k, 1}); s = fileread(f);
    if ~contains(s, E{k, 2}), fprintf('PATCH %d NOT FOUND in %s\n', k, E{k, 1}); continue, end
    s = strrep(s, E{k, 2}, E{k, 3}); fid = fopen(f, 'w'); fwrite(fid, s); fclose(fid);
end
rehash;
[app, run] = dashLaunch(false); fprintf('run %s %s\n', run.runId, run.status);
files = dashSnapshots(app, fullfile(dash, 'snapshots'));
% the 230 mm runner variant and a second map, to exercise the two dropdowns
P = app.pages.IntakeExhaust; app.show('IntakeExhaust'); P.ui.runner.Value = '230'; P.ui.runner.ValueChangedFcn([], []); drawnow;
fprintf('runner 230: %d patches in the side view\n', numel(findobj(P.ui.axSide, 'Type', 'polygon')));
P.ui.runner.Value = '200'; P.ui.runner.ValueChangedFcn([], []);
A = app.pages.Aero; app.show('Aero'); A.ui.map.Value = numel(A.ui.map.Items); A.ui.map.ValueChangedFcn([], []); drawnow;
fprintf('last map: %s | %s\n', A.ui.map.Items{end}, A.ui.axClA.Title.String);
fprintf('status [%s]\n', app.statusText());
delete(app);
dst = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\dash';
for k = 1:numel(files), copyfile(files{k}, dst); end
d = dir(fullfile(dst, '*.png')); fprintf('%s %d\n', d.name, d.bytes); fprintf('\n');
% lint: the rule V scan words on my page / viz / view files
deny = {'load', 'readtable', 'save', 'writetable', 'fopen', 'aero_converged', 'aero_forces', 'fsScoreCar', 'carDerive', 'massProperties'};
for f = {'pageIntakeExhaust', 'pageAero', 'vizIeLayout', 'vizIeMargins', 'vizAeroMap', 'vizAeroConfigs', 'vizAeroSide', 'viewIntakeExhaust', 'viewAeroPackage'}
    s = regexprep(fileread(which(f{1})), '%[^\n]*', '');
    hit = deny(cellfun(@(n) ~isempty(regexp(s, ['(?<![\w.])' n '\s*\('], 'once')), deny));
    fprintf('%s: %s\n', f{1}, strjoin([hit, {'-'}], ' '));
end
