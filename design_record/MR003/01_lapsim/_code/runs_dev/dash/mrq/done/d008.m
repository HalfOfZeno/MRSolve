cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
dash = fullfile(pwd, 'runs', '_dev', 'dash'); addpath(fullfile(dash, 'code')); addpath(fullfile(dash, 'test'));
E = {'code', 'pageIntakeExhaust.m', sprintf('        ui.table.ColumnFormat = {''char'', ''bank'', ''char'', ''char'', ''logical'', ''char''};\n'), ''
     'code', 'pageIntakeExhaust.m', 'table({c.check}'', [c.value]'',', 'table({c.check}'', round([c.value]'', 2),'
     'code', 'pageAero.m', 'table({f.quantity}'', [f.value]'',', 'table({f.quantity}'', round([f.value]'', 3),'
     'code', 'viewIntakeExhaust.m', 'sprintf(''inside the surface-envelope plane: %s''', 'sprintf(''perpendicular depth inside the surface-envelope plane: %s'''
     'test', 'dashSnapshots.m', sprintf('    app.show(plan{k, 1});\n'), sprintf(['    app.show(plan{k, 1});\n    %% hidden window: the shell''s page panel keeps its size from before the first layout pass; fit it to its host\n' ...
        '    pp = app.pages.(plan{k, 1}).panel; drawnow; pp.Units = ''pixels''; pp.Position = [1 1 pp.Parent.InnerPosition(3:4)]; drawnow;\n'])};
for k = 1:size(E, 1)
    f = fullfile(dash, E{k, 1}, E{k, 2}); s = strrep(fileread(f), sprintf('\r\n'), newline);
    if ~contains(s, E{k, 3}), fprintf('PATCH %d NOT FOUND in %s\n', k, E{k, 2}); continue, end
    s = strrep(s, E{k, 3}, E{k, 4}); fid = fopen(f, 'w'); fwrite(fid, s); fclose(fid);
end
rehash;
[app, run] = dashLaunch(false); fprintf('run %s %s\n', run.runId, run.status);
files = dashSnapshots(app, fullfile(dash, 'snapshots')); fprintf('%s\n', files{:});
fprintf('status [%s]\n', app.statusText());
delete(app);
