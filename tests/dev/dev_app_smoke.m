% dev_app_smoke (4 Nov 2026): the dashboard after the MR004 wiring - build the app with figures hidden, open every page and
% every Design sub-tab on the newest design folder, report what errors. No user interaction; deletes the app at the end.
dv = get(groot, 'defaultFigureVisible'); set(groot, 'defaultFigureVisible', 'off');
errs = {};
try
    app = FSAE_SimSuite(); app.fig.Visible = 'off';
    for p = {'Design'}
        try, app.showPage(p{1}); drawnow; fprintf('page %-11s ok\n', p{1}); catch e, errs{end + 1} = sprintf('page %s: %s', p{1}, e.message); end %#ok<SAGROW>
    end
    try
        app.showPage('Design'); app.scanDesignFolders(); L = app.ui.dsList; k = find(strcmp({L.label}, 'MR004'), 1);
        if ~isempty(k), app.onDesignFolder('MR004'); end
        fprintf('design folder: %s\n', app.ui.dsFolder.Value);
        for t = {app.ui.dsTabs.Children.Title}
            try, app.showDesignTab(t{1}); drawnow; fprintf('design tab %-14s ok  %s\n', t{1}, statusOf(app)); printLabels(app);
            catch e, errs{end + 1} = sprintf('design tab %s: %s', t{1}, e.message); end %#ok<SAGROW>
        end
        if isfield(app.ui, 'dsMembersView')
            for v = app.ui.dsMembersView.Items
                try, app.ui.dsMembersView.Value = v{1}; app.drawDsMembers(); drawnow; fprintf('members view %-16s ok\n', v{1});
                catch e, errs{end + 1} = sprintf('members view %s: %s', v{1}, e.message); end %#ok<SAGROW>
            end
        end
    catch e
        errs{end + 1} = ['design: ' e.message];
    end
    delete(app);
catch e
    errs{end + 1} = ['construct: ' getReport(e, 'extended', 'hyperlinks', 'off')];
end
set(groot, 'defaultFigureVisible', dv);
fprintf('APP SMOKE: %d errors\n', numel(errs)); fprintf('  %s\n', errs{:});

function s = statusOf(app)
s = '';
try
    f = fieldnames(app.design.status); v = struct2cell(app.design.status); i = ~cellfun(@isempty, v);
    s = strjoin(strcat(f(i), '=', v(i)), ' ');
catch
end
end

function printLabels(app)
try
    f = fieldnames(app.design.status);
    for i = 1:numel(f)
        st = app.design.status.(f{i});
        if any(strcmp(st, {'error', 'pending'})), fprintf('     [%s %s] %s\n', f{i}, st, app.ui.dsLbl.(f{i}).Text); end
    end
catch
end
end
