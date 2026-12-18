function files = dashSnapshots(app, outDir)
%DASHSNAPSHOTS PNG of every tab of the two shadow pages (18 Nov 2026). Whole window with exportapp; where that fails
% (headless), each axes of the tab with exportgraphics.
if ~isfolder(outDir), mkdir(outDir); end
plan = {'IntakeExhaust', 'tabLayout', 'ie_1_layout', {'axSide', 'axTop'}
    'IntakeExhaust', 'tabMargins', 'ie_2_frame_margins', {'axMargins'}
    'Aero', 'tabMap', 'aero_1_ride_height_map', {'axClA', 'axCoP'}
    'Aero', 'tabScores', 'aero_2_scored_configurations', {'axScores'}
    'Aero', 'tabSide', 'aero_3_side_sketch', {'axSide'}};
files = {};
for k = 1:size(plan, 1)
    app.show(plan{k, 1});
    % hidden window: the shell's page panel keeps its size from before the first layout pass; fit it to its host
    pp = app.pages.(plan{k, 1}).panel; for w = 1:40, drawnow; if pp.Parent.InnerPosition(3) > 600, break, end, pause(0.25); end, pp.Units = 'pixels'; pp.Position = [1 1 pp.Parent.InnerPosition(3:4)]; drawnow;
    if ~isempty(app.statusText()), fprintf('PAGE ERROR %s\n', app.statusText()); end
    ui = app.pages.(plan{k, 1}).ui; ui.tabs.SelectedTab = ui.(plan{k, 2}); drawnow; pause(1);
    f = fullfile(outDir, [plan{k, 3} '.png']);
    try
        exportapp(app.fig, f);
        files{end + 1} = f; %#ok<AGROW>
    catch e
        fprintf('exportapp failed (%s): per-axes export\n', e.message);
        for a = plan{k, 4}
            f = fullfile(outDir, sprintf('%s_%s.png', plan{k, 3}, a{1}));
            exportgraphics(ui.(a{1}), f, 'Resolution', 110); files{end + 1} = f; %#ok<AGROW>
        end
    end
end
end
