function LTS_GUI()
%LTS_GUI Interactive front-end for the FSAE Lap Time Simulation tool.
%
%   LTS_GUI()
%
% Lets a team member adjust the highest-impact vehicle/setup parameters
% with numeric fields and dropdowns, pick an event, and click Run to see
% lap time / top speed / points score without touching MATLAB code
% directly -- useful for quick "what if we changed X" iteration during a
% design review, or for teammates less comfortable editing .m files.
%
% All parameters here are simple overrides on top of
% vehicle/vehicle_params_default.m (plus driveline/engine nested fields
% that build_vehicle.m's own override mechanism can't reach directly) --
% every field left untouched keeps its normal codebase default. The
% actual simulation call is factored into gui/LTS_GUI_run.m, which has no
% UI code at all and can be called/tested directly from the command line
% (see that file's header) -- this file is only UI plumbing on top of it.
%
% Detail plots (G-G diagram, track map, handling-balance) reuse the
% project's existing plot_gg_diagram.m/plot_track.m/plot_balance.m
% exactly as-is (they open their own classic figure() windows -- they
% were not rewritten to target a uiaxes, to avoid touching working,
% already-verified plotting code for a GUI convenience feature); the
% embedded axes inside this window shows a simple bar-chart summary
% instead.
%
% Setup used to build/verify this file: setup_paths() must have been run
% once in this MATLAB session (same requirement as main_FSAE_LTS.m).

setup_paths();

%% ---- Parameter list: {label, kind, key, defaultVal, tooltip} ----
% kind: 'num' (uieditfield numeric), 'nested_num', or 'nested_dd' (dropdown)
% 'nested_*' keys are applied via LTS_GUI_run's nested_overrides struct
% (driveline/engine fields build_vehicle.m's simple override loop can't
% reach); plain 'num' keys go through top_overrides (top-level
% vehicle_params_default.m fields).
p  = vehicle_params_default();
dl = driveline_params_default();
vehAuto = build_vehicle();            % for the AUTOMATIC launch rpm shown as the default
launchAuto = vehAuto.engine.launch_rpm;

rows = {
    '__SECTION__', 'Mass & geometry', '', [], ''
    'Car mass (kg, no driver)',              'num', 'mass_car',                  p.mass_car,                  ''
    'Driver mass (kg)',                      'num', 'mass_driver',               p.mass_driver,               ''
    'Weight dist. front (0-1)',              'num', 'weight_dist_front',         p.weight_dist_front,         ''
    'CG height (m)',                         'num', 'cg_height',                 p.cg_height,                 ''
    'Roll centre height, front (m)',         'num', 'roll_center_height_front_m',p.roll_center_height_front_m,'0 = treat all lateral transfer as elastic (original model)'
    'Roll centre height, rear (m)',          'num', 'roll_center_height_rear_m', p.roll_center_height_rear_m, '0 = treat all lateral transfer as elastic (original model)'
    'LLTD front (0-1)',                      'num', 'LLTD_front',                p.LLTD_front,                'Front share of ELASTIC lateral load transfer (ARB/spring)'
    'Wheel loaded radius (m)',                'num', 'wheel_radius',              p.wheel_radius,              'Drives BOTH the gearing (RPM-speed relationship) and brake_torque_capacity.m -- the main lever for a 10" vs 13" wheel/tire comparison'
    '__SECTION__', 'Brakes', '', [], ''
    'Brake bias, front (0-1)',               'num', 'brake_bias_front',          p.brake_bias_front,          ''
    'Max pedal force (N)',                   'num', 'brake_pedal_force_max_N',   p.brake_pedal_force_max_N,   ''
    'Pedal ratio',                           'num', 'brake_pedal_ratio',         p.brake_pedal_ratio,         ''
    'Master cyl. bore (in)',                 'num', 'brake_MC_bore_in',          p.brake_MC_bore_in,          ''
    'Pad friction mu',                       'num', 'brake_pad_mu',              p.brake_pad_mu,              ''
    'Rotor diameter (in)',                   'num', 'brake_rotor_diam_in',       p.brake_rotor_diam_in,       ''
    '__SECTION__', 'Tires', '', [], ''
    'Static camber, front (deg)',            'num', 'static_camber_front_deg',   p.static_camber_front_deg,   'Negative = typical FSAE convention'
    'Static camber, rear (deg)',             'num', 'static_camber_rear_deg',    p.static_camber_rear_deg,    ''
    '__SECTION__', 'Driveline / engine', '', [], ''
    'Differential type',                     'nested_dd', 'diff_type',          dl.diff_type,                 ''
    'Diff torque bias ratio',                'nested_num','diff_torque_bias_ratio', dl.diff_torque_bias_ratio,''
    'Launch RPM',                            'nested_num','launch_rpm',          launchAuto,                  'Default = automatic (rpm of peak restricted torque, build_vehicle.m). Change it to force a manual launch rpm.'
    'Final drive ratio',                     'nested_num','final_drive',         dl.final_drive,              'The "main knob" teams change when wheel size changes -- see driveline_params_default.m'
    'Primary reduction',                     'nested_num','primary_reduction',   dl.primary_reduction,        ''
    'Gear ratios (1st..Nth, comma-sep)',     'nested_vec','gear_ratios',         dl.gear_ratios,               'e.g. 2.750, 2.000, 1.632, 1.381, 1.208, 1.083'
    };

nRows = size(rows, 1);

%% ---- Figure + top-level layout ----
fig = uifigure('Name', 'FSAE LTS -- Design GUI', 'Position', [80 60 1180 780]);
mainGrid = uigridlayout(fig, [1 2]);
mainGrid.ColumnWidth = {430, '1x'};
mainGrid.Padding = [8 8 8 8];

%% ---- Left: scrollable parameter panel ----
leftPanel = uipanel(mainGrid, 'Title', 'Vehicle & setup parameters');
inputGrid = uigridlayout(leftPanel, [nRows 2]);
inputGrid.ColumnWidth = {'1.6x', '1x'};
inputGrid.RowHeight = repmat({26}, 1, nRows);
inputGrid.RowSpacing = 4;

fieldHandles = struct(); % key -> uicontrol handle, filled below

for r = 1:nRows
    if strcmp(rows{r,1}, '__SECTION__')
        lbl = uilabel(inputGrid, 'Text', rows{r,2}, 'FontWeight', 'bold', ...
            'FontColor', [0.15 0.35 0.65]);
        lbl.Layout.Row = r; lbl.Layout.Column = [1 2];
        continue
    end
    lblText = rows{r,1};
    kind    = rows{r,2};
    key     = rows{r,3};
    defVal  = rows{r,4};
    tip     = rows{r,5};

    lbl = uilabel(inputGrid, 'Text', lblText);
    lbl.Layout.Row = r; lbl.Layout.Column = 1;
    if ~isempty(tip), lbl.Tooltip = tip; end

    switch kind
        case {'num', 'nested_num'}
            h = uieditfield(inputGrid, 'numeric', 'Value', defVal, 'Limits', [-Inf Inf]);
        case 'nested_dd'
            h = uidropdown(inputGrid, 'Items', {'open', 'lsd', 'locked'}, 'Value', defVal);
        case 'nested_vec'
            h = uieditfield(inputGrid, 'text', 'Value', strtrim(sprintf('%.4g, ', defVal)));
            h.Value = regexprep(h.Value, ',\s*$', ''); % trim trailing comma
        otherwise
            error('LTS_GUI:badKind', 'Unknown row kind ''%s''.', kind);
    end
    h.Layout.Row = r; h.Layout.Column = 2;
    fieldHandles.(key) = struct('handle', h, 'kind', kind);
end

%% ---- Right: controls + results + summary axes ----
rightGrid = uigridlayout(mainGrid, [3 1]);
rightGrid.RowHeight = {70, '1x', 260};
rightGrid.Padding = [0 0 0 0];

% -- Row 1: event / bench / run controls
ctrlPanel = uipanel(rightGrid, 'Title', 'Run');
ctrlGrid = uigridlayout(ctrlPanel, [1 6]);
ctrlGrid.ColumnWidth = {110, 130, 60, 110, 170, 110};

uilabel(ctrlGrid, 'Text', 'Event:');
eventDD = uidropdown(ctrlGrid, 'Items', {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'});
uilabel(ctrlGrid, 'Text', 'Tmin (s):', 'Tooltip', ...
    'Optional: the lowest Corrected Time recorded by ANY team at the competition for this event (D.9.4.1/D.10.4.1/D.11.4.1/D.12.13.1 -- for Endurance, the TOTAL run time, not a lap). Leave blank for raw-time-only output -- this tool cannot know it in advance.');
benchField = uieditfield(ctrlGrid, 'text', 'Value', '', 'Placeholder', 'blank = no score');
plotsCB = uicheckbox(ctrlGrid, 'Text', 'Detail plots', 'Value', false, 'Tooltip', ...
    'Also pop up G-G diagram, track map, and handling-balance plots (existing plot_*.m functions, own windows)');
runBtn = uibutton(ctrlGrid, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @onRun);

% -- Row 2: results text area
resultsArea = uitextarea(rightGrid, 'Editable', 'off', ...
    'Value', {'Set parameters on the left, pick an event, and click Run.'});

% -- Row 3: summary bar chart
ax = uiaxes(rightGrid);
title(ax, 'Lap time (s)');

%% ---- Callback ----
    function onRun(~, ~)
        runBtn.Enable = 'off';
        resultsArea.Value = {'Running...'};
        drawnow;
        try
            [top_overrides, nested_overrides] = collectOverrides();
            event_name = eventDD.Value;

            bench = [];
            tminStr = strtrim(benchField.Value);
            if ~isempty(tminStr)
                tminVal = str2double(tminStr);
                if isnan(tminVal) || tminVal <= 0
                    uialert(fig, 'Tmin must be a positive number (or leave it blank).', 'Invalid Tmin');
                    runBtn.Enable = 'on';
                    return
                end
                bench = struct('Tmin', tminVal);
            end

            out = LTS_GUI_run(top_overrides, nested_overrides, event_name, bench);
            showResults(out);

            if plotsCB.Value
                plot_track(out.track, event_name);
                plot_gg_diagram(out.res, out.ggv, event_name);
                plot_balance(out.ggv, out.veh);
            end
        catch ME
            resultsArea.Value = {'ERROR:', ME.message};
            uialert(fig, ME.message, 'Run failed');
        end
        runBtn.Enable = 'on';
    end

    function [top_overrides, nested_overrides] = collectOverrides()
        top_overrides = struct();
        nested_overrides = struct();
        keys = fieldnames(fieldHandles);
        for i = 1:numel(keys)
            k = keys{i};
            entry = fieldHandles.(k);
            val = entry.handle.Value;
            switch entry.kind
                case 'num'
                    top_overrides.(k) = val;
                case {'nested_num', 'nested_dd'}
                    if strcmp(k, 'launch_rpm') && isequal(val, launchAuto)
                        continue   % untouched -> keep build_vehicle's automatic value (review R1-L10)
                    end
                    nested_overrides.(k) = val;
                case 'nested_vec'
                    parts = strsplit(strtrim(val), {',', ' '});
                    parts = parts(~cellfun(@isempty, parts));
                    nums = str2double(parts);
                    if isempty(nums) || any(isnan(nums))
                        uialert(fig, sprintf('Field "%s" must be a comma-separated list of numbers (got "%s").', k, val), 'Invalid input');
                        error('LTS_GUI:badVec', 'Invalid nested_vec input for %s', k);
                    end
                    nested_overrides.(k) = nums;
            end
        end
    end

    function showResults(out)
        lines = {};
        lines{end+1} = sprintf('Event: %s', out.event_name);
        lines{end+1} = sprintf('Lap time: %.3f s', out.res.lap_time);
        lines{end+1} = sprintf('Top speed: %.1f km/h', out.res.top_speed*3.6);
        if strcmp(out.event_name, 'Endurance')
            lines{end+1} = sprintf('Laps needed: %d  (total %.1f s / %.1f min)', ...
                out.n_laps, out.total_time_s, out.total_time_s/60);
        end
        lines{end+1} = sprintf('Corrected Time: %.3f s', out.pts.T_corrected);
        if isempty(out.pts.Score)
            lines{end+1} = out.pts.note;
        else
            if isfield(out.pts, 'TimeScore') % Endurance
                lines{end+1} = sprintf('Time Score: %.1f, Laps Score: %.1f (assumed linear), Total: %.1f', ...
                    out.pts.TimeScore, out.pts.LapsScore, out.pts.Score);
            else
                lines{end+1} = sprintf('Score: %.1f', out.pts.Score);
            end
        end
        lines{end+1} = '';
        lines{end+1} = sprintf('LLTD_front=%.2f  roll centres f/r=%.3f/%.3f m  brake_bias_front=%.2f', ...
            out.veh.LLTD_front, out.veh.roll_center_height_front_m, out.veh.roll_center_height_rear_m, out.veh.brake_bias_front);
        lines{end+1} = sprintf('diff_type=%s  TBR=%.2f  launch_rpm=%.0f', ...
            out.veh.driveline.diff_type, out.veh.driveline.diff_torque_bias_ratio, out.veh.engine.launch_rpm);
        resultsArea.Value = lines;

        cla(ax);
        bar(ax, categorical({'Lap time'}), out.res.lap_time);
        ylabel(ax, 'seconds');
        title(ax, sprintf('%s: %.3f s', out.event_name, out.res.lap_time));
    end

end
