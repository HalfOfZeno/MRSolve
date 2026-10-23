function SuspensionExplorerApp()
%SUSPENSIONEXPLORERAPP Interactive suspension kinematics viewer.
%
%   Drag the travel slider (or press Play) to watch the 3-D suspension
%   assembly move through bump/droop, pick any output metric from the
%   dropdown to plot it against wheel travel with a live marker showing
%   where you are in the sweep, and switch between the front-left and
%   rear-left corners. A live readout table shows every output at the
%   current step, and a warning banner lights up on any step the solver
%   flagged as over-articulated (see core/robustFzero.m).
%
%   The chrome (panels, header, icon playback button, table readout) and
%   the 3-D view (viz/plotAssembly3D.m) share one palette
%   (viz/vizPalette.m) - inspired by how commercial K&C tools like Lotus
%   Shark and OptimumKinematics present a dashboard around the mechanism,
%   not just a bare plot.
%
%   Run directly:
%       SuspensionExplorerApp
%
%   Written as a single function with nested callbacks (not an App
%   Designer .mlapp) so the whole app is one plain, readable, diffable
%   .m file - nested functions share this function's workspace, which is
%   what lets the callbacks below update the UI without any global state.

thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

pal = vizPalette();

%% ---- Precompute both corners' sweeps once -------------------------------
data = struct();
data.hp.FL = frontHardpoints();
dFL = deriveCornerGeometry(data.hp.FL);
data.sweep.FL = runCornerSweep(data.hp.FL, dFL, linspace(-25, 25, 101), 0);
data.lims.FL = computeSweepBounds(data.hp.FL, data.sweep.FL);

data.hp.RL = rearHardpoints();
dRL = deriveCornerGeometry(data.hp.RL);
data.sweep.RL = runCornerSweep(data.hp.RL, dRL, linspace(-25, 25, 101), 0);
data.lims.RL = computeSweepBounds(data.hp.RL, data.sweep.RL);

metricList  = {'Camber (deg, - = top in)', 'Toe / bump steer (deg, + = toe-out)', 'Caster (deg)', 'KPI (deg, + = top in)', ...
    'Roll centre height (mm)', 'Scrub radius (mm, + = KP inboard)', 'Mechanical trail (mm)', 'Damper motion ratio'};
metricField = {'camberDeg', 'toeDeg', 'casterDeg', 'kpiDeg', 'rcHeight', 'scrubRadius', 'casterTrail', 'motionRatio'};
metricUnit  = {'deg', 'deg', 'deg', 'deg', 'mm', 'mm', 'mm', ''};
% Plain-English "why this matters" text, one per metric, shown in the help
% strip below the 2-D plot - this is the primary place a first-time user
% learns what each output means without leaving the app. See
% docs/THEORY_AND_CODE_GUIDE.md for the full derivation of each one.
metricHelp = { ...
    'Camber gain: how much the wheel''s lean angle changes with travel. Too much and the outside tyre stands up (loses contact patch) in roll; too little and the inside tyre suffers instead.', ...
    'Bump steer: unwanted toe change from wheel travel ALONE, no steering input. Ideally near zero - nonzero bump steer steers the car every time a bump is hit, independent of the driver.', ...
    'Caster: kingpin tilt in the SIDE view. Adds self-centering steering feel and camber gain while steering; too little feels vague, too much adds steering effort.', ...
    'Kingpin inclination (KPI): kingpin tilt in the FRONT view. Works together with caster to set scrub radius and steering-return behaviour.', ...
    'Roll-centre height: where the suspension LINKAGE geometrically resists body roll, before the springs even engage (the "geometric" load-transfer path - see Section 1 of main/runDesignAnalysis.m for how this feeds handling balance).', ...
    'Scrub radius: horizontal offset between the kingpin axis and the tyre contact patch AT THE GROUND. Affects steering effort under braking/traction and kerb-strike steering kick.', ...
    'Mechanical trail: the caster-driven, fore-aft equivalent of scrub radius - a main source of the steering wheel''s self-centering torque.', ...
    'Damper motion ratio: how much the damper moves per mm of wheel travel. Its SQUARE (installRatio) is what converts a spring rate into a wheel rate - see metrics/computeWheelRate.m.'};

nSteps = numel(data.sweep.FL.thetaL);
midStep = findClosestIndex(data.sweep.FL.thetaL, 0);

state = struct('corner', 'FL', 'metricIdx', 1, 'stepIdx', midStep, 'playing', false, 'playDir', 1);

%% ---- Build UI -------------------------------------------------------------
FW = 1240; FH = 760;
fig = uifigure('Name', 'FSAE Suspension Explorer', 'Position', [80 60 FW FH], 'Color', pal.bg);

% ---- Header bar -------------------------------------------------------
headerPanel = uipanel(fig, 'Position', [0 FH-55 FW 55], 'BackgroundColor', pal.ground, 'BorderType', 'none');
uilabel(headerPanel, 'Position', [20 22 600 28], 'Text', 'FSAE SUSPENSION EXPLORER', ...
    'FontColor', pal.text, 'FontSize', 17, 'FontWeight', 'bold');
uilabel(headerPanel, 'Position', [20 4 700 18], 'Text', 'Double-wishbone corner kinematics — drag the travel slider or press Play', ...
    'FontColor', pal.textDim, 'FontAngle', 'italic', 'FontSize', 10);
statusLbl = uilabel(headerPanel, 'Position', [560 16 660 24], 'Text', '', 'FontColor', pal.warn, ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'right');

% ---- Control strip -----------------------------------------------------
ctrlPanel = uipanel(fig, 'Position', [0 FH-103 FW 46], 'BackgroundColor', pal.bg, 'BorderType', 'none');
uilabel(ctrlPanel, 'Position', [18 12 55 22], 'Text', 'Corner:', 'FontColor', pal.text);
cornerDD = uidropdown(ctrlPanel, 'Position', [78 12 150 22], ...
    'Items', {'Front-Left', 'Rear-Left'}, 'ItemsData', {'FL', 'RL'}, ...
    'Value', 'FL', 'ValueChangedFcn', @onCornerChanged, ...
    'BackgroundColor', pal.ground, 'FontColor', pal.text);

uilabel(ctrlPanel, 'Position', [255 12 50 22], 'Text', 'Metric:', 'FontColor', pal.text);
metricDD = uidropdown(ctrlPanel, 'Position', [310 12 250 22], ...
    'Items', metricList, 'ItemsData', num2cell(1:numel(metricList)), ...
    'Value', 1, 'ValueChangedFcn', @onMetricChanged, ...
    'BackgroundColor', pal.ground, 'FontColor', pal.text);

resetBtn = uibutton(ctrlPanel, 'Position', [1055 11 70 24], 'Text', 'Reset', ...
    'ButtonPushedFcn', @onResetPushed, 'BackgroundColor', pal.ground, 'FontColor', pal.text);
playBtn = uibutton(ctrlPanel, 'Position', [1135 11 88 24], 'Text', sprintf('%c Play', 9654), ...
    'ButtonPushedFcn', @onPlayToggled, 'BackgroundColor', pal.accent, 'FontColor', pal.bg, 'FontWeight', 'bold');

% ---- Main content: 3-D view (left), metric + readout (right) -----------
panel3D = uipanel(fig, 'Position', [15 140 630 505], 'Title', '3-D ASSEMBLY VIEW', ...
    'BackgroundColor', pal.ground, 'ForegroundColor', pal.textDim, 'FontWeight', 'bold');
ax3d = uiaxes(panel3D, 'Position', [10 10 610 465]);

panelMetric = uipanel(fig, 'Position', [660 355 565 290], 'Title', 'METRIC VS. WHEEL TRAVEL', ...
    'BackgroundColor', pal.ground, 'ForegroundColor', pal.textDim, 'FontWeight', 'bold');
ax2d = uiaxes(panelMetric, 'Position', [10 75 545 195]);
helpLbl = uilabel(panelMetric, 'Position', [10 8 545 60], 'Text', '', 'FontColor', pal.textDim, ...
    'FontAngle', 'italic', 'WordWrap', 'on', 'VerticalAlignment', 'top');

panelReadout = uipanel(fig, 'Position', [660 140 565 205], 'Title', 'LIVE READOUT', ...
    'BackgroundColor', pal.ground, 'ForegroundColor', pal.textDim, 'FontWeight', 'bold');
resultsTable = uitable(panelReadout, 'Position', [10 10 545 175], ...
    'ColumnName', {'Parameter', 'Value'}, 'ColumnWidth', {230, 295}, 'RowName', {}, ...
    'ColumnEditable', [false false], 'FontName', 'Consolas', ...
    'BackgroundColor', [pal.ground; pal.bg], 'ForegroundColor', pal.text);

% ---- Travel slider ------------------------------------------------------
slider = uislider(fig, 'Position', [60 90 1120 3], 'Limits', [1 nSteps], 'Value', midStep, ...
    'MajorTicks', [], 'FontColor', pal.textDim, 'ValueChangedFcn', @onSliderChanged, 'ValueChangingFcn', @onSliderChanging);

travelLbl = uilabel(fig, 'Position', [15 50 1210 24], 'Text', '', 'FontColor', pal.text, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');

animTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.06, 'TimerFcn', @onTimerTick);
fig.CloseRequestFcn = @onClose;

redraw();

%% ---- Callbacks (nested: share this function's workspace) -----------------
    function onCornerChanged(src, ~)
        state.corner = src.Value;
        n = numel(currentSweep().thetaL);
        slider.Limits = [1 n];
        state.stepIdx = min(state.stepIdx, n);
        slider.Value = state.stepIdx;
        redraw();
    end

    function onMetricChanged(src, ~)
        state.metricIdx = src.Value;
        redraw();
    end

    function onSliderChanged(src, ~)
        state.stepIdx = round(src.Value);
        redraw();
    end

    function onSliderChanging(~, evt)
        state.stepIdx = round(evt.Value);
        redraw();
    end

    function onResetPushed(~, ~)
        mid = findClosestIndex(currentSweep().thetaL, 0);
        state.stepIdx = mid;
        slider.Value = mid;
        redraw();
    end

    function onPlayToggled(~, ~)
        state.playing = ~state.playing;
        if state.playing
            playBtn.Text = sprintf('%c%c Pause', 10074, 10074);
            start(animTimer);
        else
            playBtn.Text = sprintf('%c Play', 9654);
            stop(animTimer);
        end
    end

    function onTimerTick(~, ~)
        n = numel(currentSweep().thetaL);
        nextIdx = state.stepIdx + state.playDir;
        if nextIdx > n || nextIdx < 1
            state.playDir = -state.playDir;   % ping-pong: bump <-> droop
            nextIdx = state.stepIdx + state.playDir;
        end
        state.stepIdx = nextIdx;
        slider.Value = state.stepIdx;
        redraw();
    end

    function onClose(~, ~)
        if isvalid(animTimer)
            stop(animTimer);
            delete(animTimer);
        end
        delete(fig);
    end

%% ---- Shared helpers --------------------------------------------------------
    function sw = currentSweep()
        sw = data.sweep.(state.corner);
    end

    function hp = currentHp()
        hp = data.hp.(state.corner);
    end

    function lims = currentLims()
        lims = data.lims.(state.corner);
    end

    function nm = cornerName()
        if strcmp(state.corner, 'FL'), nm = 'Front-Left'; else, nm = 'Rear-Left'; end
    end

    function s = fmtNum(v, unit)
        if isnan(v)
            s = 'N/A';
        else
            s = strtrim(sprintf('%.2f %s', v, unit));
        end
    end

    function redraw()
        sw = currentSweep(); hp = currentHp();
        idx = state.stepIdx;
        pose = sw.pose{idx};

        % --- 3-D assembly view, fixed axis limits so the camera holds still.
        % plotAssembly3D sets its own palette-driven axes/ground/lighting -
        % nothing here needs to override its styling.
        cla(ax3d);
        plotAssembly3D(hp, pose, sw.thetaBc(idx), ax3d);
        axis(ax3d, currentLims());

        % --- 2-D metric plot with a marker at the current step
        cla(ax2d);
        fld = metricField{state.metricIdx};
        y = sw.(fld);
        t = sw.wheelTravel;
        plot(ax2d, t, y, 'LineWidth', 2, 'Color', pal.plotLine);
        hold(ax2d, 'on');
        if ~isnan(t(idx)) && ~isnan(y(idx))
            plot(ax2d, t(idx), y(idx), 'o', 'MarkerFaceColor', pal.plotMarker, ...
                'MarkerEdgeColor', pal.text, 'MarkerSize', 9, 'LineWidth', 1);
        end
        grid(ax2d, 'on');
        ax2d.Color = pal.axesBg; ax2d.XColor = pal.axisLine; ax2d.YColor = pal.axisLine;
        ax2d.GridColor = pal.gridLine; ax2d.GridAlpha = 0.5;
        xlabel(ax2d, 'Wheel travel (mm)', 'Color', pal.text);
        ylabel(ax2d, metricList{state.metricIdx}, 'Color', pal.text);
        title(ax2d, sprintf('%s vs travel — %s', metricList{state.metricIdx}, cornerName()), 'Color', pal.text);

        % --- plain-English explanation of the selected metric
        helpLbl.Text = metricHelp{state.metricIdx};

        % --- status banner
        if sw.converged(idx)
            statusLbl.Text = '';
        else
            statusLbl.Text = sprintf('⚠ NOT CONVERGED (over-articulation) — %s', strjoin(sw.flags(idx).warnings, '; '));
        end

        % --- numeric readout of every output at this step, as a table
        rows = {
            'theta_L (lower wishbone)', fmtNum(sw.thetaL(idx), 'deg')
            'Wheel travel',             fmtNum(t(idx), 'mm')
            };
        for m = 1:numel(metricList)
            rows(end+1, :) = {metricList{m}, fmtNum(sw.(metricField{m})(idx), metricUnit{m})}; %#ok<AGROW>
        end
        resultsTable.Data = rows;

        travelLbl.Text = sprintf('%s corner   |   theta_L = %.1f deg   |   wheel travel = %s mm', ...
            cornerName(), sw.thetaL(idx), fmtNum(t(idx), ''));
    end

end
