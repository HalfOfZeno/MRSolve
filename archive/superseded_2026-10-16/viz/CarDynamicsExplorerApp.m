function CarDynamicsExplorerApp()
%CARDYNAMICSEXPLORERAPP Interactive "whole car" viewer: drag a lateral-
%   acceleration slider (or press Play) to see the body roll response
%   ripple through all four corners at once, switch between a 4-wheel view
%   and either axle alone (2 wheels), and read off the load-transfer /
%   roll numbers driving what you're looking at.
%
%   Added 2026-09-22: the front wheels now actually turn (a real
%   steering-rack DOF, solved via the closed-loop tie-rod equations, same
%   as computeAckermannSweep.m at the single-corner level) as well as
%   rolling with the body - read core/runLateralGSweep.m's header before
%   trusting the specifics: the TARGET outer-wheel steer angle vs a_y is
%   still an illustrative proportional placeholder (ASSUMED-STEER-1, no
%   real steering-ratio spec exists), but it is now actually ACHIEVED by
%   the solved geometry, not just reported as a reference number.
%
%   Run directly:
%       CarDynamicsExplorerApp

thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

pal = vizPalette();

%% ---- Precompute the lateral-g sweep once ----------------------------------
hpFL = frontHardpoints();
hpRL = rearHardpoints();
vp = vehicleParams();
ayGVec = linspace(-vp.exampleLatAccelG, vp.exampleLatAccelG, 21);
csweep = runLateralGSweep(hpFL, hpRL, vp, ayGVec);
hpFR = mirrorHardpoints(hpFL);
hpRR = mirrorHardpoints(hpRL);

viewModes = {'4 wheels (front + rear)', 'Front axle (2 wheels)', 'Rear axle (2 wheels)'};
viewModeKeys = {'all4', 'front2', 'rear2'};

n = numel(ayGVec);
mid0 = findClosestIndex(ayGVec, 0);
state = struct('stepIdx', mid0, 'viewMode', 'all4', 'playing', false, 'playDir', 1);

%% ---- Build UI --------------------------------------------------------------
FW = 1240; FH = 760;
fig = uifigure('Name', 'FSAE Car Dynamics Explorer', 'Position', [90 50 FW FH], 'Color', pal.bg);

headerPanel = uipanel(fig, 'Position', [0 FH-55 FW 55], 'BackgroundColor', pal.ground, 'BorderType', 'none');
uilabel(headerPanel, 'Position', [20 22 700 28], 'Text', 'FSAE CAR DYNAMICS EXPLORER', ...
    'FontColor', pal.text, 'FontSize', 17, 'FontWeight', 'bold');
uilabel(headerPanel, 'Position', [20 4 900 18], ...
    'Text', 'Quasi-static body-roll + steering-rack response to lateral acceleration — 4 wheels solved through the real linkage (see help panel).', ...
    'FontColor', pal.textDim, 'FontAngle', 'italic', 'FontSize', 10);

ctrlPanel = uipanel(fig, 'Position', [0 FH-103 FW 46], 'BackgroundColor', pal.bg, 'BorderType', 'none');
uilabel(ctrlPanel, 'Position', [18 12 40 22], 'Text', 'View:', 'FontColor', pal.text);
viewDD = uidropdown(ctrlPanel, 'Position', [62 12 220 22], ...
    'Items', viewModes, 'ItemsData', viewModeKeys, 'Value', 'all4', ...
    'ValueChangedFcn', @onViewChanged, 'BackgroundColor', pal.ground, 'FontColor', pal.text);

resetBtn = uibutton(ctrlPanel, 'Position', [1055 11 70 24], 'Text', 'Reset', ...
    'ButtonPushedFcn', @onResetPushed, 'BackgroundColor', pal.ground, 'FontColor', pal.text);
playBtn = uibutton(ctrlPanel, 'Position', [1135 11 88 24], 'Text', sprintf('%c Play', 9654), ...
    'ButtonPushedFcn', @onPlayToggled, 'BackgroundColor', pal.accent, 'FontColor', pal.bg, 'FontWeight', 'bold');

panel3D = uipanel(fig, 'Position', [15 140 750 505], 'Title', '3-D CAR VIEW', ...
    'BackgroundColor', pal.ground, 'ForegroundColor', pal.textDim, 'FontWeight', 'bold');
ax3d = uiaxes(panel3D, 'Position', [10 10 730 465]);

panelReadout = uipanel(fig, 'Position', [780 140 445 505], 'Title', 'LIVE READOUT', ...
    'BackgroundColor', pal.ground, 'ForegroundColor', pal.textDim, 'FontWeight', 'bold');
resultsTable = uitable(panelReadout, 'Position', [10 245 425 240], ...
    'ColumnName', {'Parameter', 'Value'}, 'ColumnWidth', {230, 175}, 'RowName', {}, ...
    'ColumnEditable', [false false], 'FontName', 'Consolas', ...
    'BackgroundColor', [pal.ground; pal.bg], 'ForegroundColor', pal.text);
helpLbl = uilabel(panelReadout, 'Position', [10 10 425 225], 'Text', '', 'FontColor', pal.textDim, ...
    'FontAngle', 'italic', 'WordWrap', 'on', 'VerticalAlignment', 'top');

slider = uislider(fig, 'Position', [60 90 1120 3], 'Limits', [1 n], 'Value', mid0, ...
    'MajorTicks', [], 'FontColor', pal.textDim, 'ValueChangedFcn', @onSliderChanged, 'ValueChangingFcn', @onSliderChanging);
travelLbl = uilabel(fig, 'Position', [15 50 1210 24], 'Text', '', 'FontColor', pal.text, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');

animTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.08, 'TimerFcn', @onTimerTick);
fig.CloseRequestFcn = @onClose;

redraw();

%% ---- Callbacks -------------------------------------------------------------
    function onViewChanged(src, ~)
        state.viewMode = src.Value;
        redraw();
    end
    function onSliderChanged(src, ~)
        state.stepIdx = round(src.Value); redraw();
    end
    function onSliderChanging(~, evt)
        state.stepIdx = round(evt.Value); redraw();
    end
    function onResetPushed(~, ~)
        state.stepIdx = mid0; slider.Value = mid0; redraw();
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
        nextIdx = state.stepIdx + state.playDir;
        if nextIdx > n || nextIdx < 1
            state.playDir = -state.playDir;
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

%% ---- Helpers ---------------------------------------------------------------
    function s = fmtNum(v, unit)
        if isnan(v), s = 'N/A'; else, s = strtrim(sprintf('%.2f %s', v, unit)); end
    end

    function redraw()
        idx = state.stepIdx;
        cFL = struct('hp', hpFL, 'pose', csweep.poseFL{idx}, 'thetaBc', csweep.thetaBcFL(idx));
        cFR = struct('hp', hpFR, 'pose', csweep.poseFR{idx}, 'thetaBc', csweep.thetaBcFR(idx));
        cRL = struct('hp', hpRL, 'pose', csweep.poseRL{idx}, 'thetaBc', csweep.thetaBcRL(idx));
        cRR = struct('hp', hpRR, 'pose', csweep.poseRR{idx}, 'thetaBc', csweep.thetaBcRR(idx));

        corners = struct();
        switch state.viewMode
            case 'all4'
                corners.FL = cFL; corners.FR = cFR; corners.RL = cRL; corners.RR = cRR;
            case 'front2'
                corners.FL = cFL; corners.FR = cFR;
            case 'rear2'
                corners.RL = cRL; corners.RR = cRR;
        end

        cla(ax3d);
        ttl = sprintf('a_y = %.2f g   |   roll = %.2f deg', csweep.ayG(idx), csweep.rollAngleDeg(idx));
        plotCarAssembly3D(corners, ax3d, ttl);

        lt = csweep.loadTransfer{idx};
        rows = {
            'Lateral accel (a_y)', fmtNum(csweep.ayG(idx), 'g')
            'Chassis roll angle', fmtNum(csweep.rollAngleDeg(idx), 'deg')
            'Front share of total lateral load transfer', fmtNum(csweep.pctLLTFront(idx), '%')
            'Rack displacement (front)', fmtNum(csweep.rackFrontMm(idx), 'mm')
            'Outer front wheel steer (solved)', fmtNum(csweep.steerOuterDeg(idx), 'deg')
            'Inner front wheel steer (solved)', fmtNum(csweep.steerInnerDeg(idx), 'deg')
            '--- Front axle ---', ''
            'Geometric LLT (front)', fmtNum(lt.geoFrontN, 'N')
            'Elastic LLT (front)', fmtNum(lt.elasticFrontN, 'N')
            'Outer front wheel load', fmtNum(lt.outerFrontWheelN, 'N')
            'Inner front wheel load', fmtNum(lt.innerFrontWheelN, 'N')
            '--- Rear axle ---', ''
            'Geometric LLT (rear)', fmtNum(lt.geoRearN, 'N')
            'Elastic LLT (rear)', fmtNum(lt.elasticRearN, 'N')
            'Outer rear wheel load', fmtNum(lt.outerRearWheelN, 'N')
            'Inner rear wheel load', fmtNum(lt.innerRearWheelN, 'N')
            };
        resultsTable.Data = rows;

        helpLbl.Text = sprintf(['This view solves body ROLL through the real ' ...
            'suspension linkage at each lateral-g (both axles driven by ONE shared ' ...
            'chassis roll angle from the single-DOF roll model in ' ...
            'metrics/computeLoadTransfer.m), AND a real steering-rack DOF for the front ' ...
            'axle (solved rack displacement that achieves an illustrative target outer-' ...
            'wheel steer angle - see core/runLateralGSweep.m for the full derivation and ' ...
            'its ASSUMED-STEER-# tags). The front wheels visually turn as well as roll. ' ...
            'Positive a_y follows core/runRollSweep.m''s existing thetaL ' ...
            'sign convention.\n\nConverged: FL=%d FR=%d RL=%d RR=%d'], ...
            csweep.convergedFL(idx), csweep.convergedFR(idx), csweep.convergedRL(idx), csweep.convergedRR(idx));

        travelLbl.Text = sprintf('Step %d / %d   |   a_y = %.2f g   |   roll = %.2f deg   |   view: %s', ...
            idx, n, csweep.ayG(idx), csweep.rollAngleDeg(idx), state.viewMode);
    end
end
