classdef MRSolveLegacyApp < handle
%FSAE_SIMSUITE The FSAE simulator suite app: suspension kinematics ->
% vehicle dynamics -> lap simulation -> scoring -> sweeps -> optimizer, on
% ONE car definition (car/carDefault.m).
%
%   app = MRSolveLegacyApp          launch with the default car
%   app = MRSolveLegacyApp(car)     launch with a car struct
%
% Pages (left navigation, in pipeline order):
%   Vehicle      every parameter with its source tag, hardpoint presets, save/load
%   Suspension   3-D corner / whole-car views, kinematics dashboard, packaging
%   Tires        tyre model curves and parameters
%   Powertrain   engine curves, thrust per gear, brakes
%   Aero         downforce / drag
%   Track        rule tracks, procedural layouts, GPS import
%   Lap Sim      one event or all four, telemetry, G-G, GGV surface, balance, points
%   Sweeps       one-factor-at-a-time sensitivity (tornado chart) on any parameter
%   Optimizer    corner-hardpoint optimizer (opt/optimizeCorner.m)
%   Design       the MR003 / MR004 frame pipeline of reports/<NAME>/: FS 2027 points, frame rules,
%                weldability, frame members, packaging envelopes, unsprung, CAD variable export
%   Rules        the FSAE Rules 2027 check table, exports
%
% The app is a thin layer: everything it computes is available from the
% command line (carDefault, carDerive, runEvent, runAllEvents, checkRules,
% carSensitivity, optimizeCorner) and every plot is a viz/app/viz*.m
% function that draws into any axes.

properties
    car                 % the single source of truth (car/carDefault.m)
    results = []        % last runAllEvents / runEvent output
    lastEvent = 'All'
    customTrack = []    % Track page result (procedural / GPS)
    sweepResults = []
    sweepBase = NaN
    optResult = []
    rulesReport = []
    stability = []      % last stabilitySuite output
    structure = []      % last suspensionStructure output (Suspension > Loads)
    monteCarlo = []     % last monteCarloTracks output (Track > Monte Carlo)
    design = []         % Design page state: reports/<NAME>/ folder, loaded files, per-sub-tab results / status
    stale = struct('kin', true, 'lap', true)
end
properties (SetAccess = private)
    fig                 % the uifigure (read-only handle, e.g. for exportapp)
    ui = struct()       % control handles per page (read-only: tests drive the app through them)
end
properties (Access = private)
    mainGrid; nav; pages; pageNames; status; banner
    colors
end

methods
    function app = MRSolveLegacyApp(car)
        setup();
        if nargin < 1 || isempty(car), car = carDefault(); end
        app.car = car;
        app.colors = vizColors();
        app.buildWindow();
        app.showPage('Vehicle');
        app.setStatus('Ready. Start on the Vehicle page, then Suspension -> Lap Sim.');
    end

    function delete(app)
        if ~isempty(app.fig) && isvalid(app.fig), delete(app.fig); end
    end

    function screenshot(app, file)
        %SCREENSHOT Save the whole window to a PNG (exportapp).
        drawnow; exportapp(app.fig, file);
    end

    %% ------------------------------------------------------------- window
    function buildWindow(app)
        app.fig = uifigure('Name', 'MRSolve (legacy app)', 'Position', [60 40 1500 900]);
        try app.fig.Theme = 'dark'; catch, end
        app.fig.CloseRequestFcn = @(~, ~) delete(app);
        app.mainGrid = uigridlayout(app.fig, [3 2]);
        app.mainGrid.ColumnWidth = {170, '1x'};
        app.mainGrid.RowHeight = {30, '1x', 24};
        app.mainGrid.Padding = [6 6 6 6]; app.mainGrid.RowSpacing = 4;
        % banner (stale state)
        app.banner = uilabel(app.mainGrid, 'Text', '', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        app.banner.Layout.Row = 1; app.banner.Layout.Column = [1 2];
        % navigation
        app.pageNames = {'Vehicle', 'Mass', 'Suspension', 'Tires', 'Powertrain', 'Aero', 'Track', 'Lap Sim', 'Stability', 'Sweeps', 'Optimizer', 'Design', 'Rules'};
        app.nav = uilistbox(app.mainGrid, 'Items', app.pageNames, 'Value', 'Vehicle', 'FontSize', 14, ...
            'ValueChangedFcn', @(s, ~) app.showPage(s.Value));
        app.nav.Layout.Row = 2; app.nav.Layout.Column = 1;
        % status bar
        app.status = uilabel(app.mainGrid, 'Text', '', 'FontColor', [0.6 0.65 0.72]);
        app.status.Layout.Row = 3; app.status.Layout.Column = [1 2];
        % pages (stacked panels)
        app.pages = struct();
        for k = 1:numel(app.pageNames)
            nm = app.pageNames{k};
            p = uipanel(app.mainGrid, 'Title', nm, 'Visible', 'off', 'FontSize', 13, 'FontWeight', 'bold');
            p.Layout.Row = 2; p.Layout.Column = 2;
            app.pages.(app.key(nm)) = p;
        end
        app.buildVehiclePage();
        app.buildMassPage();
        app.buildSuspensionPage();
        app.buildTiresPage();
        app.buildPowertrainPage();
        app.buildAeroPage();
        app.buildTrackPage();
        app.buildLapSimPage();
        app.buildStabilityPage();
        app.buildSweepsPage();
        app.buildOptimizerPage();
        app.buildDesignPage();
        app.buildRulesPage();
        app.refreshBanner();
    end

    function showPage(app, name)
        fn = fieldnames(app.pages);
        for k = 1:numel(fn), app.pages.(fn{k}).Visible = 'off'; end
        app.pages.(app.key(name)).Visible = 'on';
        app.nav.Value = name;
        switch name
            case 'Mass',       app.refreshMassPage();
            case 'Tires',      app.refreshTires();
            case 'Powertrain', app.refreshPowertrain();
            case 'Aero',       app.refreshAero();
            case 'Design',     app.onDesignTab();
        end
    end

    %% --------------------------------------------------------------- Mass
    function buildMassPage(app)
        p = app.pages.mass;
        g = uigridlayout(p, [2 2]); g.RowHeight = {36, '1x'}; g.ColumnWidth = {'1.2x', '1x'};
        tb = uigridlayout(g, [1 5]); tb.Layout.Row = 1; tb.Layout.Column = [1 2]; tb.ColumnWidth = {200, 110, 110, 110, '1x'}; tb.Padding = [0 0 0 0];
        app.ui.massUse = uicheckbox(tb, 'Text', 'derive mass properties from this table', 'Value', true, 'ValueChangedFcn', @(s, ~) app.onMassUse(s.Value));
        uibutton(tb, 'Text', 'Add row', 'ButtonPushedFcn', @(~, ~) app.onMassAddRow());
        uibutton(tb, 'Text', 'Reset table', 'ButtonPushedFcn', @(~, ~) app.onMassReset());
        uibutton(tb, 'Text', 'Export CSV', 'ButtonPushedFcn', @(~, ~) app.onMassExport());
        app.ui.massInfo = uilabel(tb, 'Text', 'Component masses and positions (mm, X rearward from the front axle, Y left, Z up). Edit any cell; PLACEHOLDER rows are estimates to replace with CAD mass properties.');
        app.ui.massTable = uitable(g, 'ColumnName', {'Component', 'kg', 'X', 'Y', 'Z', 'Ixx', 'Iyy', 'Izz', 'Sprung', 'Corner', 'Source'}, 'RowName', {}, ...
            'ColumnEditable', [true true true true true true true true true true true], 'ColumnWidth', {250, 50, 55, 55, 55, 50, 50, 50, 55, 55, 95}, ...
            'CellEditCallback', @(s, e) app.onMassEdit(s, e));
        app.ui.massTable.Layout.Row = 2; app.ui.massTable.Layout.Column = 1;
        rp = uigridlayout(g, [2 1]); rp.Layout.Row = 2; rp.Layout.Column = 2; rp.RowHeight = {'1.3x', '1x'}; rp.Padding = [0 0 0 0];
        app.ui.massAx = uiaxes(rp);
        app.ui.massSummary = uitable(rp, 'ColumnName', {'Quantity', 'Value', 'Units'}, 'RowName', {}, 'ColumnWidth', {260, 100, 70});
    end

    function refreshMassPage(app)
        C = app.car.mass.components; iD = find(strcmpi({C.name}, 'Driver'), 1); if ~isempty(iD), C(iD).mass_kg = app.car.mass.driver_kg; end
        rows = cell(numel(C), 11);
        for k = 1:numel(C)
            rows(k, :) = {C(k).name, C(k).mass_kg, C(k).x_mm, C(k).y_mm, C(k).z_mm, C(k).Ixx_kgm2, C(k).Iyy_kgm2, C(k).Izz_kgm2, logical(C(k).sprung), C(k).corner, C(k).tag};
        end
        app.ui.massTable.Data = rows;
        app.ui.massUse.Value = logical(app.car.mass.useComponents);
        P = massProperties(app.car);
        app.ui.massSummary.Data = {
            'Total mass (car + driver)', sprintf('%.1f', P.total_kg), 'kg'
            'Car mass (no driver)', sprintf('%.1f', P.car_kg), 'kg'
            'CG X from the front axle / Y / Z', sprintf('%.0f / %.0f / %.0f', P.cg_mm), 'mm'
            'Front weight fraction', sprintf('%.3f', P.frontFraction), '-'
            'Sprung mass, sprung CG height', sprintf('%.1f, %.0f', P.sprung_kg, P.sprungCg_mm(3)), 'kg, mm'
            'Yaw inertia Izz (all, about the CG)', sprintf('%.1f', P.Izz_kgm2), 'kg m^2'
            'Roll / pitch inertia (sprung)', sprintf('%.1f / %.1f', P.Ixx_kgm2, P.Iyy_kgm2), 'kg m^2'
            'Unsprung mass FL / FR / RL / RR', sprintf('%.1f / %.1f / %.1f / %.1f', P.unsprung_kg), 'kg'
            'Wheel assembly spin inertia', sprintf('%.3f', P.wheelInertia_kgm2), 'kg m^2'
            'PLACEHOLDER rows', sprintf('%d of %d', P.placeholderRows, numel(C)), ''
            'Model live for this car', app.passStr(logical(app.car.mass.useComponents)), '(a direct scalar edit switches it off)'
            };
        vizMassLayout(app.ui.massAx, app.car);
    end

    function onMassEdit(app, src, ev)
        k = ev.Indices(1); col = ev.Indices(2);
        fields = {'name', 'mass_kg', 'x_mm', 'y_mm', 'z_mm', 'Ixx_kgm2', 'Iyy_kgm2', 'Izz_kgm2', 'sprung', 'corner', 'tag'};
        v = ev.NewData;
        if col >= 2 && col <= 8
            if ischar(v) || isstring(v), v = str2double(v); end
            if isnan(v), src.Data{k, col} = ev.PreviousData; return, end
        elseif col == 9
            v = logical(v);
        end
        app.car.mass.components(k).(fields{col}) = v;
        if col == 2 && strcmpi(app.car.mass.components(k).name, 'Driver'), app.car.mass.driver_kg = v; end
        if col >= 2 && col <= 9 && ~strcmp(app.car.mass.components(k).tag, 'REAL') && col ~= 9, app.car.mass.components(k).tag = 'EDITED'; src.Data{k, 11} = 'EDITED'; end
        app.car = app.rederiveTotals(app.car); app.refreshParamTable(); app.markCarChanged(); app.refreshMassPage();
        app.setStatus(sprintf('mass.components(%d).%s = %s', k, fields{col}, app.fmt(v)));
    end

    function onMassUse(app, on)
        app.car.mass.useComponents = logical(on);
        if on, app.car.mass = rmfield(app.car.mass, 'fromComponents'); end          % re-derive from the table as it stands
        app.car = app.rederiveTotals(app.car); app.refreshParamTable(); app.markCarChanged(); app.refreshMassPage();
    end

    function onMassAddRow(app)
        n = struct('name', 'New component', 'mass_kg', 1, 'x_mm', 800, 'y_mm', 0, 'z_mm', 250, 'Ixx_kgm2', 0, 'Iyy_kgm2', 0, 'Izz_kgm2', 0, 'sprung', true, 'corner', '', 'tag', 'EDITED');
        app.car.mass.components(end+1) = n;
        app.car = app.rederiveTotals(app.car); app.refreshParamTable(); app.markCarChanged(); app.refreshMassPage();
    end

    function onMassReset(app)
        app.car.mass.components = massComponents(); app.car.mass.useComponents = true;
        if isfield(app.car.mass, 'fromComponents'), app.car.mass = rmfield(app.car.mass, 'fromComponents'); end
        app.car = app.rederiveTotals(app.car); app.refreshParamTable(); app.markCarChanged(); app.refreshMassPage();
    end

    function onMassExport(app)
        [f, p] = uiputfile('*.csv', 'Export the component mass table', 'mass_components.csv');
        if isequal(f, 0), return, end
        P = massProperties(app.car); writetable(P.table, fullfile(p, f));
        app.setStatus(['Mass table written to ' fullfile(p, f)]);
    end

    function setStatus(app, msg)
        app.status.Text = [char(datetime('now', 'Format', 'HH:mm:ss')) '  ' msg]; drawnow limitrate
    end

    function refreshBanner(app)
        if app.stale.kin
            app.banner.Text = 'Car changed: kinematics not yet solved for this geometry/setup - run Suspension > Solve kinematics (Lap Sim will do it automatically).';
            app.banner.FontColor = [1 0.75 0.3];
        elseif app.stale.lap
            app.banner.Text = 'Kinematics up to date. Lap-sim results are stale - run Lap Sim.';
            app.banner.FontColor = [0.55 0.8 1];
        else
            app.banner.Text = 'Kinematics and lap-sim results are up to date for the current car.';
            app.banner.FontColor = [0.4 0.85 0.55];
        end
    end

    function markCarChanged(app)
        if isfield(app.car, 'derived'), app.car = rmfield(app.car, 'derived'); end
        app.stale.kin = true; app.stale.lap = true; app.results = []; app.structure = [];
        app.refreshBanner();
    end

    function out = runWithProgress(app, fn, ttl)
        % fn(progress) where progress(frac, msg); cancel via the dialog
        dlg = uiprogressdlg(app.fig, 'Title', ttl, 'Message', 'Starting', 'Cancelable', 'on', 'Value', 0);
        prog = @(f, m) app.progressTick(dlg, f, m);
        try
            out = fn(prog);
        catch ME
            close(dlg);
            if strcmp(ME.identifier, 'FSAE:cancel')
                app.setStatus('Cancelled.'); out = []; return
            end
            uialert(app.fig, ME.message, 'Run failed');
            app.setStatus(['Error: ' ME.message]);
            out = []; return
        end
        close(dlg);
    end

    function progressTick(~, dlg, f, m)
        if dlg.CancelRequested, error('FSAE:cancel', 'Cancelled by user'); end
        dlg.Value = max(0, min(1, f)); dlg.Message = m; drawnow limitrate
    end

    function ensureDerived(app, level)
        if nargin < 2, level = 'standard'; end
        if app.stale.kin || ~isfield(app.car, 'derived') || app.car.derived.levelIdx < find(strcmp(level, {'quick', 'standard', 'full'}))
            app.car = carDerive(app.car, level);
            app.stale.kin = false;
            app.refreshBanner();
            app.refreshDerivedTable();
        end
    end

    %% ------------------------------------------------------------ Vehicle
    function buildVehiclePage(app)
        p = app.pages.vehicle;
        g = uigridlayout(p, [2 2]); g.ColumnWidth = {'1.5x', '1x'}; g.RowHeight = {44, '1x'};
        % toolbar
        tb = uigridlayout(g, [1 7]); tb.Layout.Row = 1; tb.Layout.Column = [1 2];
        tb.ColumnWidth = {110, 320, 120, 100, 100, 130, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'Hardpoint set:');
        [names, ~] = hardpointPresets();
        app.ui.hpPreset = uidropdown(tb, 'Items', names, 'ValueChangedFcn', @(s, ~) app.onPreset(s.Value));
        uibutton(tb, 'Text', 'Load car...', 'ButtonPushedFcn', @(~, ~) app.onLoadCar());
        uibutton(tb, 'Text', 'Save car...', 'ButtonPushedFcn', @(~, ~) app.onSaveCar());
        uibutton(tb, 'Text', 'Reset', 'ButtonPushedFcn', @(~, ~) app.onResetCar());
        uibutton(tb, 'Text', 'Solve kinematics', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onSolveKinematics('standard'));
        uilabel(tb, 'Text', 'Edit any Value cell; tags: REAL / DERIVED / TARGET / PLACEHOLDER / FIXED', 'FontColor', [0.6 0.65 0.72]);
        % parameter table
        R = carRegistry();
        vals = arrayfun(@(k) app.fmt(getNested(app.car, char(R.path(k)), NaN)), 1:height(R), 'UniformOutput', false)';   % 15 Nov 2026: NaN default - optional registry rows (TC slip target, tyre pressure) exist only when set
        T = table(R.group, R.label, vals, R.units, R.tag, R.tip, 'VariableNames', {'Group', 'Parameter', 'Value', 'Units', 'Source', 'Notes'});
        app.ui.paramTable = uitable(g, 'Data', T, 'ColumnEditable', [false false true false false false], ...
            'ColumnWidth', {80, 210, 80, 60, 95, 'auto'}, 'CellEditCallback', @(s, e) app.onParamEdit(s, e), 'RowName', {});
        app.ui.paramTable.Layout.Row = 2; app.ui.paramTable.Layout.Column = 1;
        app.ui.paramPaths = R.path; app.ui.paramLo = R.lo; app.ui.paramHi = R.hi;
        s = uistyle('FontColor', [1 0.6 0.4]); addStyle(app.ui.paramTable, s, 'cell', [find(R.tag == "PLACEHOLDER"), 5*ones(nnz(R.tag == "PLACEHOLDER"), 1)]);
        s = uistyle('FontColor', [0.45 0.85 0.55]); addStyle(app.ui.paramTable, s, 'cell', [find(R.tag == "REAL"), 5*ones(nnz(R.tag == "REAL"), 1)]);
        s = uistyle('FontColor', [0.55 0.75 1]); addStyle(app.ui.paramTable, s, 'cell', [find(R.tag == "DERIVED"), 5*ones(nnz(R.tag == "DERIVED"), 1)]);
        % derived readout
        rp = uipanel(g, 'Title', 'Derived from the hardpoints (car.derived)'); rp.Layout.Row = 2; rp.Layout.Column = 2;
        rg = uigridlayout(rp, [1 1]); rg.Padding = [2 2 2 2];
        app.ui.derivedTable = uitable(rg, 'ColumnName', {'Quantity', 'Front', 'Rear', 'Units'}, 'RowName', {}, 'ColumnWidth', {230, 80, 80, 70});
        app.refreshDerivedTable();
    end

    function refreshParamTable(app)
        R = carRegistry();
        for k = 1:height(R)
            app.ui.paramTable.Data.Value{k} = app.fmt(getNested(app.car, char(R.path(k)), NaN));
        end
    end

    function refreshDerivedTable(app)
        if ~isfield(app.car, 'derived')
            app.ui.derivedTable.Data = {'(not solved yet - press Solve kinematics)', '', '', ''}; return
        end
        d = app.car.derived;
        rows = {
            'Motion ratio at ride (damper/wheel)', d.motionRatioFront, d.motionRatioRear, '-'
            'Wheel rate', d.wheelRateFront_Npmm, d.wheelRateRear_Npmm, 'N/mm'
            'Roll stiffness (springs + ARB)', d.KphiFront_NmPerDeg, d.KphiRear_NmPerDeg, 'N m/deg'
            'Front roll-stiffness share (LLTD)', 100*d.LLTD_front, 100*(1-d.LLTD_front), '%'
            'Roll gradient', d.rollGradient_degPerG, NaN, 'deg/g'
            'Roll-centre height at ride', 1000*d.rcHeightFront_m, 1000*d.rcHeightRear_m, 'mm'
            'Roll-camber coefficient', d.rollCamberCoeffFront, d.rollCamberCoeffRear, 'deg/deg'
            'Roll steer', d.rollSteerFront_degPerDeg, d.rollSteerRear_degPerDeg, 'deg/deg'
            'Ride frequency (tyre in series)', d.rideFreqFront_Hz, d.rideFreqRear_Hz, 'Hz'
            'Usable wheel travel (V.3.1.1 >= 50)', d.usableTravelFront_mm, d.usableTravelRear_mm, 'mm'
            'Link-to-tyre clearance (worst)', d.packagingFront.minClearanceMm, d.packagingRear.minClearanceMm, 'mm'
            'Side-impact keep-out clearance (worst)', d.chassisSIS.worstClearanceMm, NaN, 'mm'
            'Mechanical trail at ride', getfield_or(d, 'trailFront_mm', NaN), getfield_or(d, 'trailRear_mm', NaN), 'mm'
            'Kingpin length', lk(d, 'Front', 'kingpinLengthMm'), lk(d, 'Rear', 'kingpinLengthMm'), 'mm'
            'Wishbone apex angle upper / lower', lk2(d, 'Front', 'apexDeg'), lk2(d, 'Rear', 'apexDeg'), 'deg'
            'Pivot inclination upper / lower', lk2(d, 'Front', 'pivotInclinationDeg'), lk2(d, 'Rear', 'pivotInclinationDeg'), 'deg'
            'Camber change over 25 mm heave', lk(d, 'Front', 'heaveCamberDeg'), lk(d, 'Rear', 'heaveCamberDeg'), 'deg'
            'Suspension ground clearance over travel', lk(d, 'Front', 'groundClearanceMm'), lk(d, 'Rear', 'groundClearanceMm'), 'mm'
            'Outer-wheel steer at full lock', d.maxSteerOuter_deg, NaN, 'deg'
            'Inner-wheel steer at full lock', getfield_or(d, 'maxSteerInner_deg', NaN), NaN, 'deg'
            'Kinematics solve time', d.solveTime_s, NaN, 's'
            };
        for k = 1:size(rows, 1), rows{k, 2} = app.fmt(rows{k, 2}); rows{k, 3} = app.fmt(rows{k, 3}); end
        app.ui.derivedTable.Data = rows;
    end

    function onParamEdit(app, src, ev)
        k = ev.Indices(1);
        path = char(app.ui.paramPaths(k));
        new = ev.NewData; if ischar(new) || isstring(new), new = str2double(new); end
        if isnan(new)
            uialert(app.fig, 'Value must be a number.', 'Invalid'); src.Data.Value{k} = ev.PreviousData; return
        end
        if new < app.ui.paramLo(k) || new > app.ui.paramHi(k)
            uialert(app.fig, sprintf('%s should be within [%g, %g].', path, app.ui.paramLo(k), app.ui.paramHi(k)), 'Out of range (kept anyway)', 'Icon', 'warning');
        end
        app.car = setNested(app.car, path, new);
        if strcmp(path, 'mass.useComponents') && new && isfield(app.car.mass, 'fromComponents'), app.car.mass = rmfield(app.car.mass, 'fromComponents'); end   % re-derive from the table as it stands
        app.car = app.rederiveTotals(app.car);
        app.refreshParamTable();
        app.markCarChanged();
        app.refreshDerivedTable();
        app.setStatus(sprintf('%s = %s', path, app.fmt(new)));
    end

    function car = rederiveTotals(~, car)
        car = carRederiveTotals(car);
    end

    function onPreset(app, name)
        [names, loaders] = hardpointPresets();
        k = find(strcmp(names, name), 1);
        [hpF, hpR] = loaders{k}();
        app.car.geometry.hpFront = hpF; app.car.geometry.hpRear = hpR;
        geo = deriveVehicleGeometry(hpF, hpR);
        app.car.geometry.wheelbase_m = geo.wheelbase/1000; app.car.geometry.trackFront_m = geo.trackFront/1000;
        app.car.geometry.trackRear_m = geo.trackRear/1000; app.car.geometry.wheelbaseBallJoint_mm = geo.wheelbaseBallJointMm;
        app.car = app.rederiveTotals(app.car);
        app.refreshParamTable(); app.markCarChanged(); app.refreshDerivedTable();
        app.setStatus(['Hardpoint set: ' name]);
    end

    function onResetCar(app)
        app.car = carDefault(); app.ui.hpPreset.Value = app.ui.hpPreset.Items{1};
        app.refreshParamTable(); app.markCarChanged(); app.refreshDerivedTable();
        app.setStatus('Car reset to carDefault().');
    end

    function onSaveCar(app)
        [f, pth] = uiputfile('*.mat', 'Save car', 'car.mat'); if isequal(f, 0), return, end
        car = app.car; if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
        save(fullfile(pth, f), 'car');
        app.setStatus(['Saved ' fullfile(pth, f)]);
    end

    function onLoadCar(app)
        [f, pth] = uigetfile('*.mat', 'Load car'); if isequal(f, 0), return, end
        S = load(fullfile(pth, f));
        if ~isfield(S, 'car'), uialert(app.fig, 'File has no ''car'' variable.', 'Load failed'); return, end
        app.car = S.car; app.refreshParamTable(); app.markCarChanged(); app.refreshDerivedTable();
        app.setStatus(['Loaded ' fullfile(pth, f)]);
    end

    function onSolveKinematics(app, level)
        if nargin < 2, level = 'standard'; end
        app.stale.kin = true;
        out = app.runWithProgress(@(prog) app.solveKin(prog, level), 'Solving suspension kinematics');
        if isempty(out), return, end
        app.refreshSuspensionPage();
        app.setStatus(sprintf('Kinematics solved (%s) in %.1f s.', level, app.car.derived.solveTime_s));
    end

    function ok = solveKin(app, prog, level)
        prog(0.1, 'Corner sweeps, roll model, packaging, rules...');
        app.car = carDerive(app.car, level, true);
        app.stale.kin = false; app.refreshBanner(); app.refreshDerivedTable();
        prog(1, 'Done'); ok = true;
    end

    %% --------------------------------------------------------- Suspension
    function buildSuspensionPage(app)
        p = app.pages.suspension;
        g = uigridlayout(p, [2 1]); g.RowHeight = {40, '1x'};
        tb = uigridlayout(g, [1 8]); tb.ColumnWidth = {120, 120, 110, 130, 130, 100, 110, '1x'}; tb.Padding = [0 0 0 0];
        uibutton(tb, 'Text', 'Solve (standard)', 'ButtonPushedFcn', @(~, ~) app.onSolveKinematics('standard'));
        uibutton(tb, 'Text', 'Solve (full grid)', 'ButtonPushedFcn', @(~, ~) app.onSolveKinematics('full'));
        uibutton(tb, 'Text', 'Export PNGs', 'ButtonPushedFcn', @(~, ~) app.exportPage('suspension'));
        uibutton(tb, 'Text', 'Export CAD .xlsx', 'Tooltip', 'Hardpoints to the team''s Suspension Hardpoints.xlsx layout (coordinates + SolidWorks global variables)', 'ButtonPushedFcn', @(~, ~) app.onExportCad());
        uibutton(tb, 'Text', 'Import CAD .xlsx', 'Tooltip', 'Read hardpoints back from a CAD spreadsheet (replaces the current geometry; derived results go stale)', 'ButtonPushedFcn', @(~, ~) app.onImportCad());
        uibutton(tb, 'Text', 'Drawings', 'Tooltip', 'Dimensioned corner drawings (three views, coordinate table, tube schedule) as PNG + PDF into reports/drawings_<date>/', 'ButtonPushedFcn', @(~, ~) app.onExportDrawings());
        uibutton(tb, 'Text', 'Setup sheet', 'Tooltip', 'Springs, ARBs, dampers, alignment, brakes, driveline, aero, tyres as .xlsx + .md into reports/', 'ButtonPushedFcn', @(~, ~) app.onSetupSheet());
        uilabel(tb, 'Text', '');
        tabs = uitabgroup(g);
        % --- Corner tab
        t1 = uitab(tabs, 'Title', 'Corner (3-D)');
        g1 = uigridlayout(t1, [2 1]); g1.RowHeight = {36, '1x'};
        c1 = uigridlayout(g1, [1 6]); c1.ColumnWidth = {90, 90, 60, '1x', 60, '1x'}; c1.Padding = [0 0 0 0];
        uilabel(c1, 'Text', 'Corner:'); app.ui.cornerDD = uidropdown(c1, 'Items', {'Front', 'Rear'}, 'ValueChangedFcn', @(~, ~) app.refreshCorner());
        uilabel(c1, 'Text', 'bump/droop:'); app.ui.thetaSlider = uislider(c1, 'Limits', [-25 25], 'Value', 0, 'ValueChangedFcn', @(~, ~) app.refreshCorner());
        uilabel(c1, 'Text', 'rack [mm]:'); app.ui.rackSlider = uislider(c1, 'Limits', [-40 40], 'Value', 0, 'ValueChangedFcn', @(~, ~) app.refreshCorner());
        app.ui.cornerAx = uiaxes(g1);
        % --- Whole car tab
        t2 = uitab(tabs, 'Title', 'Whole car');
        g2 = uigridlayout(t2, [2 1]); g2.RowHeight = {36, '1x'};
        c2 = uigridlayout(g2, [1 5]); c2.ColumnWidth = {110, '1x', 100, 100, 120}; c2.Padding = [0 0 0 0];
        uilabel(c2, 'Text', 'Lateral g:'); app.ui.aySlider = uislider(c2, 'Limits', [-1.8 1.8], 'Value', 1.2);
        app.ui.carView = uidropdown(c2, 'Items', {'all', 'front', 'rear'});
        uibutton(c2, 'Text', 'Solve pose', 'ButtonPushedFcn', @(~, ~) app.refreshCar());
        uilabel(c2, 'Text', '(rolled + steered)');
        app.ui.carAx = uiaxes(g2);
        % --- Kinematics dashboard tab
        t3 = uitab(tabs, 'Title', 'Kinematics vs travel');
        app.ui.kinPanel = uipanel(t3, 'BorderType', 'none'); app.ui.kinPanel.Position = [0 0 1 1]; app.ui.kinPanel.Units = 'normalized';
        % --- Packaging tab
        t4 = uitab(tabs, 'Title', 'Packaging (clearance maps)');
        g4 = uigridlayout(t4, [1 2]);
        app.ui.pkgAxF = uiaxes(g4); app.ui.pkgAxR = uiaxes(g4);
        % --- Render tab (8 Oct 2026): the shaded design-review picture
        t5 = uitab(tabs, 'Title', 'Render');
        g5 = uigridlayout(t5, [2 1]); g5.RowHeight = {36, '1x'};
        c5 = uigridlayout(g5, [1 7]); c5.ColumnWidth = {70, 70, 70, 70, 110, 120, '1x'}; c5.Padding = [0 0 0 0];
        for v = {'iso', 'front', 'side', 'top'}
            uibutton(c5, 'Text', v{1}, 'ButtonPushedFcn', @(~, ~) app.refreshRender(v{1}));
        end
        app.ui.renderEnvelope = uicheckbox(c5, 'Text', 'envelope', 'Value', true, 'ValueChangedFcn', @(~, ~) app.refreshRender());
        uibutton(c5, 'Text', 'Export 4 views', 'Tooltip', 'design_iso / front / side / top PNGs into reports/render_<date>/', 'ButtonPushedFcn', @(~, ~) app.onExportRender());
        app.ui.renderInfo = uilabel(c5, 'Text', 'Shaded render of every corner at ride height with the chassis envelope (viz/app/vizRenderDesign.m).');
        app.ui.renderAx = uiaxes(g5); app.ui.renderView = 'iso';
        % --- Steering tab: inner / outer steer vs rack with ideal Ackermann and the hairpin line
        t6 = uitab(tabs, 'Title', 'Steering');
        g6 = uigridlayout(t6, [3 1]); g6.RowHeight = {'1x', 96, 150};
        app.ui.steerAx = uiaxes(g6);
        app.ui.steerLines = uitextarea(g6, 'Editable', 'off', 'Value', {'Steering system summary (steering/steeringSystem.m) appears after the sweep.'});
        app.ui.steerRules = uitable(g6, 'ColumnName', {'Rule', 'Requirement', 'Value', 'Pass'}, 'ColumnWidth', {80, 360, 300, 50});
        % --- Loads tab (14 Oct 2026): load cases -> member forces -> tube schedule
        t7 = uitab(tabs, 'Title', 'Loads');
        g7 = uigridlayout(t7, [2 1]); g7.RowHeight = {36, '1x'};
        c7 = uigridlayout(g7, [1 5]); c7.ColumnWidth = {130, 90, 60, 90, '1x'}; c7.Padding = [0 0 0 0];
        uibutton(c7, 'Text', 'Compute loads', 'Tooltip', 'Load cases from the lap sim (GGV peaks, reused when the lap sim has run) + bump / curb design cases; member forces at the loaded pose; tube schedule (structure/suspensionStructure.m)', 'ButtonPushedFcn', @(~, ~) app.onComputeLoads());
        uilabel(c7, 'Text', 'Corner:'); app.ui.loadsCorner = uidropdown(c7, 'Items', {'front', 'rear'}, 'ValueChangedFcn', @(~, ~) app.refreshLoads());
        uilabel(c7, 'Text', '');
        app.ui.loadsInfo = uilabel(c7, 'Text', 'Not computed yet.');
        lt = uitabgroup(g7);
        app.ui.loadsTubes = uitable(uigridlayout(uitab(lt, 'Title', 'Tube schedule'), [1 1]));
        app.ui.loadsForces = uitable(uigridlayout(uitab(lt, 'Title', 'Member forces by case'), [1 1]));
        app.ui.loadsPickups = uitable(uigridlayout(uitab(lt, 'Title', 'Chassis pickups'), [1 1]));
        app.ui.loadsCases = uitable(uigridlayout(uitab(lt, 'Title', 'Load cases'), [1 1]));
        app.ui.suspTabs = tabs;
        tabs.SelectionChangedFcn = @(~, ~) app.onSuspTabChanged();
    end

    function onSuspTabChanged(app)
        switch app.ui.suspTabs.SelectedTab.Title
            case 'Render', if isempty(app.ui.renderAx.Children), app.refreshRender(); end
            case 'Steering', if isempty(app.ui.steerAx.Children), app.refreshSteer(); end
        end
    end

    function refreshRender(app, viewName)
        if nargin > 1 && ~isempty(viewName), app.ui.renderView = viewName; end
        try
            vizRenderDesign(app.ui.renderAx, app.car, struct('view', app.ui.renderView, 'theme', 'dark', 'envelope', logical(app.ui.renderEnvelope.Value)));
        catch ME
            uialert(app.fig, ME.message, 'Render failed');
        end
    end

    function refreshSteer(app)
        try
            vizSteerSweep(app.ui.steerAx, app.car);
            S = steeringSystem(app.car);
            app.ui.steerLines.Value = S.lines(:);
            app.ui.steerRules.Data = S.rules;
        catch ME
            uialert(app.fig, ME.message, 'Steering sweep failed');
        end
    end

    function onComputeLoads(app)
        o = struct();
        if ~isempty(app.results) && isfield(app.results, 'veh') && isfield(app.results, 'ggv')
            o.veh = app.results.veh; o.ggv = app.results.ggv;
        end
        S = app.runWithProgress(@(prog) app.computeLoads(prog, o), 'Suspension loads (load cases -> member forces -> tubes)');
        if isempty(S), return, end
        app.structure = S;
        app.refreshLoads();
    end

    function S = computeLoads(app, prog, o)
        prog(0.1, 'Load cases from the lap sim (GGV) and the design factors ...');
        S = suspensionStructure(app.car, o);
        prog(1, 'Done');
    end

    function refreshLoads(app)
        S = app.structure; if isempty(S), return, end
        C = S.(app.ui.loadsCorner.Value);
        app.ui.loadsTubes.Data = C.tubes; app.ui.loadsTubes.ColumnName = C.tubes.Properties.VariableNames;
        app.ui.loadsForces.Data = C.perCase; app.ui.loadsForces.ColumnName = C.perCase.Properties.VariableNames;
        app.ui.loadsPickups.Data = C.pickups; app.ui.loadsPickups.ColumnName = C.pickups.Properties.VariableNames;
        rows = arrayfun(@(c) {c.name, c.kind, c.V_mps * 3.6, c.ax / 9.81, c.ay / 9.81, c.corners.FL(3), c.corners.FR(3), c.corners.RL(3), c.corners.RR(3)}, S.cases, 'UniformOutput', false);
        app.ui.loadsCases.Data = vertcat(rows{:});
        app.ui.loadsCases.ColumnName = {'Case', 'Kind', 'V [km/h]', 'ax [g]', 'ay [g]', 'Fz FL [N]', 'Fz FR [N]', 'Fz RL [N]', 'Fz RR [N]'};
        app.ui.loadsInfo.Text = strjoin(S.summary, '  |  ');
        if ~isempty(C.note), app.ui.loadsInfo.Text = [app.ui.loadsInfo.Text '  |  ' strjoin(C.note, '; ')]; end
    end

    function onExportDrawings(app)
        folder = fullfile(suiteRootDir(), 'reports', ['drawings_' char(datetime('now', 'Format', 'yyyy-MM-dd_HHmm'))]);
        o = struct(); if ~isempty(app.structure), o.structure = app.structure; end
        try
            files = exportDrawings(app.car, folder, o);
            app.setStatus(sprintf('%d drawing files written to %s', numel(files), folder));
        catch ME
            uialert(app.fig, ME.message, 'Drawings failed');
        end
    end

    function onSetupSheet(app)
        try
            out = setupSheet(app.car);
            app.setStatus(['Setup sheet written: ' out.file ' (+ .md)']);
        catch ME
            uialert(app.fig, ME.message, 'Setup sheet failed');
        end
    end

    function onExportRender(app)
        folder = fullfile(suiteRootDir(), 'reports', ['render_' char(datetime('now', 'Format', 'yyyy-MM-dd_HHmm'))]);
        files = vizRenderViews(app.car, folder, struct('theme', 'light', 'envelope', logical(app.ui.renderEnvelope.Value)));
        app.ui.renderInfo.Text = sprintf('%d views written to %s', numel(files), folder);
        app.setStatus(['Render views written to ' folder]);
    end

    function refreshSuspensionPage(app)
        app.refreshCorner();
        if ~isempty(app.ui.renderAx.Children), app.refreshRender(); end
        if ~isempty(app.ui.steerAx.Children), app.refreshSteer(); end
        if isfield(app.car, 'derived')
            delete(app.ui.kinPanel.Children);
            vizKinematicsDashboard(app.ui.kinPanel, app.car.derived);
            d = app.car.derived; [hpF, hpR] = carHardpoints(app.car);
            if isfinite(d.packagingFront.minClearanceMm)
                vizClearanceHeatmap(app.ui.pkgAxF, hpF, d.packagingFront, [-d.strokeFront.usableDroopMm d.strokeFront.usableBumpMm]);
                vizClearanceHeatmap(app.ui.pkgAxR, hpR, d.packagingRear, [-d.strokeRear.usableDroopMm d.strokeRear.usableBumpMm]);
            end
        end
    end

    function refreshCorner(app)
        [hpF, hpR] = carHardpoints(app.car);
        if strcmp(app.ui.cornerDD.Value, 'Front'), hp = hpF; rack = app.ui.rackSlider.Value; else, hp = hpR; rack = 0; end
        out = vizCornerScene(app.ui.cornerAx, hp, carToVp(app.car), app.ui.thetaSlider.Value, rack, true);
        if out.flags.converged
            [cam, toe] = computeCamberToe(out.pose.spinAxis, hp.side);
            title(app.ui.cornerAx, sprintf('%s corner   thetaL %.1f deg   rack %.1f mm   travel %.1f mm   camber %.2f deg   toe %.2f deg', ...
                hp.corner, app.ui.thetaSlider.Value, rack, out.pose.wheelCenter(3) - hp.wheel.center0(3), cam, toe));
        else
            title(app.ui.cornerAx, 'pose did not converge (over-articulated)');
        end
    end

    function refreshCar(app)
        try
            vizCarScene(app.ui.carAx, app.car, app.ui.aySlider.Value, app.ui.carView.Value);
        catch ME
            uialert(app.fig, ME.message, 'Whole-car solve failed');
        end
    end

    %% -------------------------------------------------------------- Tires
    function buildTiresPage(app)
        p = app.pages.tires;
        g = uigridlayout(p, [2 1]); g.RowHeight = {'1x', '1.2x'};
        app.ui.tireTable = app.groupTable(g, 'Tires');
        app.ui.tirePanel = uipanel(g, 'BorderType', 'none');
    end
    function refreshTires(app)
        delete(app.ui.tirePanel.Children); vizTires(app.ui.tirePanel, app.car.tires);
    end

    %% --------------------------------------------------------- Powertrain
    function buildPowertrainPage(app)
        p = app.pages.powertrain;
        g = uigridlayout(p, [3 2]); g.RowHeight = {'1x', '1.2x', 90}; g.ColumnWidth = {'1x', '1x'};
        app.ui.ptTable = app.groupTable(g, 'Powertrain');
        app.ui.brakeTable = app.groupTable(g, 'Brakes');
        app.ui.ptPanel = uipanel(g, 'BorderType', 'none'); app.ui.ptPanel.Layout.Row = 2; app.ui.ptPanel.Layout.Column = [1 2];
        app.ui.ptSpec = uitextarea(g, 'Editable', 'off', 'Value', {'Driveline spec (powertrain/drivelineSpec.m): sprockets, chain, gear speeds, differential, half-shaft angles.'});
        app.ui.ptSpec.Layout.Row = 3; app.ui.ptSpec.Layout.Column = [1 2];
    end
    function refreshPowertrain(app)
        delete(app.ui.ptPanel.Children);
        try
            veh = build_vehicle(app.car); vizPowertrain(app.ui.ptPanel, veh);
        catch ME, app.setStatus(['Powertrain plot: ' ME.message]);
        end
        try
            o = struct(); if ~isempty(app.results) && isfield(app.results, 'summary'), o.results = app.results; end
            S = drivelineSpec(app.car, o); app.ui.ptSpec.Value = S.lines(:);
        catch ME, app.ui.ptSpec.Value = {['Driveline spec: ' ME.message]};
        end
    end

    %% --------------------------------------------------------------- Aero
    function buildAeroPage(app)
        p = app.pages.aero;
        g = uigridlayout(p, [2 2]); g.ColumnWidth = {'1x', '1.5x'}; g.RowHeight = {36, '1x'};
        tb = uigridlayout(g, [1 3]); tb.Layout.Row = 1; tb.Layout.Column = [1 2]; tb.ColumnWidth = {170, 170, '1x'}; tb.Padding = [0 0 0 0];
        uibutton(tb, 'Text', 'Use example map', 'Tooltip', 'car.aero.map = aeroMapExample(car.aero): a typical undertray ground-effect shape (PLACEHOLDER, not data)', 'ButtonPushedFcn', @(~, ~) app.onAeroExample());
        uibutton(tb, 'Text', 'Flat map (constants)', 'ButtonPushedFcn', @(~, ~) app.onAeroFlat());
        uilabel(tb, 'Text', 'The lap sim reads the coefficients at the ride heights the downforce gives (aero_converged); the rear wing angle is a setup variable.');
        app.ui.aeroTable = app.groupTable(g, 'Aero'); app.ui.aeroTable.Layout.Row = 2; app.ui.aeroTable.Layout.Column = 1;
        app.ui.aeroPanel = uipanel(g, 'BorderType', 'none'); app.ui.aeroPanel.Layout.Row = 2; app.ui.aeroPanel.Layout.Column = 2;
    end
    function refreshAero(app)
        delete(app.ui.aeroPanel.Children);
        try
            vizAeroBalance(app.ui.aeroPanel, app.car);
        catch ME
            uilabel(app.ui.aeroPanel, 'Text', ['Aero chart failed: ' ME.message], 'Position', [10 10 600 22]);
        end
    end
    function onAeroExample(app)
        app.car.aero.map = aeroMapExample(app.car.aero); app.markCarChanged(); app.refreshAero(); app.setStatus('Aero: example ride-height map in use (PLACEHOLDER shape)');
    end
    function onAeroFlat(app)
        ap = aero_params_default(); app.car.aero.map = ap.map; app.markCarChanged(); app.refreshAero(); app.setStatus('Aero: flat map (constants at every ride height)');
    end

    %% -------------------------------------------------------------- Track
    function buildTrackPage(app)
        p = app.pages.track;
        g = uigridlayout(p, [2 1]); g.RowHeight = {40, '1x'};
        tb = uigridlayout(g, [1 9]); tb.ColumnWidth = {70, 190, 60, 110, 60, 70, 110, 110, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'Source:');
        app.ui.trackSource = uidropdown(tb, 'Items', {'Rule / illustrative', 'Rule-feature autocross', 'Rule-feature endurance', 'GPS log file...'}, ...
            'Tooltip', ['Rule / illustrative: the hand-built example layouts. Rule-feature: a random course drawn from the D.11.1.1 / D.12.2.2 features ' ...
            '(straights, constant and decreasing-radius turns, hairpins, slaloms, chicanes, each inside its band), calibrated so this car''s average speed sits in the rule''s band; the seed picks the course.']);
        uilabel(tb, 'Text', 'Event:');
        app.ui.trackEvent = uidropdown(tb, 'Items', {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'}, 'Value', 'Autocross');
        uilabel(tb, 'Text', 'Seed:');
        app.ui.trackSeed = uieditfield(tb, 'numeric', 'Value', 7);
        uibutton(tb, 'Text', 'Build / show', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onBuildTrack());
        uibutton(tb, 'Text', 'Clear custom', 'ButtonPushedFcn', @(~, ~) app.onClearTrack());
        app.ui.trackInfo = uilabel(tb, 'Text', 'Lap Sim uses the rule/illustrative tracks unless a custom track is built here.');
        tabs = uitabgroup(g);
        t1 = uitab(tabs, 'Title', 'Layout');
        g2 = uigridlayout(t1, [1 2]); g2.ColumnWidth = {'1.4x', '1x'}; g2.Padding = [0 0 0 0];
        app.ui.trackAx = uiaxes(g2); app.ui.curvAx = uiaxes(g2);
        % --- Monte Carlo over rule courses (16 Oct 2026)
        t2 = uitab(tabs, 'Title', 'Monte Carlo (rule courses)');
        g3 = uigridlayout(t2, [3 1]); g3.RowHeight = {36, '1x', 90}; g3.Padding = [4 4 4 4];
        c3 = uigridlayout(g3, [1 8]); c3.ColumnWidth = {110, 60, 90, 170, 190, 90, '1x', 10}; c3.Padding = [0 0 0 0];
        uilabel(c3, 'Text', 'Courses per event:'); app.ui.mcN = uieditfield(c3, 'numeric', 'Value', 12, 'Limits', [2 100], 'RoundFractionalValues', 'on');
        uilabel(c3, 'Text', 'Events:'); app.ui.mcEvents = uidropdown(c3, 'Items', {'Autocross + Endurance', 'Autocross', 'Endurance'});
        app.ui.mcCompare = uicheckbox(c3, 'Text', 'compare with the last optimizer result', 'Value', true, 'Tooltip', 'The Optimizer page''s last result (not yet applied) is run on the same courses as the current car');
        uibutton(c3, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onMonteCarlo());
        app.ui.mcInfo = uilabel(c3, 'Text', 'n rule-compliant courses per event, calibrated to this car; the distribution of times, where the time goes, and whether a change wins on every course or only on some.');
        app.ui.mcPanel = uipanel(g3, 'BorderType', 'none');
        app.ui.mcReport = uitextarea(g3, 'Editable', 'off', 'Value', {'Not run yet.'});
    end

    function onMonteCarlo(app)
        app.ensureDerived('standard');
        o = struct('n', app.ui.mcN.Value);
        switch app.ui.mcEvents.Value
            case 'Autocross', o.events = {'Autocross'};
            case 'Endurance', o.events = {'Endurance'};
            otherwise, o.events = {'Autocross', 'Endurance'};
        end
        if app.ui.mcCompare.Value && ~isempty(app.optResult) && isfield(app.optResult, 'car')
            o.compare = struct('name', 'optimizer result', 'car', app.optResult.car);
        end
        mc = app.runWithProgress(@(prog) monteCarloTracks(app.car, setfield(o, 'progress', prog)), 'Monte Carlo over rule courses');
        if isempty(mc), return, end
        app.monteCarlo = mc;
        delete(app.ui.mcPanel.Children);
        vizMonteCarlo(app.ui.mcPanel, mc, struct('event', lower(o.events{1})));
        app.ui.mcReport.Value = mc.report(:);
        app.ui.mcInfo.Text = sprintf('%d courses per event in %.0f s; %s', o.n, mc.time_s, ternary(isfield(o, 'compare'), 'baseline vs the optimizer result', 'baseline only (run an optimizer to compare)'));
        app.setStatus(mc.report{1});
    end

    function onBuildTrack(app)
        try
            veh = build_vehicle(app.car);
            src = app.ui.trackSource.Value;
            switch src
                case 'Rule / illustrative'
                    tr = tracks_fsae(app.car.sim.mesh_m, veh);
                    map = struct('Acceleration', tr.accel, 'Skidpad', tr.skidpad, 'Autocross', tr.autocross_example, 'Endurance', tr.endurance_example);
                    track = map.(app.ui.trackEvent.Value); app.customTrack = [];
                    app.ui.trackInfo.Text = sprintf('%s (rule/illustrative): %.0f m', app.ui.trackEvent.Value, track.length);
                case {'Rule-feature autocross', 'Rule-feature endurance'}
                    ev = lower(strrep(src, 'Rule-feature ', ''));
                    ggv = build_ggv(veh, 0:1:45);
                    track = generateRuleTrack(ev, struct('seed', app.ui.trackSeed.Value, 'ds_mesh', app.car.sim.mesh_m, 'veh', veh, 'ggv', ggv));
                    app.customTrack = track;
                    T = track.features;
                    app.ui.trackInfo.Text = sprintf('Rule-feature %s, seed %d: %.0f m, %d hairpins / %d slaloms / %d turns, this car %.1f km/h (rule %s), severity %.2f, rules %s - Lap Sim (%s) will use it', ...
                        ev, app.ui.trackSeed.Value, track.length, nnz(strcmp(T.type, 'hairpin')), nnz(strcmp(T.type, 'slalom')), nnz(strcmp(T.type, 'turn')), track.avgSpeed_kmh, ...
                        ternary(strcmp(ev, 'autocross'), '40-48', '48-57'), track.gen.severity, ternary(track.rules.allPass, 'PASS', 'FAIL'), ev);
                case 'GPS log file...'
                    [f, pth] = uigetfile({'*.csv;*.txt', 'lat/lon logs'}, 'GPS log'); if isequal(f, 0), return, end
                    track = import_gps_track(fullfile(pth, f), struct('width_m', 3.5));
                    app.customTrack = track; app.ui.trackInfo.Text = sprintf('Custom GPS track %s: %.0f m', f, track.length);
            end
            vizTrackMap(app.ui.trackAx, track);
            ax = app.ui.curvAx; cla(ax); plot(ax, track.s, track.kappa, 'Color', app.colors.front); grid(ax, 'on');
            xlabel(ax, 'distance [m]'); ylabel(ax, 'curvature [1/m]'); title(ax, sprintf('min radius %.1f m', 1/max(abs(track.kappa))), 'FontWeight', 'normal');
        catch ME
            uialert(app.fig, ME.message, 'Track');
        end
    end
    function onClearTrack(app)
        app.customTrack = []; app.ui.trackInfo.Text = 'Custom track cleared - Lap Sim uses the rule/illustrative tracks.';
    end

    %% ------------------------------------------------------------ Lap Sim
    function buildLapSimPage(app)
        p = app.pages.lapSim;
        g = uigridlayout(p, [2 1]); g.RowHeight = {44, '1x'};
        tb = uigridlayout(g, [1 13]); tb.ColumnWidth = {50, 110, 60, 110, 100, 60, 60, 60, 60, 105, 150, 110, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'Event:');
        app.ui.eventDD = uidropdown(tb, 'Items', {'All four', 'Acceleration', 'Skidpad', 'Autocross', 'Endurance'});
        uilabel(tb, 'Text', 'Model:');
        app.ui.modelDD = uidropdown(tb, 'Items', {'qss', 'transient'}, 'Value', 'qss', ...
            'Tooltip', 'qss: quasi-steady-state solver on the (V, ay) envelope. transient: 7-DOF two-track time-domain model with a preview driver (slower; run transientCompile once for the MEX build).');
        uilabel(tb, 'Text', 'Bench Tmin [s]:', 'Tooltip', 'Lowest corrected time of ANY team (D.9.4 / D.10.4 / D.11.4 / D.12.13). Blank = raw times only.');
        app.ui.benchA = uieditfield(tb, 'text', 'Placeholder', 'accel');
        app.ui.benchS = uieditfield(tb, 'text', 'Placeholder', 'skidpad');
        app.ui.benchX = uieditfield(tb, 'text', 'Placeholder', 'autox');
        app.ui.benchE = uieditfield(tb, 'text', 'Placeholder', 'endur.');
        % 36-state unsprung model (4 Nov 2026): car.transient.unsprungDof + road (transientBuildModel.m), transient model only
        app.ui.lapUDof = uicheckbox(tb, 'Text', 'unsprung DOF', 'Value', logical(getfield_or(getfield_or(app.car, 'transient', struct()), 'unsprungDof', false)), ...
            'Tooltip', 'Model = transient: car.transient.unsprungDof = true -> 36 states, wheel hop on the tyre spring / damper (Wheel hop tab). Off = the rigid-unsprung 28-state model.');
        app.ui.lapKerbs = uieditfield(tb, 'text', 'Placeholder', 'kerbs: X Y R H; ... [m]', ...
            'Tooltip', 'Cosine bumps / kerbs on the road at ground positions: global X, Y (track map coordinates), radius and height, m; up to 8, separated by ";" -> car.transient.road. Blank = flat road.');
        uibutton(tb, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onRunLapSim());
        app.ui.lapSummary = uilabel(tb, 'Text', '', 'FontWeight', 'bold');
        tabs = uitabgroup(g); app.ui.lapTabs = tabs;
        t = uitab(tabs, 'Title', 'Results'); gr = uigridlayout(t, [1 2]); gr.ColumnWidth = {'1x', '1x'};
        app.ui.resultTable = uitable(gr, 'ColumnName', {'Event', 'Time [s]', 'Top speed [km/h]', 'Avg speed [km/h]', 'Corrected [s]', 'Score'}, 'RowName', {});
        app.ui.pointsAx = uiaxes(gr);
        t = uitab(tabs, 'Title', 'Track map'); gm = uigridlayout(t, [2 1]); gm.RowHeight = {34, '1x'};
        cm = uigridlayout(gm, [1 4]); cm.ColumnWidth = {80, 120, 80, 120}; cm.Padding = [0 0 0 0];
        uilabel(cm, 'Text', 'Event:'); app.ui.mapEvent = uidropdown(cm, 'Items', {'Autocross', 'Endurance', 'Skidpad', 'Acceleration'}, 'ValueChangedFcn', @(~, ~) app.refreshMap());
        uilabel(cm, 'Text', 'Colour by:'); app.ui.mapQty = uidropdown(cm, 'Items', {'speed', 'throttle', 'brake', 'latg', 'longg', 'gear'}, 'ValueChangedFcn', @(~, ~) app.refreshMap());
        app.ui.mapAx = uiaxes(gm);
        t = uitab(tabs, 'Title', 'Telemetry'); app.ui.telePanel = uipanel(t, 'BorderType', 'none', 'Units', 'normalized', 'Position', [0 0 1 1]);
        t = uitab(tabs, 'Title', 'G-G'); gg = uigridlayout(t, [1 2]); app.ui.ggAx = uiaxes(gg); app.ui.ggvAx = uiaxes(gg);
        t = uitab(tabs, 'Title', 'Balance'); gb = uigridlayout(t, [1 1]); app.ui.balAx = uiaxes(gb);
        t = uitab(tabs, 'Title', 'Transient'); app.ui.transPanel = uipanel(t, 'BorderType', 'none', 'Units', 'normalized', 'Position', [0 0 1 1]);
        uilabel(app.ui.transPanel, 'Text', 'Run with Model = transient to see the time-domain traces (speed vs QSS, steer / sideslip / yaw rate, roll / pitch, slip angles, path error).', ...
            'Position', [20 20 900 22], 'FontColor', [0.6 0.65 0.72]);
        t = uitab(tabs, 'Title', 'Wheel hop'); gw = uigridlayout(t, [1 1]); app.ui.hopAx = uiaxes(gw);
        app.axesNote(app.ui.hopAx, 'Run with Model = transient (+ unsprung DOF) to see the tyre loads and the unsprung heave');
    end

    function onRunLapSim(app)
        app.car.model = app.ui.modelDD.Value;
        [road, bad] = parseKerbs(app.ui.lapKerbs.Value);
        if bad
            if app.fig.Visible == "on", uialert(app.fig, 'Kerbs: groups of four numbers "X Y R H" in m (R > 0), separated by ";", at most 8.', 'Input'); end
            app.setStatus('Lap Sim: the kerb list is not "X Y R H; ..." (m).'); return
        end
        if ~isfield(app.car, 'transient') || ~isstruct(app.car.transient), app.car.transient = struct(); end
        app.car.transient.unsprungDof = logical(app.ui.lapUDof.Value); app.car.transient.road = road;
        bench = app.benchStruct();
        ev = app.ui.eventDD.Value;
        out = app.runWithProgress(@(prog) app.runLap(prog, ev, bench), ['Lap simulation: ' ev]);
        if isempty(out), return, end
        app.results = out; app.lastEvent = ev; app.stale.lap = false; app.refreshBanner();
        app.refreshLapSimPage();
    end

    function out = runLap(app, prog, ev, bench)
        prog(0.02, 'Kinematics');
        app.ensureDerived('standard');
        opts = struct('progress', prog);
        if ~isempty(app.customTrack) && any(strcmp(ev, {'Autocross', 'Endurance'})), opts.track = app.customTrack; end
        if strcmp(ev, 'All four')
            if ~isempty(app.customTrack)
                % custom track replaces the closed-course events only
                all = runAllEvents(app.car, bench, struct('progress', prog));
                eo = struct('veh', all.veh, 'ggv', all.ggv, 'track', app.customTrack, 'bench', getfield_or(bench, 'autocross', []));
                all.autocross = runEvent(app.car, 'Autocross', eo);
                eo.bench = getfield_or(bench, 'endurance', []); all.endurance = runEvent(app.car, 'Endurance', eo);
                out = all;
            else
                out = runAllEvents(app.car, bench, struct('progress', prog));
            end
        else
            keys = struct('Acceleration', 'accel', 'Skidpad', 'skidpad', 'Autocross', 'autocross', 'Endurance', 'endurance');
            opts.bench = getfield_or(bench, keys.(ev), []);
            out = runEvent(app.car, ev, opts);
        end
    end

    function refreshLapSimPage(app)
        R = app.results; if isempty(R), return, end
        rows = {};
        if isfield(R, 'accel')
            evs = {'accel', 'Acceleration'; 'skidpad', 'Skidpad'; 'autocross', 'Autocross'; 'endurance', 'Endurance'};
            for k = 1:4
                o = R.(evs{k, 1}); sc = o.pts.Score; if isempty(sc), scs = '-'; else, scs = sprintf('%.1f', sc); end
                rows(end+1, :) = {evs{k, 2}, sprintf('%.3f', o.res.lap_time), sprintf('%.1f', o.res.top_speed*3.6), ...
                    sprintf('%.1f', o.res.length/o.res.lap_time*3.6), sprintf('%.3f', o.pts.T_corrected), scs}; %#ok<AGROW>
            end
            rows(end+1, :) = {'Endurance total', sprintf('%.1f (%d laps)', R.endurance.total_time_s, R.endurance.n_laps), '', '', '', ''};
            rows(end+1, :) = {'Efficiency', sprintf('%.3f L/lap', R.endurance.eff.fuel_L_per_lap), sprintf('%.3f kg CO2/lap', R.endurance.eff.CO2_kg_per_lap), '', '', app.fmt(R.endurance.eff.Score)};
            app.ui.lapSummary.Text = sprintf('Accel %.3f | Skidpad %.3f | Autocross %.3f | Endurance lap %.3f s', R.accel.res.lap_time, R.skidpad.res.lap_time, R.autocross.res.lap_time, R.endurance.res.lap_time);
            vizPointsBar(app.ui.pointsAx, R);
            veh = R.veh; ggv = R.ggv; main = R.autocross;
        else
            sc = R.pts.Score; if isempty(sc), scs = '-'; else, scs = sprintf('%.1f', sc); end
            rows(1, :) = {R.event, sprintf('%.3f', R.res.lap_time), sprintf('%.1f', R.res.top_speed*3.6), sprintf('%.1f', R.res.length/R.res.lap_time*3.6), sprintf('%.3f', R.pts.T_corrected), scs};
            app.ui.lapSummary.Text = sprintf('%s %.3f s', R.event, R.res.lap_time);
            cla(app.ui.pointsAx); veh = R.veh; ggv = R.ggv; main = R;
        end
        app.ui.resultTable.Data = rows;
        app.refreshMap();
        delete(app.ui.telePanel.Children); vizTelemetryStack(app.ui.telePanel, main.res, veh);
        vizGGOnEnvelope(app.ui.ggAx, main.res, ggv);
        vizGGVSurface(app.ui.ggvAx, ggv);
        vizBalance(app.ui.balAx, ggv, veh);
        delete(app.ui.transPanel.Children);
        if isfield(main.res, 'transient')
            vizTransientTraces(app.ui.transPanel, main.res);
        else
            uilabel(app.ui.transPanel, 'Text', 'Run with Model = transient to see the time-domain traces.', 'Position', [20 20 600 22], 'FontColor', [0.6 0.65 0.72]);
        end
        % wheel hop: Fz, the unsprung heave zu and the chassis load FzLink of the lap (transientLapSim res.transient)
        if isfield(main.res, 'transient')
            try
                vizWheelHop(app.ui.hopAx, main.res.transient);
            catch ME
                app.axesNote(app.ui.hopAx, ['vizWheelHop failed: ' ME.message]);
            end
        else
            app.axesNote(app.ui.hopAx, 'Run with Model = transient (+ unsprung DOF) to see the tyre loads and the unsprung heave');
        end
        app.ui.lapTabs.SelectedTab = app.ui.lapTabs.Children(1);
        app.setStatus(['Lap sim done: ' app.ui.lapSummary.Text]);
    end

    function refreshMap(app)
        R = app.results; if isempty(R), return, end
        if isfield(R, 'accel')
            key = lower(app.ui.mapEvent.Value); if strcmp(key, 'acceleration'), key = 'accel'; end
            o = R.(key);
        else
            o = R;
        end
        vizTrackMap(app.ui.mapAx, o.track, o.res, app.ui.mapQty.Value);
    end

    %% ---------------------------------------------------------- Stability
    function buildStabilityPage(app)
        p = app.pages.stability;
        g = uigridlayout(p, [2 1]); g.RowHeight = {44, '1x'};
        tb = uigridlayout(g, [1 12]); tb.ColumnWidth = {90, 110, 110, 70, 110, 70, 110, 70, 90, 60, 110, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'MMM speeds:', 'Tooltip', 'Speeds [m/s] for the yaw-moment diagrams');
        app.ui.stabSpeeds = uieditfield(tb, 'text', 'Value', '10 15 20');
        uilabel(tb, 'Text', 'Step steer [m/s]:'); app.ui.stabStepV = uieditfield(tb, 'numeric', 'Value', 15, 'Limits', [5 40]);
        uilabel(tb, 'Text', 'Slalom [m]:', 'Tooltip', 'Cone spacing. D.11.1.1.e autocross 7.62-12.19 m; D.12.2.2 endurance 9.14-15.24 m');
        app.ui.stabSlalom = uieditfield(tb, 'numeric', 'Value', 9.14, 'Limits', [5 20]);
        uilabel(tb, 'Text', 'Corner R [m]:', 'Tooltip', 'Trail-braking corner radius (D.11.1.1.d: hairpins >= 9 m outside diameter... use 9-15 m)');
        app.ui.stabRadius = uieditfield(tb, 'numeric', 'Value', 12, 'Limits', [5 40]);
        app.ui.stabQuick = uicheckbox(tb, 'Text', 'quick', 'Value', false, 'Tooltip', 'Skip the maximum-slalom-speed and late-braking searches');
        uilabel(tb, 'Text', '');
        uibutton(tb, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onRunStability());
        app.ui.stabSummary = uilabel(tb, 'Text', 'Yaw dynamics the QSS solver cannot see: yaw-moment diagrams, step steer, slalom, trail-braking entry.', 'FontColor', [0.6 0.65 0.72]);
        tabs = uitabgroup(g, 'SelectionChangedFcn', @(~, ~) app.onStabTab()); app.ui.stabTabs = tabs;
        app.ui.stabDrawn = struct('mmm', false, 'step', false, 'slalom', false, 'trail', false);
        t = uitab(tabs, 'Title', 'Summary'); gs = uigridlayout(t, [2 1]); gs.RowHeight = {'2x', '1x'};
        app.ui.stabTable = uitable(gs, 'ColumnName', {'Metric', 'Value', 'Unit', 'Verdict'}, 'RowName', {}, 'ColumnWidth', {330, 80, 70, 'auto'});
        app.ui.stabFindings = uitextarea(gs, 'Editable', 'off', 'Value', {'Findings appear here after a run.'}, 'FontSize', 13);
        t = uitab(tabs, 'Title', 'Yaw-moment diagram'); gm = uigridlayout(t, [2 1]); gm.RowHeight = {34, '1x'};
        cm = uigridlayout(gm, [1 3]); cm.ColumnWidth = {80, 120, '1x'}; cm.Padding = [0 0 0 0];
        uilabel(cm, 'Text', 'Speed:'); app.ui.stabMmmDD = uidropdown(cm, 'Items', {'-'}, 'ValueChangedFcn', @(~, ~) app.refreshMmm());
        app.ui.stabMmmAx = uiaxes(gm);
        t = uitab(tabs, 'Title', 'Step steer'); gt = uigridlayout(t, [2 1]); gt.RowHeight = {34, '1x'};
        ct = uigridlayout(gt, [1 3]); ct.ColumnWidth = {80, 160, '1x'}; ct.Padding = [0 0 0 0];
        uilabel(ct, 'Text', 'Case:'); app.ui.stabStepDD = uidropdown(ct, 'Items', {'linear range (0.4 g)', 'near the limit'}, 'ValueChangedFcn', @(~, ~) app.refreshStep());
        app.ui.stabStepPanel = uipanel(gt, 'BorderType', 'none');
        t = uitab(tabs, 'Title', 'Slalom'); gl = uigridlayout(t, [2 1]); gl.RowHeight = {34, '1x'};
        cl = uigridlayout(gl, [1 3]); cl.ColumnWidth = {80, 200, '1x'}; cl.Padding = [0 0 0 0];
        uilabel(cl, 'Text', 'Run:'); app.ui.stabSlalomDD = uidropdown(cl, 'Items', {'12 m/s'}, 'ValueChangedFcn', @(~, ~) app.refreshSlalom());
        app.ui.stabSlalomPanel = uipanel(gl, 'BorderType', 'none');
        t = uitab(tabs, 'Title', 'Trail-braking entry'); gb = uigridlayout(t, [2 1]); gb.RowHeight = {34, '1x'};
        cb = uigridlayout(gb, [1 3]); cb.ColumnWidth = {80, 220, '1x'}; cb.Padding = [0 0 0 0];
        uilabel(cb, 'Text', 'Run:'); app.ui.stabTrailDD = uidropdown(cb, 'Items', {'friction-limited profile'}, 'ValueChangedFcn', @(~, ~) app.refreshTrail());
        app.ui.stabTrailPanel = uipanel(gb, 'BorderType', 'none');
    end

    function onRunStability(app)
        Vs = str2num(app.ui.stabSpeeds.Value); %#ok<ST2NM>
        if isempty(Vs) || any(~isfinite(Vs)) || any(Vs <= 0), uialert(app.fig, 'MMM speeds must be positive numbers, e.g. "10 15 20".', 'Input'); return, end
        o = struct('mmmSpeeds', Vs(:)', 'stepSpeed', app.ui.stabStepV.Value, 'slalomSpacing', app.ui.stabSlalom.Value, ...
            'cornerRadius', app.ui.stabRadius.Value, 'quick', logical(app.ui.stabQuick.Value));
        S = app.runWithProgress(@(prog) app.runStability(prog, o), 'Stability suite (transient model)');
        if isempty(S), return, end
        app.stability = S;
        app.refreshStabilityPage();
    end

    function S = runStability(app, prog, o)
        prog(0.02, 'Kinematics'); app.ensureDerived('standard');
        o.progress = prog;
        if ~isempty(app.results) && isfield(app.results, 'veh') && isfield(app.results, 'ggv')
            o.veh = app.results.veh; o.ggv = app.results.ggv;
        end
        S = stabilitySuite(app.car, o);
    end

    function refreshStabilityPage(app)
        S = app.stability; if isempty(S), return, end
        T = S.summary;
        app.ui.stabTable.Data = [T.Metric, arrayfun(@(v) app.fmt(v), T.Value, 'UniformOutput', false), T.Unit, T.Verdict];
        removeStyle(app.ui.stabTable);
        bad = contains(lower(T.Verdict), {'spun', 'unstable', 'oversteer', 'exceeds', 'diverging', 'missed', 'lift'});
        if any(bad), addStyle(app.ui.stabTable, uistyle('BackgroundColor', [0.55 0.15 0.15]), 'row', find(bad)); end
        app.ui.stabFindings.Value = S.findings(:);
        if S.usedMex, mx = 'MEX'; else, mx = 'MATLAB (run transientCompile for the MEX build)'; end
        app.ui.stabSummary.Text = sprintf('K = %+.1f deg/g | trimmed limit %.2f g @ %.0f m/s | slalom: %s | entry: %s   [%s]', ...
            S.mmm(1).understeerGradient_degPerG, S.mmm(end).ayMaxTrim_g, S.mmm(end).V, S.slalom.verdict, S.trailBrake.verdict, mx);
        app.ui.stabMmmDD.Items = arrayfun(@(m) sprintf('%.0f m/s', m.V), S.mmm, 'UniformOutput', false);
        app.ui.stabMmmDD.Value = app.ui.stabMmmDD.Items{1};
        items = {sprintf('%.0f m/s', S.slalom.V)};
        if isfield(S.slalom, 'maxSpeedRun') && ~isempty(S.slalom.maxSpeedRun), items{end+1} = sprintf('maximum speed %.1f m/s', S.slalom.maxSpeed_mps); end
        app.ui.stabSlalomDD.Items = items; app.ui.stabSlalomDD.Value = items{1};
        items = {'friction-limited profile'};
        if isfield(S.trailBrake, 'lateLimitRun') && ~isempty(S.trailBrake.lateLimitRun) && isfinite(S.trailBrake.lateLimit_m), items{end+1} = sprintf('braking %.1f m late (limit)', S.trailBrake.lateLimit_m); end
        app.ui.stabTrailDD.Items = items; app.ui.stabTrailDD.Value = items{1};
        % the plots are drawn when their tab is shown (a hidden panel has no size yet)
        app.ui.stabDrawn = struct('mmm', false, 'step', false, 'slalom', false, 'trail', false);
        app.ui.stabTabs.SelectedTab = app.ui.stabTabs.Children(1);
        app.setStatus(['Stability suite done: ' app.ui.stabSummary.Text]);
    end

    function onStabTab(app)
        if isempty(app.stability), return, end
        switch app.ui.stabTabs.SelectedTab.Title
            case 'Yaw-moment diagram', if ~app.ui.stabDrawn.mmm, app.refreshMmm(); end
            case 'Step steer',         if ~app.ui.stabDrawn.step, app.refreshStep(); end
            case 'Slalom',             if ~app.ui.stabDrawn.slalom, app.refreshSlalom(); end
            case 'Trail-braking entry', if ~app.ui.stabDrawn.trail, app.refreshTrail(); end
        end
    end
    function refreshMmm(app)
        S = app.stability; if isempty(S), return, end
        k = find(strcmp(app.ui.stabMmmDD.Items, app.ui.stabMmmDD.Value), 1); if isempty(k), k = 1; end
        drawnow; vizYawMomentDiagram(app.ui.stabMmmAx, S.mmm(k)); app.ui.stabDrawn.mmm = true;
    end
    function refreshStep(app)
        S = app.stability; if isempty(S), return, end
        if startsWith(app.ui.stabStepDD.Value, 'linear'), o = S.stepLinear; else, o = S.stepLimit; end
        drawnow; vizManeuver(app.ui.stabStepPanel, o, 'step'); app.ui.stabDrawn.step = true;
    end
    function refreshSlalom(app)
        S = app.stability; if isempty(S), return, end
        if startsWith(app.ui.stabSlalomDD.Value, 'maximum'), o = S.slalom.maxSpeedRun; else, o = S.slalom; end
        drawnow; vizManeuver(app.ui.stabSlalomPanel, o, 'slalom'); app.ui.stabDrawn.slalom = true;
    end
    function refreshTrail(app)
        S = app.stability; if isempty(S), return, end
        if startsWith(app.ui.stabTrailDD.Value, 'braking'), o = S.trailBrake.lateLimitRun; else, o = S.trailBrake; end
        drawnow; vizManeuver(app.ui.stabTrailPanel, o, 'trail'); app.ui.stabDrawn.trail = true;
    end

    %% ------------------------------------------------------------- Sweeps
    function buildSweepsPage(app)
        p = app.pages.sweeps;
        g = uigridlayout(p, [2 2]); g.RowHeight = {44, '1x'}; g.ColumnWidth = {'1x', '1.4x'};
        tb = uigridlayout(g, [1 14]); tb.Layout.Row = 1; tb.Layout.Column = [1 2];
        tb.ColumnWidth = {50, 130, 55, 110, 70, 60, 60, 60, 110, 110, 110, 100, 90, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'Mode:');
        app.ui.sweepMode = uidropdown(tb, 'Items', {'OFAT tornado', '2-D map', 'Global (LHS)', 'Global (Sobol)'}, 'Value', 'OFAT tornado', ...
            'Tooltip', ['OFAT: each ticked parameter +-delta on its own. 2-D map: the first two ticked parameters on a grid. ' ...
            'Global: all ticked parameters sampled together over their registry bounds (Latin hypercube; Sobol adds interaction indices, ~N x (k+2) runs).']);
        uilabel(tb, 'Text', 'Metric:');
        app.ui.sweepEvent = uidropdown(tb, 'Items', {'Autocross', 'Skidpad', 'Acceleration', 'Endurance', 'Points', 'Stability'}, ...
            'Tooltip', 'Event time [s], total D.9-D.13 points (needs the benchmark Tmin fields on the Lap Sim page), or the transient stability metrics (understeer gradient etc., slower)');
        uilabel(tb, 'Text', 'Delta [%]:'); app.ui.sweepDelta = uieditfield(tb, 'numeric', 'Value', 10, 'Limits', [0.1 90]);
        uilabel(tb, 'Text', 'Grid / N:'); app.ui.sweepN = uieditfield(tb, 'numeric', 'Value', 7, 'Limits', [2 2000], 'RoundFractionalValues', 'on', ...
            'Tooltip', '2-D map: points per axis (over the registry bounds). Global: number of samples (Sobol runs N x (k+2)).');
        app.ui.sweepHp = uicheckbox(tb, 'Text', 'hardpoints', 'Value', false, 'ValueChangedFcn', @(~, ~) app.refreshSweepTable(), ...
            'Tooltip', 'List every hardpoint coordinate (+-15 mm) as a sweepable parameter');
        uibutton(tb, 'Text', 'Run sweep', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onRunSweep());
        uibutton(tb, 'Text', 'Export CSV', 'ButtonPushedFcn', @(~, ~) app.exportSweep());
        app.ui.sweepInfo = uilabel(tb, 'Text', 'Tick parameters, pick a mode and a metric.');
        app.ui.sweepInfo.Layout.Column = [12 14];
        app.ui.sweepTable = uitable(g, 'ColumnEditable', [true false false false false], 'ColumnWidth', {50, 220, 100, 60, 'auto'}, 'RowName', {});
        app.ui.sweepAx = uiaxes(g);
        app.refreshSweepTable();
    end

    function refreshSweepTable(app)
        R = carRegistry(); R = R(R.sweepable, :);
        if app.ui.sweepHp.Value, R = [R; hardpointRegistry(app.car)]; end
        pick = ismember(R.path, ["mass.car_kg", "mass.cgHeight_m", "mass.frontFraction", "setup.springRateFront_Npmm", "setup.arbFront_NmPerDeg", "setup.brakeBiasFront", "setup.staticCamberFront_deg", "tires.pDy1", "aero.CL", "aero.rearWing.angle_deg", "powertrain.driveline.final_drive"]);
        if ~isempty(app.ui.sweepTable.Data)
            old = app.ui.sweepTable.Data; sel = old.Path(old.Sweep);
            pick = ismember(R.path, sel);
        end
        T = table(pick, R.label, R.group, R.units, R.path, 'VariableNames', {'Sweep', 'Parameter', 'Group', 'Units', 'Path'});
        app.ui.sweepTable.Data = T;
    end

    function onRunSweep(app)
        T = app.ui.sweepTable.Data; sel = T(T.Sweep, :);
        if isempty(sel), uialert(app.fig, 'Tick at least one parameter.', 'Sweep'); return, end
        mode = app.ui.sweepMode.Value; metric = app.ui.sweepEvent.Value;
        paths = cellstr(sel.Path)'; labels = cellstr(sel.Parameter)';
        switch mode
            case 'OFAT tornado'
                if strcmp(metric, 'Points') || strcmp(metric, 'Stability')
                    uialert(app.fig, 'The OFAT tornado uses an event time; pick an event, or use a Global mode for Points / Stability.', 'Sweep'); return
                end
                vars = struct('path', paths, 'label', labels, 'deltaFrac', app.ui.sweepDelta.Value/100);
                out = app.runWithProgress(@(prog) app.runSweep(prog, vars, metric), ['Sensitivity sweep: ' metric]);
                if isempty(out), return, end
                [app.sweepResults, app.sweepBase] = deal(out.results, out.tBase);
                vizTornado(app.ui.sweepAx, out.results, out.tBase, sprintf('%s sensitivity, %+.0f %% (baseline %.3f s)', metric, app.ui.sweepDelta.Value, out.tBase));
                app.ui.sweepInfo.Text = sprintf('Most sensitive: %s (%.3f s)', out.results(1).name, out.results(1).impact);
            case '2-D map'
                if numel(paths) < 2, uialert(app.fig, 'Tick two parameters for a 2-D map (the first two ticked rows are used).', 'Sweep'); return, end
                n = app.ui.sweepN.Value;
                [xs, ys] = deal(app.sweepGrid(paths{1}, n), app.sweepGrid(paths{2}, n));
                out = app.runWithProgress(@(prog) app.runSweep2D(prog, paths{1}, xs, paths{2}, ys, metric), sprintf('2-D map: %s', metric));
                if isempty(out), return, end
                app.sweepResults = out;
                vizSweepMap(app.ui.sweepAx, out);
                app.ui.sweepInfo.Text = sprintf('Best %.4g at %s = %.4g, %s = %.4g (current %.4g)', out.best.value, labels{1}, out.best.x, labels{2}, out.best.y, out.best.value + out.best.gain);
            otherwise
                o = struct('N', max(app.ui.sweepN.Value, 8 * numel(paths)));     % at least 8 samples per parameter
                if strcmp(mode, 'Global (Sobol)'), o.method = 'sobol'; else, o.method = 'lhs'; end
                out = app.runWithProgress(@(prog) app.runGlobal(prog, paths, metric, o), sprintf('Global sensitivity (%s): %s', o.method, metric));
                if isempty(out), return, end
                app.sweepResults = out;
                vizGlobalSensitivity(app.ui.sweepAx, out);
                app.ui.sweepInfo.Text = sprintf('%d runs; top: %s (SRC %+.2f); linear R^2 %.2f', size(out.X, 1), out.ranking.parameter(1), out.ranking.SRC(1), out.R2);
        end
        app.setStatus(['Sweep done: ' app.ui.sweepInfo.Text]);
    end
    function xs = sweepGrid(app, path, n)
        R = [carRegistry(); hardpointRegistry(app.car)];
        k = find(R.path == string(path), 1);
        x0 = getNested(app.car, path);
        if isempty(k), lo = 0.8 * x0; hi = 1.2 * x0; else, lo = R.lo(k); hi = R.hi(k); end
        if lo > hi, [lo, hi] = deal(hi, lo); end
        if lo == hi, lo = x0 - 1; hi = x0 + 1; end
        xs = linspace(lo, hi, n);
    end
    function out = runSweep(app, prog, vars, ev)
        app.ensureDerived('quick');
        o = struct('progress', prog); if ~isempty(app.customTrack) && any(strcmp(ev, {'Autocross', 'Endurance'})), o.track = app.customTrack; end
        [r, tb] = carSensitivity(app.car, vars, ev, o);
        out = struct('results', r, 'tBase', tb);
    end
    function out = runSweep2D(app, prog, px, xs, py, ys, metric)
        app.ensureDerived('quick');
        o = struct('progress', prog, 'bench', app.benchStruct()); if ~isempty(app.customTrack) && any(strcmp(metric, {'Autocross', 'Endurance'})), o.track = app.customTrack; end
        out = carSweep2D(app.car, px, xs, py, ys, metric, o);
    end
    function out = runGlobal(app, prog, paths, metric, o)
        app.ensureDerived('quick');
        o.progress = prog; o.bench = app.benchStruct(); if ~isempty(app.customTrack) && any(strcmp(metric, {'Autocross', 'Endurance'})), o.track = app.customTrack; end
        out = carGlobalSensitivity(app.car, paths, metric, o);
    end
    function ens = buildEnsemble(app, prog, n, events)
        % the robust objective's courses: Autocross and / or Endurance, calibrated to the current car
        app.ensureDerived('standard');
        ens = struct();
        veh = build_vehicle(app.car); ggv = build_ggv(veh, 0:1:45);
        evs = intersect({'Autocross', 'Endurance'}, events, 'stable');
        for q = 1:numel(evs)
            ev = lower(evs{q});
            ens.(ev) = trackEnsemble(ev, n, app.car, struct('veh', veh, 'ggv', ggv, 'progress', @(f, m) prog((q - 1 + f) / numel(evs), m)));
        end
    end
    function fx = fixedList(app)
        % the Optimizer page's Hold field as a cellstr (comma / semicolon / space separated)
        fx = strtrim(strsplit(strtrim(app.ui.optFixed.Value), {',', ';', ' '}));
        fx = fx(~cellfun(@isempty, fx));
    end
    function bench = benchStruct(app)
        bench = struct();
        f = {'benchA', 'accel'; 'benchS', 'skidpad'; 'benchX', 'autocross'; 'benchE', 'endurance'};
        for k = 1:4
            v = str2double(app.ui.(f{k, 1}).Value);
            if isfinite(v) && v > 0, bench.(f{k, 2}) = struct('Tmin', v); end
        end
    end
    function exportSweep(app)
        if isempty(app.sweepResults), return, end
        [f, pth] = uiputfile('*.csv', 'Export sweep', 'sensitivity.csv'); if isequal(f, 0), return, end
        r = app.sweepResults;
        if isstruct(r) && isfield(r, 'ranking'), T = r.ranking;
        elseif isstruct(r) && isfield(r, 'Z'), T = array2table(r.Z, 'VariableNames', matlab.lang.makeValidName(string(r.xs))); T.(r.pathY) = r.ys(:);
        else, T = struct2table(r);
        end
        writetable(T, fullfile(pth, f)); app.setStatus(['Wrote ' fullfile(pth, f)]);
    end

    %% ---------------------------------------------------------- Optimizer
    function buildOptimizerPage(app)
        p = app.pages.optimizer;
        g = uigridlayout(p, [2 2]); g.RowHeight = {210, '1x'}; g.ColumnWidth = {'1x', '1x'};
        op = uipanel(g, 'Title', 'Optimizers (opt/): corner geometry, setup on event points, damper adjusters on the transient model, the driveline, or the whole car with the robustness gate. "Hold" keeps named parameters / hardpoints as they are; "robust" scores on random rule courses.');
        op.Layout.Row = 1; op.Layout.Column = [1 2];
        og = uigridlayout(op, [5 10]); og.ColumnWidth = {70, 130, 70, 150, 90, 60, 90, 60, 90, '1x'}; og.RowHeight = {26, 26, 26, 26, 26};
        uilabel(og, 'Text', 'Mode:');
        app.ui.optMode = uidropdown(og, 'Items', {'Corner geometry', 'Setup', 'Dampers', 'Driveline', 'Whole car', 'Ranking study', 'Design report'}, 'Value', 'Corner geometry', ...
            'Tooltip', ['Corner geometry: hardpoints of one corner (kinematic targets incl. bump steer + steer authority; method ''ranked'' = the lexicographic optimizer from a generic seed, every target in order of the points it is worth). ' ...
            'Setup: springs / bars / brake bias / camber on the event points. Dampers: LS clicks / HS turns on slalom, step steer and trail-braking. Driveline: final drive as sprocket teeth + chain on the event points (opt: powertrain/optimizeDriveline.m). Whole car: all three with a before/after stability gate. ' ...
            'Ranking study: what each geometry quantity is worth in event points on this car (opt/rankingStudy.m; quick = minutes, full = up to an hour). Design report: Markdown + PNG report in reports/.']);
        uilabel(og, 'Text', 'Corner:'); app.ui.optCorner = uidropdown(og, 'Items', {'front', 'rear'});
        uilabel(og, 'Text', 'Method:'); app.ui.optMethod = uidropdown(og, 'Items', {'pso', 'pso+patternsearch', 'ranked'}, ...
            'Tooltip', 'ranked: generic seed, lexicographic stages (roll camber, RC height, bump steer, RC migration, anti, KPI, scrub, caster, trail, Ackermann; then motion ratio + progression), hard buildability constraints. Swarm size = starts per swarm; quick = a short budget.');
        uilabel(og, 'Text', 'Swarm size:'); app.ui.optSwarm = uieditfield(og, 'numeric', 'Value', 20, 'Limits', [4 200]);
        uilabel(og, 'Text', 'Iterations:'); app.ui.optIters = uieditfield(og, 'numeric', 'Value', 15, 'Limits', [1 500]);
        uilabel(og, 'Text', 'Box [mm]:'); app.ui.optBound = uieditfield(og, 'numeric', 'Value', 30, 'Limits', [1 150]);
        app.ui.optTilt = uicheckbox(og, 'Text', 'free axis tilt (anti-dive/squat)', 'Value', true); app.ui.optTilt.Layout.Column = [1 3];
        app.ui.optPkg = uicheckbox(og, 'Text', 'packaging as hard constraint', 'Value', true); app.ui.optPkg.Layout.Column = [4 5];
        uilabel(og, 'Text', 'Setup evals:'); app.ui.optEvals = uieditfield(og, 'numeric', 'Value', 120, 'Limits', [6 2000], 'RoundFractionalValues', 'on', ...
            'Tooltip', 'Objective evaluations for the setup optimizer (each = the chosen events through the QSS pipeline, ~2-4 s)');
        uilabel(og, 'Text', 'Events:'); app.ui.optEvents = uidropdown(og, 'Items', {'all four', 'Skidpad + Autocross', 'Autocross'}, 'Value', 'all four');
        app.ui.optQuick = uicheckbox(og, 'Text', 'quick (small budgets)', 'Value', false); app.ui.optQuick.Layout.Row = 3; app.ui.optQuick.Layout.Column = [1 3];
        app.ui.optStab = uidropdown(og, 'Items', {'stability: check', 'stability: constrain', 'stability: off'}, 'Value', 'stability: check', ...
            'Tooltip', 'Setup optimizer: re-check the transient stability of the answer and reject a less stable one (check), or put the yaw-moment diagram inside the loop (constrain, ~5 s per evaluation)');
        app.ui.optStab.Layout.Row = 3; app.ui.optStab.Layout.Column = [4 5];
        b = uibutton(og, 'Text', 'Run', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onRunOptimizer()); b.Layout.Row = 3; b.Layout.Column = [6 7];
        app.ui.optApply = uibutton(og, 'Text', 'Apply to car', 'Enable', 'off', 'ButtonPushedFcn', @(~, ~) app.onApplyOpt());
        app.ui.optApply.Layout.Row = 3; app.ui.optApply.Layout.Column = [8 9];
        app.ui.optInfo = uilabel(og, 'Text', 'Runs are minutes at real budgets; the Cancel button stops between evaluations.'); app.ui.optInfo.Layout.Row = 3; app.ui.optInfo.Layout.Column = 10;
        app.ui.optRobust = uicheckbox(og, 'Text', 'robust: score Autocross / Endurance on N rule courses', 'Value', false, ...
            'Tooltip', 'Setup, Driveline and Whole car: the event time is the mean over N random rule-compliant courses calibrated to this car (track/trackEnsemble.m) instead of the one example layout - slower by N x, robust to the layout the team will actually meet');
        app.ui.optRobust.Layout.Row = 5; app.ui.optRobust.Layout.Column = [1 5];
        app.ui.optRobustN = uieditfield(og, 'numeric', 'Value', 6, 'Limits', [2 40], 'RoundFractionalValues', 'on'); app.ui.optRobustN.Layout.Row = 5; app.ui.optRobustN.Layout.Column = 6;
        hl = uilabel(og, 'Text', 'Hold:'); hl.Layout.Row = 4; hl.Layout.Column = 1;
        app.ui.optFixed = uieditfield(og, 'text', 'Value', '', 'Placeholder', 'parameters and hardpoints to keep as they are, e.g. setup.springRateFront_Npmm, tie.inner0, front:upper.axisPoint, FIXED', ...
            'Tooltip', ['"Hold these, optimize the rest" (opt/fixedSpec.m): registry paths (setup.brakeBiasFront, powertrain.driveline.rearSprocketTeeth, setup.damper.LSClicksFromClosed), ' ...
            'hardpoints (tie.inner0, upper.axisPoint, lower.ballJoint0, damper.chassisPoint; one coordinate tie.inner0(3); front: / rear: prefix), upper.axisTilt / lower.axisTilt, or FIXED for every FIXED-tagged parameter. ' ...
            'Every mode honours it: held values stay as the car has them.']);
        app.ui.optFixed.Layout.Row = 4; app.ui.optFixed.Layout.Column = [2 10];
        app.ui.optTable = uitable(g, 'ColumnName', {'Metric', 'Before', 'After', 'Target band'}, 'RowName', {}, 'ColumnWidth', {230, 90, 90, 150});
        app.ui.optTable.Layout.Row = 2; app.ui.optTable.Layout.Column = 1;
        app.ui.optPanel = uipanel(g, 'BorderType', 'none'); app.ui.optPanel.Layout.Row = 2; app.ui.optPanel.Layout.Column = 2;
    end

    function onRunOptimizer(app)
        mode = app.ui.optMode.Value;
        switch app.ui.optEvents.Value
            case 'all four', events = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
            case 'Skidpad + Autocross', events = {'Skidpad', 'Autocross'};
            otherwise, events = {'Autocross'};
        end
        stab = regexprep(app.ui.optStab.Value, '^stability: ', '');
        fixed = app.fixedList();
        ens = [];
        if app.ui.optRobust.Value && any(strcmp(mode, {'Setup', 'Driveline', 'Whole car'}))
            ens = app.runWithProgress(@(prog) app.buildEnsemble(prog, app.ui.optRobustN.Value, events), 'Rule courses for the robust objective');
            if isempty(ens), return, end
        end
        switch mode
            case 'Corner geometry'
                o = struct('method', app.ui.optMethod.Value, 'freeAxisTilt', app.ui.optTilt.Value, 'boundMm', app.ui.optBound.Value, ...
                    'swarmSize', app.ui.optSwarm.Value, 'swarmIters', app.ui.optIters.Value, 'checkPackaging', app.ui.optPkg.Value, 'fixed', {fixed});
                if strcmp(o.method, 'ranked')
                    o.ranked = struct('nStarts', max(4, round(app.ui.optSwarm.Value)));
                    if app.ui.optQuick.Value, o.ranked.budget = struct('swarmSize', 20, 'swarmIters', 15, 'maxSwarms', 2, 'polishEvals', 1500); end
                end
                corner = app.ui.optCorner.Value;
                out = app.runWithProgress(@(prog) app.runOpt(prog, corner, o), ['Optimizing ' corner ' corner']);
                if isempty(out), return, end
                app.optResult = out; app.showCornerResult(out, corner);
            case 'Ranking study'
                o = struct('quick', logical(app.ui.optQuick.Value));
                out = app.runWithProgress(@(prog) app.runRanking(prog, o), 'Ranking study (lap sim sweeps)');
                if isempty(out), return, end
                app.showRankingResult(out);
            case 'Setup'
                o = struct('events', {events}, 'maxEvals', app.ui.optEvals.Value, 'stability', stab, 'bench', app.benchStruct(), 'fixed', {fixed});
                if ~isempty(ens), o.tracks = ens; end
                if app.ui.optQuick.Value, o.maxEvals = min(o.maxEvals, 40); o.method = 'patternsearch'; end
                out = app.runWithProgress(@(prog) app.runSetupOpt(prog, o), 'Setup optimizer');
                if isempty(out), return, end
                app.optResult = out; app.showSetupResult(out);
            case 'Dampers'
                o = struct('fixed', {fixed});
                if app.ui.optQuick.Value, o.lsClicks = [0 6 15 25]; o.hsTurns = [0 2 4.3]; end
                out = app.runWithProgress(@(prog) app.runDamperOpt(prog, o), 'Damper tuning (transient model)');
                if isempty(out), return, end
                app.optResult = out; app.showDamperResult(out);
            case 'Driveline'
                o = struct('events', {events}, 'bench', app.benchStruct(), 'fixed', {fixed});
                if ~isempty(ens), o.tracks = ens; end
                if app.ui.optQuick.Value, o.nRatio = 5; o.front = 13:14; o.V_grid = 0:2:45; end
                out = app.runWithProgress(@(prog) app.runDrivelineOpt(prog, o), 'Driveline (final drive + sprockets + chain)');
                if isempty(out), return, end
                app.optResult = out; app.showDrivelineResult(out);
            case 'Whole car'
                o = struct('quick', logical(app.ui.optQuick.Value), 'bench', app.benchStruct(), 'fixed', {fixed}, ...
                    'corner', struct('method', app.ui.optMethod.Value, 'freeAxisTilt', app.ui.optTilt.Value, 'boundMm', app.ui.optBound.Value, ...
                    'swarmSize', app.ui.optSwarm.Value, 'swarmIters', app.ui.optIters.Value, 'checkPackaging', app.ui.optPkg.Value), ...
                    'setup', struct('events', {events}, 'maxEvals', app.ui.optEvals.Value), ...
                    'stages', {{'geometry', 'setup', 'dampers', 'driveline'}});
                if ~isempty(ens), o.setup.tracks = ens; o.driveline = struct('tracks', ens); end
                if strcmp(o.corner.method, 'ranked')
                    o.corner.ranked = struct('nStarts', max(4, round(app.ui.optSwarm.Value)));
                    if app.ui.optQuick.Value, o.corner.ranked.budget = struct('swarmSize', 20, 'swarmIters', 15, 'maxSwarms', 2, 'polishEvals', 1500); end
                end
                out = app.runWithProgress(@(prog) app.runCarOpt(prog, o), 'Whole-car optimizer (geometry, setup, dampers, driveline)');
                if isempty(out), return, end
                app.optResult = out; app.showCarResult(out);
            case 'Design report'
                out = app.runWithProgress(@(prog) app.runReport(prog), 'Design report');
                if isempty(out), return, end
                app.ui.optInfo.Text = ['Report written: ' out.file];
                app.setStatus(['Design report written to ' out.folder]);
                try, web(out.file); catch, end
        end
    end
    function showCornerResult(app, out, corner)
        before = app.car.derived; after = out.car.derived;
        T = kinematicTargets(corner, carToVp(app.car));
        if strcmp(corner, 'front'), sb = before.sweepFront; sa = after.sweepFront; else, sb = before.sweepRear; sa = after.sweepRear; end
        ib = findClosestIndex(sb.wheelTravel, 0); ia = findClosestIndex(sa.wheelTravel, 0);
        d0 = out.baselineDiag; d1 = out.result.diag;
        rows = {
            'Objective cost', app.fmt(out.baselineCost), app.fmt(out.result.cost), 'lower is better'
            'Bump steer, worst [deg/mm]', app.fmt(d0.bumpSteerDegPerMm), app.fmt(d1.bumpSteerDegPerMm), sprintf('|x| < %g', T.bumpSteerMax_degPerMm)
            'Outer-wheel steer at full lock [deg]', app.fmt(d0.maxSteerOuterDeg), app.fmt(d1.maxSteerOuterDeg), sprintf('>= %.1f (front, D.11.1.1.d)', T.maxSteerOuterMin_deg)
            'Rack travel for that target [mm]', app.fmt(getfield_or(d0, 'rackTravelForTarget_mm', NaN)), app.fmt(getfield_or(d1, 'rackTravelForTarget_mm', NaN)), 'lock to lock'
            'Motion ratio at ride', app.fmt(sb.motionRatio(ib)), app.fmt(sa.motionRatio(ia)), sprintf('-%g..-%g', T.motionRatioAbs(2), T.motionRatioAbs(1))
            'Roll-centre height at ride [mm]', app.fmt(sb.rcHeight(ib)), app.fmt(sa.rcHeight(ia)), sprintf('%g-%g', T.rcHeight_mm)
            'Scrub radius [mm]', app.fmt(sb.scrubRadius(ib)), app.fmt(sa.scrubRadius(ia)), sprintf('|s| < %g', T.scrub_mm(2))
            'Caster [deg]', app.fmt(sb.casterDeg(ib)), app.fmt(sa.casterDeg(ia)), sprintf('%g-%g', T.caster_deg)
            'KPI [deg]', app.fmt(sb.kpiDeg(ib)), app.fmt(sa.kpiDeg(ia)), sprintf('%g-%g', T.kpi_deg)
            'Front roll-stiffness share [%]', app.fmt(100*before.LLTD_front), app.fmt(100*after.LLTD_front), sprintf('%g-%g', T.rollShareFront_pct)
            'Usable travel [mm]', app.fmt(before.(['usableTravel' upper(corner(1)) corner(2:end) '_mm'])), app.fmt(after.(['usableTravel' upper(corner(1)) corner(2:end) '_mm'])), '>= 50 (V.3.1.1)'
            'Link-to-tyre clearance [mm]', app.fmt(before.(['packaging' upper(corner(1)) corner(2:end)]).minClearanceMm), app.fmt(after.(['packaging' upper(corner(1)) corner(2:end)]).minClearanceMm), '> 0'
            'Rules gate', app.passStr(before.rules.allPass), app.passStr(out.result.rules.allPass), 'PASS'
            };
        if isfield(out.result, 'ranked')
            rk = out.result.ranked; m = rk.metrics;
            rows(end+1, :) = {'Ranked: roll camber coefficient', '', app.fmt(m.rollCamber), 'floor 0 (lower is better)'};
            rows(end+1, :) = {'Ranked: RC migration [mm rms]', '', app.fmt(m.rcMigration), '0 +- 2'};
            rows(end+1, :) = {'Ranked: bump steer [deg rms]', '', app.fmt(m.bumpSteer), '0 +- 0.02'};
            rows(end+1, :) = {'Ranked: anti-dive / anti-squat [%]', '', app.fmt(m.anti), sprintf('%g-%g', T.anti_pct)};
            if isfield(T, 'trail_mm'), tb = sprintf('%g-%g, > 0', T.trail_mm); else, tb = 'rear: not targeted'; end
            rows(end+1, :) = {'Ranked: trail [mm]', '', app.fmt(m.trail), tb};
            rows(end+1, :) = {'Ranked: kingpin length / apex / inclination', '', sprintf('%.0f / %.0f,%.0f / %.1f,%.1f', m.kingpinLength, m.apex, m.pivotInclination), sprintf('>= %g / %g-%g deg / <= %g deg', carToVp(app.car).kingpinLengthMinMm, carToVp(app.car).apexAngleRangeDeg, carToVp(app.car).maxPivotInclinationDeg)};
            rows(end+1, :) = {'Ranked: heave camber / tyre / ground clearance', '', sprintf('%.2f deg / %.0f / %.0f mm', m.heaveCamber, m.tyreClearance, m.groundClearance), sprintf('<= %g / >= %g / >= %g', carToVp(app.car).maxHeaveCamberDeg, carToVp(app.car).tyreClearanceMm, carToVp(app.car).minGroundClearanceMm)};
            if isfield(rk.actuation, 'motionRatio'), rows(end+1, :) = {'Ranked: motion ratio / progression', '', sprintf('%.3f / %.3f', rk.actuation.motionRatio, rk.actuation.progression), sprintf('%.3f / 1.05 (hard 1-1.15)', rk.targets.(corner).actuation(1).target)}; end
            % actuation packaging constraints of opt/ranked/evaluateActuationR.m (4 Nov 2026): g <= 0 passes; -1 exactly =
            % not checked (no rp.frameTubes / rp.actuationNodes: car.chassis.actuationKeepOutFront / Rear do not set them)
            a = rk.actuation;
            if isfield(a, 'tubeClearanceG'), rows(end+1, :) = {'Ranked: frame-tube clearance margin g [mm]', '', actG(a.tubeClearanceG), '<= 0 (pushrod / damper / rocker tips clear the tubes)'}; end
            if isfield(a, 'nodeWindowG'), rows(end+1, :) = {'Ranked: rocker pivot / damper eye node window g [mm]', '', actG(a.nodeWindowG), '<= 0 (bracket at a frame node)'}; end
            if isfield(a, 'transmissionAngleMin_deg'), rows(end+1, :) = {'Ranked: min transmission angle [deg]', '', app.fmt(a.transmissionAngleMin_deg), '>= 40 (Norton, from toggle)'}; end
            rows(end+1, :) = {'Ranked: all hard constraints', '', app.passStr(rk.feasible), sprintf('max margin %.3g (<= 0)', rk.gMax)};
        end
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        if isfield(out.result, 'ranked')
            vizStages(app.ui.optPanel, out.result.ranked);
        else
            vizKinematicsDashboard(app.ui.optPanel, after, struct('tiles', {{'camber', 'rc', 'mr', 'scrub'}}));
        end
        app.ui.optApply.Enable = 'on';
        app.setStatus(sprintf('Optimizer done in %.0f s: cost %.3f -> %.3f.', out.result.time_s, out.baselineCost, out.result.cost));
    end
    function showRankingResult(app, out)
        R = out.ranking;
        rows = cell(0, 4);
        for k = 1:height(R)
            rows(end+1, :) = {R.Quantity{k}, '', sprintf('%.2f pts (fixed LLTD %.2f)', R.PointsAtStake(k), R.PointsAtStakeFixedLLTD(k)), sprintf('optimum %.4g', R.Optimum(k))}; %#ok<AGROW>
        end
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        ax = uiaxes(app.ui.optPanel, 'Units', 'normalized', 'Position', [0.02 0.04 0.96 0.92]);
        vizRanking(ax, R);
        app.ui.optApply.Enable = 'off';
        app.ui.optInfo.Text = ['Ranking saved: ' out.file '  (rankedTargets reads it; the ranked optimizer orders its stages by it)'];
        app.setStatus(sprintf('Ranking study done in %.0f s; top: %s (%.2f points).', R.Properties.UserData.time_s, R.Quantity{1}, R.PointsAtStake(1)));
    end
    function showDrivelineResult(app, out)
        r = out.result; dl0 = app.car.powertrain.driveline; dl1 = out.car.powertrain.driveline;
        rows = cell(0, 4);
        rows(end+1, :) = {'Objective (points-weighted time, lower is better)', app.fmt(r.J0), app.fmt(r.J), ternary(r.accepted, 'accepted', 'NOT applied: no gain')};
        rows(end+1, :) = {'Final drive', sprintf('%.3f', dl0.final_drive), sprintf('%.3f', dl1.final_drive), sprintf('continuous optimum %.3f', r.ratioStar)};
        rows(end+1, :) = {'Sprockets front / rear [teeth]', sprintf('%d / %d', getfield_or(dl0, 'frontSprocketTeeth', NaN), getfield_or(dl0, 'rearSprocketTeeth', NaN)), sprintf('%d / %d', r.best.front, r.best.rear), 'integer pairs within 8 % of the optimum'};
        rows(end+1, :) = {'Chain links / centre distance [mm]', '', sprintf('%d / %.1f', r.best.chain.links, r.best.chain.centre_mm), sprintf('even links, target %.0f mm', getfield_or(dl0, 'chainCentreTarget_mm', 400))};
        names = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
        for k = 1:4
            if isfinite(r.times0(k)), rows(end+1, :) = {[names{k} ' time [s]'], sprintf('%.3f', r.times0(k)), sprintf('%.3f', r.times(k)), ''}; end %#ok<AGROW>
        end
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        ax = uiaxes(app.ui.optPanel, 'Units', 'normalized', 'Position', [0.06 0.08 0.9 0.86]);
        plot(ax, r.ratioScan.final_drive, r.ratioScan.J, '-o', 'LineWidth', 1.5); hold(ax, 'on');
        scatter(ax, r.pairs.ratio, r.pairs.J, 36, 'filled');
        plot(ax, r.best.ratio, r.J, 'p', 'MarkerSize', 14, 'MarkerFaceColor', [0.9 0.5 0.1], 'MarkerEdgeColor', 'k');
        hold(ax, 'off'); grid(ax, 'on'); xlabel(ax, 'final drive (rear / front teeth)'); ylabel(ax, 'objective');
        title(ax, 'Driveline: continuous scan (line), integer sprocket pairs (dots), chosen (star)');
        legend(ax, {'continuous', 'sprocket pairs', 'chosen'}, 'Location', 'best');
        app.ui.optApply.Enable = ternary(r.accepted, 'on', 'off');
        app.ui.optInfo.Text = r.report;
        app.setStatus(sprintf('Driveline optimizer done in %.0f s: %s', r.time_s, r.report));
    end
    function showSetupResult(app, out)
        r = out.result;
        rows = cell(0, 4);
        rows(end+1, :) = {'Objective (points lost, lower is better)', app.fmt(r.J0), app.fmt(r.J), 'minimise'};
        for k = 1:numel(r.vars), rows(end+1, :) = {r.labels{k}, app.fmt(r.x0(k)), app.fmt(r.x(k)), sprintf('%g - %g', r.lb(k), r.ub(k))}; end %#ok<AGROW>
        for k = 1:numel(r.events), rows(end+1, :) = {[r.events{k} ' time [s]'], sprintf('%.3f', r.times0(k)), sprintf('%.3f', r.times(k)), ''}; end %#ok<AGROW>
        if ~isempty(r.stability0)
            s0 = r.stability0; s1 = r.stability;
            rows(end+1, :) = {'Understeer gradient @15 [deg/g]', app.fmt(s0.understeerGradient_degPerG), app.fmt(s1.understeerGradient_degPerG), '-0.5 .. 3'};
            rows(end+1, :) = {'Static stability @20 [N m/deg]', app.fmt(s0.staticMargin20_NmPerDeg), app.fmt(s1.staticMargin20_NmPerDeg), '> 0'};
            rows(end+1, :) = {'Trail-brake late-braking margin [m]', app.fmt(s0.trailLateLimit_m), app.fmt(s1.trailLateLimit_m), 'higher is better'};
        end
        rows(end+1, :) = {'Rules gate', '', app.passStr(r.rules.allPass), 'PASS'};
        rows(end+1, :) = {'Accepted', '', app.passStr(r.accepted), 'stability re-check'};
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        ax = uiaxes(app.ui.optPanel, 'Units', 'normalized', 'Position', [0.05 0.08 0.9 0.85]);
        plot(ax, 1:height(r.history), r.history.J, '.-', 'LineWidth', 1); hold(ax, 'on');
        plot(ax, 1:height(r.history), cummin(r.history.J), '-', 'LineWidth', 1.8);
        yline(ax, r.J0, '--', 'Label', 'starting car'); xlabel(ax, 'evaluation'); ylabel(ax, 'objective'); grid(ax, 'on');
        title(ax, sprintf('Setup optimizer (%s, %d evaluations, %.0f s)', r.method, r.nEvals, r.time_s), 'FontWeight', 'normal'); legend(ax, {'evaluated', 'best so far'});
        app.ui.optApply.Enable = 'on';
        if r.accepted, app.setStatus(sprintf('Setup optimizer done: objective %.2f -> %.2f.', r.J0, r.J));
        else, app.setStatus('Setup optimizer: result REJECTED by the stability re-check (see table); Apply keeps the current car.'); end
    end
    function showDamperResult(app, out)
        r = out.result;
        rows = {
            'Score (lower is better)', app.fmt(r.base.score), app.fmt(r.best.score), 'slalom error + settling + overshoot + body rates'
            'Low-speed clicks from closed', app.fmt(r.base.lsClicks), app.fmt(r.best.lsClicks), 'real detents'
            'High-speed turns from open', app.fmt(r.base.hsTurns), app.fmt(r.best.hsTurns), 'real detents'
            };
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        ax = uiaxes(app.ui.optPanel, 'Units', 'normalized', 'Position', [0.08 0.1 0.85 0.82]);
        imagesc(ax, r.lsClicks, r.hsTurns, r.J); axis(ax, 'xy'); colormap(ax, flipud(parula)); cb = colorbar(ax); cb.Label.String = 'score';
        hold(ax, 'on'); plot(ax, r.best.lsClicks, r.best.hsTurns, 'p', 'MarkerSize', 16, 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k');
        plot(ax, r.base.lsClicks, r.base.hsTurns, 'o', 'MarkerSize', 12, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');
        xlabel(ax, 'LS clicks from closed'); ylabel(ax, 'HS turns from open'); title(ax, 'Damper tuning score on the transient manoeuvres (star = best, circle = current)', 'FontWeight', 'normal');
        app.ui.optApply.Enable = 'on';
        app.setStatus(sprintf('Damper tuning done in %.0f s: LS %d / HS %.1f (score %.2f -> %.2f).', r.time_s, r.best.lsClicks, r.best.hsTurns, r.base.score, r.best.score));
    end
    function showCarResult(app, out)
        r = out.result; b = r.before; a = r.after;
        rows = {
            'Acceleration [s]', sprintf('%.3f', b.times(1)), sprintf('%.3f', a.times(1)), ''
            'Skidpad [s]', sprintf('%.3f', b.times(2)), sprintf('%.3f', a.times(2)), ''
            'Autocross [s]', sprintf('%.3f', b.times(3)), sprintf('%.3f', a.times(3)), ''
            'Endurance lap [s]', sprintf('%.3f', b.times(4)), sprintf('%.3f', a.times(4)), ''
            'Understeer gradient @15 [deg/g]', app.fmt(b.stability.understeerGradient_degPerG), app.fmt(a.stability.understeerGradient_degPerG), '-0.5 .. 3'
            'Trimmed limit @15 [g]', app.fmt(b.stability.ayMaxTrim15_g), app.fmt(a.stability.ayMaxTrim15_g), 'higher is better'
            'Static stability @20 [N m/deg]', app.fmt(b.stability.staticMargin20_NmPerDeg), app.fmt(a.stability.staticMargin20_NmPerDeg), '> 0'
            'Trail-brake overshoot [%]', app.fmt(b.stability.trailOvershoot_pct), app.fmt(a.stability.trailOvershoot_pct), '< 25'
            'Late-braking margin [m]', app.fmt(b.stability.trailLateLimit_m), app.fmt(a.stability.trailLateLimit_m), 'higher is better'
            'Rules gate', app.passStr(b.rules.allPass), app.passStr(a.rules.allPass), 'PASS'
            'Accepted by the robustness gate', '', app.passStr(r.accepted), ''
            };
        if isfield(r.stages, 'driveline')
            rd = r.stages.driveline;
            rows(end+1, :) = {'Final drive (sprockets)', sprintf('%.3f', app.car.powertrain.driveline.final_drive), sprintf('%d / %d = %.3f', rd.best.front, rd.best.rear, rd.best.ratio), ternary(rd.accepted, 'applied', 'not applied')};
        end
        if isfield(r, 'fixed') && ~isempty(r.fixed.spec.raw)
            rows(end+1, :) = {'Held (opts.fixed)', '', strjoin(r.fixed.spec.raw, ', '), ternary(isempty(r.fixed.unused), '', ['unused: ' strjoin(r.fixed.unused, ', ')])};
        end
        app.ui.optTable.Data = rows;
        delete(app.ui.optPanel.Children);
        ta = uitextarea(app.ui.optPanel, 'Units', 'normalized', 'Position', [0.02 0.02 0.96 0.96], 'Editable', 'off', 'Value', r.report(:), 'FontSize', 13);
        app.ui.optApply.Enable = 'on';
        app.setStatus(r.report{end});
    end
    function out = runOpt(app, prog, corner, o)
        app.ensureDerived('standard');
        prog(0.05, 'Baseline objective');
        vp = carToVp(app.car); [hpF, hpR] = carHardpoints(app.car);
        if strcmp(corner, 'front'), s0 = app.car.derived.sweepFront; else, s0 = app.car.derived.sweepRear; end
        if strcmp(corner, 'front'), hp0 = hpF; else, hp0 = hpR; end
        [c0, d0] = computeCornerDesignTargets(s0, corner, vp, struct('hp', hp0));
        o.progress = @(m) prog(0.5, m);
        [carOut, result] = optimizeCorner(app.car, corner, o);
        prog(1, 'Done');
        out = struct('car', carOut, 'result', result, 'baselineCost', c0, 'baselineDiag', d0, 'kind', 'corner');
    end
    function out = runSetupOpt(app, prog, o)
        app.ensureDerived('standard'); o.progress = prog;
        if ~isempty(app.customTrack), o.track = app.customTrack; end
        [carOut, result] = optimizeSetup(app.car, o);
        if ~result.accepted, carOut = app.car; end
        out = struct('car', carOut, 'result', result, 'kind', 'setup');
    end
    function out = runDamperOpt(app, prog, o)
        app.ensureDerived('standard'); o.progress = prog;
        [carOut, result] = tuneDampers(app.car, o);
        out = struct('car', carOut, 'result', result, 'kind', 'dampers');
    end
    function out = runDrivelineOpt(app, prog, o)
        app.ensureDerived('standard');
        o.progress = prog;
        [c, r] = optimizeDriveline(app.car, o);
        out = struct('car', c, 'result', r);
    end
    function out = runRanking(app, prog, o)
        app.ensureDerived('standard');
        o.progress = prog;
        o.outFile = fullfile(suiteRootDir(), 'reports', 'ranking', 'ranking.mat');
        ranking = rankingStudy(app.car, o);
        out = struct('ranking', ranking, 'file', o.outFile, 'kind', 'ranking');
    end
    function out = runCarOpt(app, prog, o)
        app.ensureDerived('standard'); o.progress = prog;
        [carOut, result] = optimizeCar(app.car, o);
        out = struct('car', carOut, 'result', result, 'kind', 'car');
    end
    function out = runReport(app, prog)
        app.ensureDerived('standard');
        o = struct('progress', prog, 'bench', app.benchStruct());
        if ~isempty(app.results) && isfield(app.results, 'accel'), o.results = app.results; end
        if ~isempty(app.optResult) && isfield(app.optResult, 'result') && isfield(app.optResult.result, 'report'), o.optimizer = app.optResult.result; end
        out = designReport(app.car, o);
    end
    function onApplyOpt(app)
        if isempty(app.optResult), return, end
        app.car = app.optResult.car;
        if isfield(app.car, 'derived'), app.stale.kin = false; else, app.stale.kin = true; end
        app.stale.lap = true; app.results = [];
        app.refreshBanner(); app.refreshParamTable(); app.refreshDerivedTable(); app.refreshSuspensionPage();
        app.ui.optApply.Enable = 'off';
        app.setStatus('Optimizer result applied to the car (use Vehicle > Save car to keep it).');
    end

    %% ------------------------------------------------------------- Design
    % The MR003 / MR004 frame pipeline of one reports/<NAME>/ folder (4 Nov 2026), one sub-tab per design step.
    % LAZY: the folder list is read when the page is first shown and a sub-tab loads / computes only when it is
    % opened (once per folder; Reload clears). Every plot goes through designViz, so a viz/app function that is not
    % written yet draws "viz pending" instead of failing. Files read from reports/<NAME>/: <NAME>_layout.mat (S frame
    % stations, B base layout, car), stage1j.mat (Tmin, T3), stage5.mat (optional: Efficiency inputs), and
    % <NAME>_benchmark / _mass_table / _frame_rules / _weldability / _envelopes (may not exist yet) / _tab_lengths /
    % _mounting_points .csv. The design car is car<NAME>() when the suite has it (carMR003 = the layout car + the
    % designed geometry, as the pipeline's dev scripts use it), else the car saved in the layout file.
    function buildDesignPage(app)
        p = app.pages.design; grey = [0.6 0.65 0.72];
        g = uigridlayout(p, [2 1]); g.RowHeight = {40, '1x'};
        tb = uigridlayout(g, [1 4]); tb.ColumnWidth = {95, 130, 80, '1x'}; tb.Padding = [0 0 0 0];
        uilabel(tb, 'Text', 'Design folder:', 'Tooltip', 'reports/<NAME>/ folders whose <NAME>_layout.mat holds S (frame stations), B (base layout) and car');
        app.ui.dsFolder = uidropdown(tb, 'Items', {'-'}, 'ValueChangedFcn', @(s, ~) app.onDesignFolder(s.Value));
        uibutton(tb, 'Text', 'Reload', 'Tooltip', 'Rescan reports/ and re-read the folder (each sub-tab recomputes when opened)', 'ButtonPushedFcn', @(~, ~) app.onDesignReload());
        app.ui.dsInfo = uilabel(tb, 'Text', 'MR003 / MR004 design pipeline: each sub-tab loads and computes when it is first opened.', 'FontColor', grey);
        tabs = uitabgroup(g, 'SelectionChangedFcn', @(~, ~) app.onDesignTab()); app.ui.dsTabs = tabs;
        % --- Points: FS 2027 dynamic points (D 9.1.1, scoring/fsScore2027.m), Efficiency (D 9.4, fsEfficiency2027), benchmark
        [c, b] = app.dsTab(tabs, 'Points', {'1x'});
        app.ui.dsLbl.points = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [3 2]); gb.Layout.Row = 2; gb.RowHeight = {'1.2x', '1x', '1x'}; gb.ColumnWidth = {'1x', '1.1x'}; gb.Padding = [0 0 0 0];
        app.ui.dsPtsTable = uitable(gb, 'ColumnName', {'Event', 'Time [s]', 'Tmin [s]', 'T / Tmin', 'Points', 'Max'}, 'RowName', {}, ...
            'ColumnEditable', [false true false false false false], 'ColumnWidth', {150, 75, 75, 65, 70, 50}, ...
            'Tooltip', 'Edit a time to see its points. fsScore2027 is uncapped below Tmin (an optimiser still sees the gain); A 1.2.8 caps the official score at Max.', ...
            'CellEditCallback', @(s, e) app.onDsPointsEdit(s, e));
        app.ui.dsPtsTable.Layout.Row = 1; app.ui.dsPtsTable.Layout.Column = 1;
        app.ui.dsEffTable = uitable(gb, 'ColumnName', {'Efficiency (D 9.4)', 'Value', 'Units'}, 'RowName', {}, 'ColumnEditable', [false true false], ...
            'ColumnWidth', {210, 90, 60}, 'Tooltip', 'Edit the first three rows. EF = T^2 E (T total Endurance driving time, E corrected fuel mass); points = 75 ((2 EFmin - EF) / EFmin)^2', ...
            'CellEditCallback', @(s, e) app.onDsEffEdit(s, e));
        app.ui.dsEffTable.Layout.Row = 2; app.ui.dsEffTable.Layout.Column = 1;
        app.ui.dsBenchTable = uitable(gb, 'RowName', {}, 'Tooltip', '<NAME>_benchmark.csv: FS points of the reference cars on the same courses');
        app.ui.dsBenchTable.Layout.Row = 3; app.ui.dsBenchTable.Layout.Column = 1;
        app.ui.dsPtsAx = uiaxes(gb); app.ui.dsPtsAx.Layout.Row = [1 3]; app.ui.dsPtsAx.Layout.Column = 2;
        % --- Frame rules: rules/checkFrameRules.m on the stations (or the pipeline CSV); margin = design margin + build tolerance
        [c, b] = app.dsTab(tabs, 'Frame rules', {50, 250, 170, '1x'});
        uilabel(c, 'Text', 'Source:');
        app.ui.dsRulesSrc = uidropdown(c, 'Items', {'live: checkFrameRules(S)', 'pipeline CSV: <NAME>_frame_rules.csv'}, 'ValueChangedFcn', @(~, ~) app.redrawDesignTab());
        app.ui.dsRulesTol = uicheckbox(c, 'Text', 'include build tolerance', 'Value', true, 'ValueChangedFcn', @(~, ~) app.redrawDesignTab(), ...
            'Tooltip', 'ISO 13920 class B (chassis/buildTolerance.m) added to the margin of every gate / packaging row: pass = passes with design margin + build tolerance. Live source only.');
        app.ui.dsLbl.rules = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [1 2]); gb.Layout.Row = 2; gb.ColumnWidth = {'1.3x', '1x'}; gb.Padding = [0 0 0 0];
        app.ui.dsRulesTable = uitable(gb, 'RowName', {});
        app.ui.dsRulesAx = uiaxes(gb);
        % --- Weldability: rules/weldabilityCheck.m (report only, never a constraint)
        [c, b] = app.dsTab(tabs, 'Weldability', {50, 250, '1x'});
        uilabel(c, 'Text', 'Source:');
        app.ui.dsWeldSrc = uidropdown(c, 'Items', {'live: weldabilityCheck(S)', 'pipeline CSV: <NAME>_weldability.csv'}, 'ValueChangedFcn', @(~, ~) app.redrawDesignTab(), ...
            'Tooltip', 'The pipeline CSV also flags tabs within 1 OD of a crowded node (it ran with the tab feet of the CAD export)');
        app.ui.dsLbl.weld = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [1 2]); gb.Layout.Row = 2; gb.ColumnWidth = {'1.2x', '1x'}; gb.Padding = [0 0 0 0];
        app.ui.dsWeldTable = uitable(gb, 'RowName', {});
        app.ui.dsWeldAx = uiaxes(gb);
        % --- Frame members: optimizeFrameMembers (the saved <NAME>_frame.mat R / R2, or a run here), else the beam FE of
        % structure/frameTorsionFE.m. Controls: the run (lap-spectrum fatigue, design life, the two static safety factors),
        % the kerb-strike design loads, which result, the colouring and which table
        [c, b] = app.dsTab(tabs, 'Frame members', {125, 85, 70, 48, 62, 45, 52, 52, 52, 95, 80, 40, 135, '1x'});
        uibutton(c, 'Text', 'Optimise members', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onDsOptimizeMembers(), ...
            'Tooltip', ['R = optimizeFrameMembers(FM, car, opts): FM = frameMacroModel of the CAD variable set exported from the design car, S and B; ' ...
            'opts.fatigue = frameFatigueSpectrum(car, FM) when Fatigue is ticked; Kscale 1 (car K = the free-free FE K); the kerb loads when computed; minutes']);
        uibutton(c, 'Text', 'Kerb loads', 'ButtonPushedFcn', @(~, ~) app.onDsKerbLoads(), ...
            'Tooltip', 'structure/kerbStrikeLoads(car): the rare vertical / curb design factors from the 36-state transient over a 50 mm kerb (30-60 s); the next Optimise run uses them');
        app.ui.dsFatigue = uicheckbox(c, 'Text', 'Fatigue', 'Value', true, 'ValueChangedFcn', @(~, ~) app.onDsFatigueToggle(), ...
            'Tooltip', 'opts.fatigue = frameFatigueSpectrum(car, FM, designLife_km): welded-joint fatigue on the lap spectrum (EN 1993-1-9 detail category 45 MPa, m 5, gammaMf 1.15)');
        uilabel(c, 'Text', 'Life km', 'Tooltip', 'Fatigue design life, km (frameFatigueSpectrum opts.designLife_km; team decision 4 Nov 2026: 1100 km = one season)');
        app.ui.dsLife = uieditfield(c, 'numeric', 'Value', 1100, 'Limits', [10 1e5], 'Tooltip', 'Fatigue design life, km');
        uilabel(c, 'Text', 'SF lap', 'Tooltip', ['opts.SFstress: on the welded yield (180 MPa) for the STATIC check of the recurring lap-sim peak (ggv) cases. ' ...
            '1.15 with Fatigue on (fatigue is then checked separately), 1.5 without (it then stands in for fatigue)']);
        app.ui.dsSFstress = uieditfield(c, 'numeric', 'Value', 1.15, 'Limits', [1 3]);
        uilabel(c, 'Text', 'SF rare', 'Tooltip', 'opts.SFdesign: on the welded yield for the rare kerb-strike / curb design cases (default 1.15)');
        app.ui.dsSFdesign = uieditfield(c, 'numeric', 'Value', 1.15, 'Limits', [1 3]);
        app.ui.dsMembersResult = uidropdown(c, 'Items', {'design (R)'}, 'ValueChangedFcn', @(~, ~) app.drawDsMembers(), ...
            'Tooltip', 'R = the design result; R2 = the edge alternative (SF 1.0 / 1.0, gammaMf 1.0) - in the saved <NAME>_frame.mat only');
        app.ui.dsMembersMode = uidropdown(c, 'Items', {'sku', 'ruleClass', 'stress', 'fatigue', 'energy'}, 'Value', 'energy', 'ValueChangedFcn', @(~, ~) app.drawDsMembers(), ...
            'Tooltip', 'Colour by tube SKU, FSAE size class, governing utilisation (static / fatigue / column), per-element fatigue utilisation, or torsional strain-energy share (the beam FE has only the energy share)');
        uilabel(c, 'Text', 'Table:');
        app.ui.dsMembersView = uidropdown(c, 'Items', {'members', 'FEA hotspots', 'mount flags', 'CAD foot check', 'braces', 'alternatives', 'notes / stuck', 'settings / fatigue', 'kerb loads'}, ...
            'ValueChangedFcn', @(~, ~) app.drawDsMembers(), 'Tooltip', 'What the table shows (FEA hotspots: the 15 most-utilised elements, as the pipeline''s <NAME>_FEA_hotspots.csv)');
        b.RowHeight = {38, 34, '1x'};                                    % the control row is full: the message gets its own row
        app.ui.dsLbl.members = uilabel(b, 'Text', '', 'FontColor', grey, 'WordWrap', 'on'); app.ui.dsLbl.members.Layout.Row = 2; app.ui.dsLbl.members.Layout.Column = 1;
        gb = uigridlayout(b, [2 2]); gb.Layout.Row = 3; gb.ColumnWidth = {'1x', '1.2x'}; gb.RowHeight = {'1.3x', '1x'}; gb.Padding = [0 0 0 0];
        app.ui.dsMembersTable = uitable(gb, 'RowName', {}); app.ui.dsMembersTable.Layout.Row = [1 2]; app.ui.dsMembersTable.Layout.Column = 1;
        app.ui.dsMembersAx = uiaxes(gb); app.ui.dsMembersAx.Layout.Row = 1; app.ui.dsMembersAx.Layout.Column = 2;
        app.ui.dsSkusAx = uiaxes(gb); app.ui.dsSkusAx.Layout.Row = 2; app.ui.dsSkusAx.Layout.Column = 2;
        % --- Packaging: chassis/packagingEnvelopes.m keep-out boxes (fuel cell, radiator, electrics, muffler)
        [c, b] = app.dsTab(tabs, 'Packaging', {50, 270, '1x'});
        uilabel(c, 'Text', 'Source:');
        app.ui.dsPkgSrc = uidropdown(c, 'Items', {'live: packagingEnvelopes (~3 s)', 'pipeline CSV: <NAME>_envelopes.csv'}, 'ValueChangedFcn', @(~, ~) app.redrawDesignTab());
        app.ui.dsLbl.pkg = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [2 1]); gb.Layout.Row = 2; gb.RowHeight = {'2x', '1x'}; gb.Padding = [0 0 0 0];
        app.ui.dsPkgAx = uiaxes(gb);
        app.ui.dsPkgTable = uitable(gb, 'RowName', {});
        % --- Unsprung: mass/unsprungModel.m (when it exists) and the car's current unsprung mass / wheel spin inertia
        [c, b] = app.dsTab(tabs, 'Unsprung', {115, '1x'});
        uibutton(c, 'Text', 'Apply to car', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onDsApplyUnsprung(), ...
            'Tooltip', 'Build the unsprung model from the ACTIVE car (Vehicle page) and write it into that car: applyUnsprungModel(car) when the suite has it, else car.mass unsprung per corner / wheel spin inertia / unsprung CG height');
        app.ui.dsLbl.unsprung = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [1 2]); gb.Layout.Row = 2; gb.ColumnWidth = {'1x', '1.3x'}; gb.Padding = [0 0 0 0];
        app.ui.dsUnsTable = uitable(gb, 'ColumnName', {'Quantity', 'Value', 'Units'}, 'RowName', {}, 'ColumnWidth', {320, 130, 60});
        app.ui.dsUnsAx = uiaxes(gb);
        % --- CAD export: cad/exportFrameVariables.m (the SolidWorks variable file) + the pipeline's tab / mount tables
        [c, b] = app.dsTab(tabs, 'CAD export', {150, '1x'});
        uibutton(c, 'Text', 'Export variables...', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onDsExport(), ...
            'Tooltip', 'cad/exportFrameVariables(car, S, B, file): every hardpoint and frame station the MR00x SolidWorks macros read ("NAME" = value, mm); link it in Tools > Equations');
        app.ui.dsLbl.cad = uilabel(c, 'Text', '', 'FontColor', grey, 'WordWrap', 'on');
        gb = uigridlayout(b, [1 2]); gb.Layout.Row = 2; gb.ColumnWidth = {'1x', '1.6x'}; gb.Padding = [0 0 0 0];
        app.ui.dsTabTable = uitable(gb, 'RowName', {}, 'Tooltip', 'Tab lengths of the suspension pickups (pass_8_25: 8..25 mm)');
        app.ui.dsMountTable = uitable(gb, 'RowName', {}, 'Tooltip', 'Every frame mounting point for the CAD (left side; the right mirrors except engine / diff)');
        app.ui.dsTables = [app.ui.dsPtsTable, app.ui.dsEffTable, app.ui.dsBenchTable, app.ui.dsRulesTable, app.ui.dsWeldTable, ...
            app.ui.dsMembersTable, app.ui.dsPkgTable, app.ui.dsUnsTable, app.ui.dsTabTable, app.ui.dsMountTable];
        app.ui.dsAxes = [app.ui.dsPtsAx, app.ui.dsRulesAx, app.ui.dsWeldAx, app.ui.dsMembersAx, app.ui.dsSkusAx, app.ui.dsPkgAx, app.ui.dsUnsAx];
        app.ui.dsList = struct('label', {}, 'name', {}, 'folder', {});
    end

    function [c, b] = dsTab(~, tabs, title, widths)
        % one Design sub-tab: a control row (column widths) above row 2 of b, where the caller puts the body
        t = uitab(tabs, 'Title', title);
        b = uigridlayout(t, [2 1]); b.RowHeight = {38, '1x'};
        c = uigridlayout(b, [1 numel(widths)]); c.ColumnWidth = widths; c.Padding = [0 0 0 0];
    end

    function scanDesignFolders(app)
        % reports/<folder>/ holding a <NAME>_layout.mat with S, B and car (MR003 now, MR004 later); keeps the selection
        root = fullfile(suiteRootDir(), 'reports'); d = dir(root); d = d([d.isdir] & ~startsWith({d.name}, '.'));
        [~, o] = sort({d.name}); d = d(o);
        L = struct('label', {}, 'name', {}, 'folder', {});
        for k = 1:numel(d)
            f = fullfile(root, d(k).name); m = dir(fullfile(f, '*_layout.mat')); if isempty(m), continue, end
            nm = d(k).name; if ~any(strcmp({m.name}, [nm '_layout.mat'])), nm = regexprep(m(1).name, '_layout\.mat$', ''); end
            try w = whos('-file', fullfile(f, [nm '_layout.mat'])); catch, continue, end
            if ~all(ismember({'S', 'B', 'car'}, {w.name})), continue, end     % a design layout, not e.g. a mass-layout study
            L(end+1) = struct('label', d(k).name, 'name', nm, 'folder', f); %#ok<AGROW>
        end
        prev = app.ui.dsFolder.Value; app.ui.dsList = L;
        if isempty(L)
            app.ui.dsFolder.Items = {'(none)'}; app.resetDesign(0);
            app.ui.dsInfo.Text = 'No design folder: no reports/<NAME>/<NAME>_layout.mat holding S, B and car.'; return
        end
        app.ui.dsFolder.Items = {L.label};
        k = find(strcmp({L.label}, prev), 1); if isempty(k), k = numel(L); end    % default: the newest iteration
        app.ui.dsFolder.Value = L(k).label; app.resetDesign(k);
    end

    function resetDesign(app, k)
        % select design folder k of app.ui.dsList (0 = none) and clear every sub-tab; each recomputes when next opened
        keys = MRSolveLegacyApp.dsTabList();
        D = struct('folder', '', 'name', '', 'L', [], 'car', [], 'carSrc', '', 'points', [], 'rules', [], 'weld', [], ...
            'fe', [], 'members', [], 'members2', [], 'membersSrc', '', 'kerb', [], 'pkg', [], 'U', [], 'vizErrors', {{}}, 'drawn', struct(), 'status', struct());
        for j = 1:numel(keys), D.drawn.(keys{j}) = false; D.status.(keys{j}) = ''; app.ui.dsLbl.(keys{j}).Text = ''; end
        app.ui.dsMembersResult.Items = {'design (R)'}; app.ui.dsMembersResult.Value = 'design (R)';
        if k > 0, D.folder = app.ui.dsList(k).folder; D.name = app.ui.dsList(k).name; end
        app.design = D;
        for h = app.ui.dsTables, h.Data = []; end
        for a = app.ui.dsAxes, cla(a, 'reset'); end
        if k > 0
            app.ui.dsInfo.Text = sprintf('reports/%s/%s_layout.mat (S stations, B base layout, car). Each sub-tab loads and computes when it is first opened.', app.ui.dsList(k).label, D.name);
            app.setStatus(sprintf('Design folder: reports/%s', app.ui.dsList(k).label));
        end
    end

    function onDesignFolder(app, label)
        k = find(strcmp({app.ui.dsList.label}, label), 1); if isempty(k), return, end
        app.resetDesign(k); app.onDesignTab();
    end

    function onDesignReload(app)
        app.design = []; app.onDesignTab();                % rescans reports/ (keeps the folder when it still exists)
    end

    function showDesignTab(app, title)
        % open a Design sub-tab by its title (scripts / tests: setting SelectedTab alone fires no callback)
        if ~strcmp(app.nav.Value, 'Design'), app.showPage('Design'); end
        t = app.ui.dsTabs.Children(strcmp({app.ui.dsTabs.Children.Title}, title));
        app.ui.dsTabs.SelectedTab = t(1); app.onDesignTab();
    end

    function onDesignTab(app)
        % the selected sub-tab is opened: load / compute it once per design folder (again after an error)
        if isempty(app.design), app.scanDesignFolders(); end
        k = app.dsKey();
        if isempty(app.design.folder), app.dsMsg(k, 'No design folder: no reports/<NAME>/<NAME>_layout.mat holding S, B and car.', 'error'); return, end
        if app.design.drawn.(k), return, end
        drawnow;                                            % a newly shown tab has no size until it is drawn
        app.design.status.(k) = '';
        switch k
            case 'points',   app.refreshDsPoints();
            case 'rules',    app.refreshDsRules();
            case 'weld',     app.refreshDsWeld();
            case 'members',  app.refreshDsMembers();
            case 'pkg',      app.refreshDsPkg();
            case 'unsprung', app.refreshDsUnsprung();
            case 'cad',      app.refreshDsCad();
        end
        app.design.drawn.(k) = ~strcmp(app.design.status.(k), 'error');
    end

    function redrawDesignTab(app)
        % a control of the open sub-tab changed: compute it again
        if isempty(app.design), return, end
        app.design.drawn.(app.dsKey()) = false; app.onDesignTab();
    end

    function k = dsKey(app)
        [keys, titles] = MRSolveLegacyApp.dsTabList(); k = keys{strcmp(titles, app.ui.dsTabs.SelectedTab.Title)};
    end

    function f = dsFile(app, suffix)
        f = fullfile(app.design.folder, [app.design.name suffix]);
    end

    function dsMsg(app, k, msg, status)
        % the visible message of Design sub-tab k (an error also goes to the status bar); status 'ok' | 'pending' | 'error'
        if nargin < 4, status = 'ok'; end
        cols = struct('ok', [0.6 0.65 0.72], 'pending', [0.95 0.78 0.25], 'error', [1 0.6 0.4]);
        lbl = app.ui.dsLbl.(k); lbl.Text = msg; lbl.Tooltip = msg; lbl.FontColor = cols.(status);
        if ~isempty(app.design), app.design.status.(k) = status; end
        if strcmp(status, 'error'), app.setStatus(['Design: ' msg]); end
    end

    function L = dsLayout(app, k)
        % <NAME>_layout.mat (S frame stations, B base layout, car), loaded once per folder
        L = app.design.L; if ~isempty(L), return, end
        f = app.dsFile('_layout.mat');
        try
            L = load(f, 'S', 'B', 'car');
            if ~isfield(L, 'S') || ~isstruct(L.S), error('FSAE:design', 'no frame stations S in the file'); end
        catch ME
            app.dsMsg(k, sprintf('Cannot load %s: %s', f, ME.message), 'error'); L = []; return
        end
        app.design.L = L;
    end

    function car = designCar(app, k)
        % the designed car: car<NAME>() when the suite has it, else the car saved in <NAME>_layout.mat (built once)
        car = app.design.car; if ~isempty(car), return, end
        fn = ['car' app.design.name]; src = '';
        if exist(fn, 'file') == 2
            car = app.dsRun(@(prog) app.buildDesignCar(prog, fn), ['Design car: ' fn '()']);
            if ~isempty(car), src = [fn '()']; else, src = sprintf(' (%s() failed)', fn); end
        end
        if isempty(car)
            L = app.dsLayout(k); if isempty(L), return, end
            if ~isfield(L, 'car'), app.dsMsg(k, sprintf('No car in %s_layout.mat', app.design.name), 'error'); return, end
            car = L.car; src = sprintf('%s_layout.mat car "%s"%s', app.design.name, getfield_or(getfield_or(car, 'meta', struct()), 'name', '?'), src);
        end
        app.design.car = car; app.design.carSrc = src;
    end

    function out = dsRun(app, fn, ttl)
        % runWithProgress, or a plain call when the window is hidden (tests): uiprogressdlg / uialert need a visible figure
        if app.fig.Visible == "on", out = app.runWithProgress(fn, ttl); return, end
        try
            out = fn(@(~, ~) []);
        catch ME
            app.setStatus(['Error: ' ME.message]); out = [];
        end
    end

    function car = buildDesignCar(~, prog, fn)
        prog(0.1, [fn '(): layout + designed geometry']); car = feval(fn); prog(1, 'Done');
    end

    function ok = designViz(app, name, ax, varargin)
        % draw with viz/app/<name>.m when it exists, else "viz pending" in the axes (the dashboards are written
        % separately: the page works before and after they land); a viz error is shown in the axes, not raised
        ok = false;
        if exist(name, 'file') ~= 2, app.axesNote(ax, sprintf('%s: viz pending', name)); return, end
        try
            cla(ax, 'reset'); feval(name, ax, varargin{:}); ok = true;
        catch ME
            app.axesNote(ax, sprintf('%s failed: %s', name, ME.message));
            if ~isempty(app.design), app.design.vizErrors{end+1} = sprintf('%s: %s', name, ME.message); end
        end
    end

    function axesNote(~, ax, msg)
        cla(ax, 'reset'); ax.XTick = []; ax.YTick = []; ax.Box = 'on';      % reset also deletes a legend / colorbar
        text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', [0.6 0.65 0.72], 'Interpreter', 'none', 'FontSize', 12);
    end

    % --- Points
    function refreshDsPoints(app)
        D = app.design; notes = {}; st = 'ok';
        Pt = struct('T', nan(1, 4), 'Tmin', nan(1, 4), 'src', 'No times', 'endTotal_s', NaN, 'fuel_kg', NaN, 'EFmin', NaN, ...
            'effSrc', 'type them: stage5.mat not in the folder yet', 'notes', {{}}, 'status', 'ok');
        try
            J = load(fullfile(D.folder, 'stage1j.mat'));
            Pt.Tmin = reshape(J.Tmin, 1, 4);
            if isfield(J, 'T3'), Pt.T = reshape(J.T3, 1, 4); Pt.src = 'Times: stage1j.mat T3 (the stage-1 pick)'; else, Pt.src = 'stage1j.mat has no T3: type the times'; end
        catch ME
            notes{end+1} = ['stage1j.mat: ' ME.message]; st = 'error';
        end
        f5 = fullfile(D.folder, 'stage5.mat');                % optional (tests/dev/dev_mr003_stage5.m): a note when it does not fit
        if isfile(f5)
            try
                E = load(f5, 'EFmin', 'X0');
                Pt.EFmin = E.EFmin; Pt.endTotal_s = E.X0.Tend_total_s; Pt.fuel_kg = E.X0.fuel_kg; Pt.effSrc = 'stage5.mat EFmin and X0 (baseline gearing)';
            catch ME
                notes{end+1} = ['stage5.mat: ' ME.message];
            end
        end
        try
            app.ui.dsBenchTable.Data = readtable(app.dsFile('_benchmark.csv'), 'TextType', 'char');
        catch ME
            app.ui.dsBenchTable.Data = []; notes{end+1} = sprintf('%s_benchmark.csv: %s', D.name, ME.message); st = 'error';
        end
        Pt.notes = notes; Pt.status = st; app.design.points = Pt;
        app.drawDsPoints();
    end

    function drawDsPoints(app)
        if isempty(app.design) || isempty(app.design.points), return, end
        Pt = app.design.points;
        [~, per] = fsScore2027(Pt.T, Pt.Tmin); per(~isfinite(Pt.T)) = NaN; P = sum(per);   % a missing time is not Pmin
        [Pm, mx] = fsScore2027(Pt.Tmin, Pt.Tmin);                                           % at Tmin each event scores its Pmax
        eff = NaN; EF = NaN;
        if all(isfinite([Pt.endTotal_s, Pt.fuel_kg, Pt.EFmin])), [eff, EF] = fsEfficiency2027(Pt.endTotal_s, Pt.fuel_kg, Pt.EFmin); end
        tot = P; if isfinite(eff), tot = P + eff; end
        rows = [{'Acceleration'; 'Skidpad'; 'Autocross'; 'Endurance (lap)'}, num2cell(Pt.T'), num2cell(Pt.Tmin'), num2cell(Pt.T' ./ Pt.Tmin'), num2cell(per'), num2cell(mx')];
        app.ui.dsPtsTable.Data = [rows; {'Efficiency (D 9.4)', [], [], [], eff, 75}; {'Total', [], [], [], tot, Pm + 75}];
        app.ui.dsEffTable.Data = {'Endurance driving time (total)', Pt.endTotal_s, 's'; 'Fuel used (corrected)', Pt.fuel_kg, 'kg'
            'Field best EF (EFmin)', Pt.EFmin, 's^2 kg'; 'EF = T^2 E', EF, 's^2 kg'; 'Efficiency points', eff, 'of 75'};
        if isfinite(eff), es = sprintf('%.1f', eff); effS = struct('points', eff, 'EF', EF, 'EFmin', Pt.EFmin); else, es = 'pending'; effS = []; end
        msg = sprintf('%s. FS 2027 dynamic points %.1f of %.0f, Efficiency %s of 75 (inputs: %s).', Pt.src, P, Pm, es, Pt.effSrc);
        if ~isempty(Pt.notes), msg = [msg ' ' strjoin(Pt.notes, ' | ')]; end
        app.dsMsg('points', msg, Pt.status);
        app.designViz('vizFsPoints', app.ui.dsPtsAx, per, effS);            % effS = [] when Efficiency is not scored
    end

    function onDsPointsEdit(app, src, ev)
        k = ev.Indices(1); v = ev.NewData; if ischar(v) || isstring(v), v = str2double(v); end
        if k > 4 || isempty(v) || ~isfinite(v) || v <= 0, src.Data{k, ev.Indices(2)} = ev.PreviousData; return, end
        app.design.points.T(k) = v; app.drawDsPoints();
        app.setStatus(sprintf('Design > Points: %s time %.3f s', src.Data{k, 1}, v));
    end

    function onDsEffEdit(app, src, ev)
        k = ev.Indices(1); v = ev.NewData; if ischar(v) || isstring(v), v = str2double(v); end
        f = {'endTotal_s', 'fuel_kg', 'EFmin'};
        if k > 3 || isempty(v) || ~isfinite(v) || v <= 0, src.Data{k, ev.Indices(2)} = ev.PreviousData; return, end
        app.design.points.(f{k}) = v; app.design.points.effSrc = 'edited'; app.drawDsPoints();
    end

    % --- Frame rules
    function refreshDsRules(app)
        live = startsWith(app.ui.dsRulesSrc.Value, 'live'); app.ui.dsRulesTol.Enable = live;
        if live
            L = app.dsLayout('rules'); if isempty(L), return, end
            tol = logical(app.ui.dsRulesTol.Value);
            try
                if tol, R = checkFrameRules(L.S); else, R = checkFrameRules(L.S, struct('tolerance', false)); end
            catch ME
                app.dsMsg('rules', ['checkFrameRules failed: ' ME.message], 'error'); return
            end
            T = R.table; src = sprintf('Live checkFrameRules(S), build tolerance %s', ternary(tol, 'ON', 'OFF'));
        else
            f = app.dsFile('_frame_rules.csv');
            try
                o = detectImportOptions(f, 'TextType', 'char'); o = setvartype(o, intersect({'limit', 'sense', 'note'}, o.VariableNames), 'char');
                T = readtable(f, o); T.pass = logical(T.pass);
            catch ME
                app.dsMsg('rules', sprintf('Cannot read %s: %s', f, ME.message), 'error'); return
            end
            src = sprintf('%s_frame_rules.csv (pipeline record, run with the cockpit obstacles)', app.design.name);
        end
        app.design.rules = T; app.ui.dsRulesTable.Data = T;
        removeStyle(app.ui.dsRulesTable);
        bad = find(~T.pass); if ~isempty(bad), addStyle(app.ui.dsRulesTable, uistyle('BackgroundColor', [0.55 0.15 0.15]), 'row', bad); end
        app.dsMsg('rules', sprintf('%s: %d rows, %d FAIL. A row passes when its value clears the limit + margin (design margin + build tolerance).', src, height(T), numel(bad)));
        app.designViz('vizRuleMargins', app.ui.dsRulesAx, T);
    end

    % --- Weldability
    function refreshDsWeld(app)
        live = startsWith(app.ui.dsWeldSrc.Value, 'live'); L = [];
        if live
            L = app.dsLayout('weld'); if isempty(L), return, end
            try
                W = weldabilityCheck(L.S);
            catch ME
                app.dsMsg('weld', ['weldabilityCheck failed: ' ME.message], 'error'); return
            end
            src = 'Live weldabilityCheck(S) (node angles, tubes per node, bend radii; the tab flags are in the pipeline CSV)';
        else
            f = app.dsFile('_weldability.csv');
            try
                W = readtable(f, 'TextType', 'char');
            catch ME
                app.dsMsg('weld', sprintf('Cannot read %s: %s', f, ME.message), 'error'); return
            end
            src = sprintf('%s_weldability.csv (pipeline record, incl. tab-near-node flags)', app.design.name);
            if ~isempty(app.design.L), L = app.design.L; elseif isfile(app.dsFile('_layout.mat')), L = app.dsLayout('weld'); end
        end
        app.design.weld = W; app.ui.dsWeldTable.Data = W;
        app.dsMsg('weld', sprintf('%s: %d flags at %d nodes. REPORT ONLY - never a constraint.', src, height(W), numel(unique(W.node))));
        if isempty(L), app.axesNote(app.ui.dsWeldAx, 'no frame stations (layout not loaded)'); else, app.designViz('vizWeldFlags', app.ui.dsWeldAx, L.S, W); end
    end

    % --- Frame members
    function refreshDsMembers(app)
        L = app.dsLayout('members'); if isempty(L), return, end
        % a saved optimiser result is shown without re-running it: the pipeline's <NAME>_frame.mat (frame, R, R2 -
        % tests/dev/dev_mr004_stage3.m), or this page's own <NAME>_frame_app.mat (R) when that one is newer
        if isempty(app.design.members)
            f = app.dsFile('_frame.mat'); fa = app.dsFile('_frame_app.mat');
            if isfile(fa)
                da = dir(fa); df = dir(f); if isempty(df) || da.datenum > df.datenum, f = fa; end
            end
            if isfile(f)
                try
                    Fr = load(f);
                    if isfield(Fr, 'R') && isstruct(Fr.R), app.design.members = Fr.R; end
                    if isfield(Fr, 'R2') && isstruct(Fr.R2) && ~isempty(fieldnames(Fr.R2)), app.design.members2 = Fr.R2; end   % R2 = [] when the edge run failed
                    [~, fn, fx] = fileparts(f); app.design.membersSrc = [fn fx];
                catch ME
                    app.dsMsg('members', ['saved frame result unreadable: ' ME.message], 'error');
                end
            end
        end
        app.dsMembersResultItems();
        if isempty(app.design.members)
            try
                app.design.fe = frameTorsionFE(L.S);
            catch ME
                app.dsMsg('members', ['frameTorsionFE failed: ' ME.message], 'error'); return
            end
        end
        app.drawDsMembers();
    end

    function dsMembersResultItems(app)
        % the Result dropdown: the design R, plus the edge alternative R2 when the saved file has it
        items = {'design (R)'}; if ~isempty(app.design.members2), items{end + 1} = 'edge (R2)'; end
        dd = app.ui.dsMembersResult; dd.Items = items;
        if ~ismember(dd.Value, items), dd.Value = items{1}; end
    end

    function R = dsMembersShown(app)
        % the optimiser result the page shows: R, or R2 when "edge (R2)" is picked and loaded
        R = app.design.members;
        if startsWith(app.ui.dsMembersResult.Value, 'edge') && ~isempty(app.design.members2), R = app.design.members2; end
    end

    function drawDsMembers(app)
        if isempty(app.design), return, end
        R = app.dsMembersShown(); T = app.design.fe; mode = app.ui.dsMembersMode.Value;
        app.dsMembersShowTable(R, T);
        if ~isempty(R)
            stk = cellstr(getfield_or(R, 'stuck', {}));
            app.dsMsg('members', app.dsMembersSummary(R), ternary(isempty(stk), 'ok', 'pending'));   % amber while members are stuck
            app.designViz('vizFrameMembers', app.ui.dsMembersAx, R, mode); app.designViz('vizFrameSkus', app.ui.dsSkusAx, R);
        elseif ~isempty(T)
            if exist('optimizeFrameMembers', 'file') == 2, opt = 'Optimise members sizes every tube'; st = 'ok'; else, opt = 'optimizeFrameMembers: pending (not on the path yet)'; st = 'pending'; end
            app.dsMsg('members', sprintf('Beam FE of the stations (structure/frameTorsionFE.m): K = %.0f N m/deg, tube mass %.1f kg, %d members. %s.%s', ...
                T.K_NmPerDeg, T.mass_kg, height(T.members), opt, kerbNote(app.design.kerb)), st);
            app.designViz('vizFrameMembers', app.ui.dsMembersAx, T, mode);       % the FE result carries X / E / lab / members.energyShare
            app.axesNote(app.ui.dsSkusAx, 'Tube SKUs: after Optimise members (optimizeFrameMembers)');
        else
            app.dsMsg('members', ['No frame result yet.' kerbNote(app.design.kerb)]);
        end
    end

    function msg = dsMembersSummary(app, R)
        % one line of the optimiser contract: mass, car K (= free-free FE K x Kscale) vs the frame FE K, points, the static
        % safety factors, the fatigue check, braces / brackets / CAD feet / stuck members, the kerb loads in hand
        st = getfield_or(R, 'settings', struct()); Rb = getfield_or(R, 'baseline', struct()); stk = cellstr(getfield_or(R, 'stuck', {}));
        src = app.design.membersSrc; if isempty(src), src = 'run here'; end
        msg = sprintf(['%s [%s], %s: tubes %.2f kg (MR003 sizes %.2f), car K %.0f N m/deg (frame FE %.0f, Kscale %.2f), %+.2f pts vs baseline, ' ...
            'static SF %.2f lap / %.2f rare'], app.ui.dsMembersResult.Value, src, getfield_or(R, 'family', '?'), getfield_or(R, 'mass_kg', NaN), ...
            getfield_or(Rb, 'mass_kg', NaN), getfield_or(R, 'Kcar_NmPerDeg', NaN), getfield_or(R, 'K_NmPerDeg', NaN), getfield_or(R, 'Kscale', NaN), ...
            getfield_or(R, 'pointsDelta', NaN), getfield_or(st, 'SFstress', NaN), getfield_or(st, 'SFdesign', NaN));
        fat = getfield_or(R, 'fatigue', []);
        if isstruct(fat)
            msg = sprintf('%s; fatigue %g km (%.0f laps), dsC %g MPa, m %g, gammaMf %.2f', msg, getfield_or(fat, 'designLife_km', NaN), ...
                getfield_or(fat, 'nLapsLife', NaN), getfield_or(fat, 'DsigmaC_MPa', NaN), getfield_or(fat, 'm', NaN), getfield_or(fat, 'gammaMf', NaN));
        else
            msg = [msg '; no fatigue check (the lap SF stands in for it)'];
        end
        fc = footCheckOf(R); nOff = 0; if ismember('cadFootToTube_mm', fc.Properties.VariableNames), nOff = nnz(fc.cadFootToTube_mm > 1); end
        msg = sprintf('%s; %d mount braces, %d mount brackets, %d CAD feet off a tube, %d stuck', msg, height(tableOr(R, 'braces')), ...
            nnzCol(tableOr(R, 'mountFlags'), 'needsBracket'), nOff, numel(stk));
        if ~isempty(stk), msg = sprintf('%s (%s)', msg, strjoin(stk(:)', ', ')); end
        msg = [msg '.' kerbNote(app.design.kerb)];
    end

    function dsMembersShowTable(app, R, T)
        % the table the "Table:" dropdown picks; rows over their limit / CAD feet off a tube in red, mount points that need a
        % bracket and fatigue-governed members in amber
        t = app.ui.dsMembersTable; removeStyle(t); D = table(); hi = []; warnRows = [];
        vw = app.ui.dsMembersView.Value;
        switch vw
            case 'members'
                if ~isempty(R), D = tableOr(R, 'members'); elseif ~isempty(T) && isfield(T, 'members') && istable(T.members), D = T.members; end
                v = D.Properties.VariableNames;
                if all(ismember({'stressRatio', 'bucklingRatio'}, v)), hi = find(max(D.stressRatio, D.bucklingRatio) > 1); end
                if ismember('governingCase', v), warnRows = find(strcmp(cellstr(D.governingCase), 'Fatigue (lap spectrum)')); end
            case 'FEA hotspots'
                D = hotspotTable(R);                            % from the shown result (so R2 too); else the pipeline's CSV
                if height(D) == 0
                    f = app.dsFile('_FEA_hotspots.csv');
                    if isfile(f), D = readtable(f, 'TextType', 'char'); else, D = noteTable(sprintf('No optimiser result with element ratios and no %s yet.', f)); end
                end
                rc = intersect({'staticRatio', 'bucklingRatio', 'fatigueRatio', 'ratio'}, D.Properties.VariableNames);
                if ~isempty(rc), hi = find(any(D{:, rc} > 1, 2)); end
            case 'mount flags'
                D = tableOr(R, 'mountFlags');
                if height(D) == 0 && isfile(app.dsFile('_mount_flags.csv')), D = readtable(app.dsFile('_mount_flags.csv'), 'TextType', 'char'); end
                if ismember('needsBracket', D.Properties.VariableNames), warnRows = find(logical(D.needsBracket)); end
            case 'CAD foot check'
                D = footCheckOf(R);                             % frameMacroModel FM.footCheck: > 1 mm = the FE and the CAD disagree
                if ismember('cadFootToTube_mm', D.Properties.VariableNames), hi = find(D.cadFootToTube_mm > 1); end
            case 'braces'
                D = tableOr(R, 'braces');
            case 'alternatives'
                D = altTable(getfield_or(R, 'alternatives', []));
            case 'notes / stuck'
                if isstruct(R)
                    s = cellstr(getfield_or(R, 'stuck', {})); n = cellstr(getfield_or(R, 'notes', {}));
                    D = table([cellfun(@(x) ['stuck: ' x], s(:), 'UniformOutput', false); n(:)], 'VariableNames', {'note'}); hi = 1:numel(s);
                end
            case 'settings / fatigue'
                D = settingsTable(R);
            case 'kerb loads'
                D = kerbTable(app.design.kerb);
        end
        if height(D) == 0 && width(D) == 0
            if isempty(R), D = noteTable('After Optimise members, or from a saved <NAME>_frame.mat.'); else, D = noteTable(sprintf('Nothing to list (%s) in this result.', vw)); end
        end
        t.Data = MRSolveLegacyApp.uiTable(D);
        if ~isempty(warnRows), addStyle(t, uistyle('BackgroundColor', [0.55 0.45 0.10]), 'row', warnRows(:)'); end
        if ~isempty(hi), addStyle(t, uistyle('BackgroundColor', [0.55 0.15 0.15]), 'row', hi(:)'); end
    end

    function onDsFatigueToggle(app)
        % SF lap follows the fatigue switch while it sits at its default (1.15 with the fatigue check, 1.5 standing in for it)
        v = app.ui.dsSFstress.Value;
        if app.ui.dsFatigue.Value && v == 1.5, app.ui.dsSFstress.Value = 1.15;
        elseif ~app.ui.dsFatigue.Value && v == 1.15, app.ui.dsSFstress.Value = 1.5; end
        app.ui.dsLife.Enable = app.ui.dsFatigue.Value;
    end

    function onDsKerbLoads(app)
        if isempty(app.design) || isempty(app.design.folder), return, end
        if exist('kerbStrikeLoads', 'file') ~= 2, app.dsMsg('members', 'structure/kerbStrikeLoads.m is not on the path.', 'pending'); return, end
        dc = app.designCar('members'); if isempty(dc), return, end
        K = app.dsRun(@(prog) app.runDsKerb(prog, dc), 'Kerb-strike design loads (structure/kerbStrikeLoads)');
        if isempty(K), return, end
        app.design.kerb = K; app.ui.dsMembersView.Value = 'kerb loads'; app.drawDsMembers();
        app.setStatus(sprintf('Kerb strike at %.1f m/s: vertical factor F %.2f / R %.2f - the next Optimise members run uses it.', K.V_mps, K.factor(1), K.factor(end)));
    end

    function K = runDsKerb(~, prog, dc)
        prog(0.05, 'Endurance-ensemble lap speeds, then the 36-state kerb strike (30-60 s)'); K = kerbStrikeLoads(dc); prog(1, 'Done');
    end

    function onDsOptimizeMembers(app)
        if isempty(app.design) || isempty(app.design.folder), return, end
        if exist('optimizeFrameMembers', 'file') ~= 2
            app.dsMsg('members', 'optimizeFrameMembers: pending - not on the path yet. The beam-FE view (frameTorsionFE) is shown meanwhile.', 'pending'); return
        end
        L = app.dsLayout('members'); if isempty(L), return, end
        dc = app.designCar('members'); if isempty(dc), return, end
        if ~isempty(app.design.kerb), dc = applyKerbFactors(dc, app.design.kerb); end     % the rare cases from the car's own transient
        o = struct('SFstress', app.ui.dsSFstress.Value, 'SFdesign', app.ui.dsSFdesign.Value, 'Kscale', 1);
        fo = struct('on', logical(app.ui.dsFatigue.Value), 'designLife_km', app.ui.dsLife.Value);
        R = app.dsRun(@(prog) app.runDsMembers(prog, L, dc, o, fo), 'Frame member optimizer (optimizeFrameMembers)');
        if isempty(R), return, end
        app.design.members = R; app.design.members2 = []; app.design.membersSrc = 'run here';
        app.dsMembersResultItems();
        try
            save(app.dsFile('_frame_app.mat'), 'R');                     % survives Reload; the pipeline's <NAME>_frame.mat is never overwritten
            app.design.membersSrc = [app.design.name '_frame_app.mat'];
        catch ME
            app.setStatus(['Frame result not saved: ' ME.message]);
        end
        app.ui.dsMembersMode.Value = 'sku'; app.drawDsMembers();
    end

    function R = runDsMembers(~, prog, L, dc, o, fo)
        % as tests/dev/dev_mr004_stage3.m: the CAD variable set exported from the design car, S and B -> frameMacroModel ->
        % the fatigue spectrum on the endurance ensemble -> optimizeFrameMembers with Kscale 1 (car K = the free-free FE K)
        prog(0.03, 'CAD variable set (exportFrameVariables)'); f = [tempname '.txt']; c = onCleanup(@() deleteIfFile(f)); %#ok<NASGU>
        exportFrameVariables(dc, L.S, L.B, f);
        prog(0.06, 'Frame model (frameMacroModel)'); FM = frameMacroModel(f);
        if fo.on
            prog(0.10, sprintf('Fatigue spectrum: QSS laps of the endurance ensemble, %g km life (frameFatigueSpectrum)', fo.designLife_km));
            o.fatigue = frameFatigueSpectrum(dc, FM, struct('designLife_km', fo.designLife_km));
        end
        prog(0.25, 'optimizeFrameMembers(FM, car, opts): minutes, no progress until it returns'); R = optimizeFrameMembers(FM, dc, o); prog(1, 'Done');
    end

    % --- Packaging
    function refreshDsPkg(app)
        live = startsWith(app.ui.dsPkgSrc.Value, 'live');
        L = app.dsLayout('pkg'); if isempty(L), return, end
        if live
            dc = app.designCar('pkg'); if isempty(dc), return, end
            mt = []; note = ''; st = 'ok';
            try
                mt = readtable(app.dsFile('_mass_table.csv'), 'TextType', 'char');
            catch ME
                note = sprintf(' Mass table not read (%s): the envelopes start from packagingEnvelopes'' default CoMs.', ME.message); st = 'error';
            end
            out = app.dsRun(@(prog) app.runDsPkg(prog, L.S, dc, mt), 'Packaging envelopes (chassis/packagingEnvelopes.m)');
            if isempty(out), app.dsMsg('pkg', 'packagingEnvelopes did not finish (see the status bar).', 'error'); return, end
            P = out.P;
            msg = sprintf('Live packagingEnvelopes(S, car, massTable) with %s: %d envelopes, %d without free space; free volume behind the firewall %.1f L.%s', ...
                app.design.carSrc, height(P), nnz(any(isnan(P.lo), 2)), out.info.freeBehindFW_L, note);
        else
            f = app.dsFile('_envelopes.csv'); st = 'ok';
            if ~isfile(f)
                app.ui.dsPkgTable.Data = []; app.axesNote(app.ui.dsPkgAx, 'no envelopes CSV yet');
                app.dsMsg('pkg', sprintf('%s does not exist yet (tests/dev/dev_mr003_envelopes.m writes it): use the live source.', f), 'pending'); return
            end
            try
                P = envelopesFromCsv(readtable(f, 'TextType', 'char'));
            catch ME
                app.dsMsg('pkg', sprintf('Cannot read %s: %s', f, ME.message), 'error'); return
            end
            msg = sprintf('%s_envelopes.csv (pipeline record): %d envelopes, %d without free space.', app.design.name, height(P), nnz(any(isnan(P.lo), 2)));
        end
        app.design.pkg = P; app.ui.dsPkgTable.Data = MRSolveLegacyApp.uiTable(P);
        app.dsMsg('pkg', msg, st);
        app.designViz('vizPackaging', app.ui.dsPkgAx, L.S, P);
    end

    function out = runDsPkg(~, prog, S, car, mt)
        prog(0.1, 'Voxel grid, obstacles, placement (~3 s)'); [P, info] = packagingEnvelopes(S, car, struct('massTable', mt)); prog(1, 'Done');
        out = struct('P', P, 'info', info);
    end

    % --- Unsprung
    function refreshDsUnsprung(app)
        dc = app.designCar('unsprung'); if isempty(dc), return, end
        m = dc.mass;
        rows = {'Unsprung mass per corner (car.mass.unsprungPerCorner_kg)', app.fmt(getfield_or(m, 'unsprungPerCorner_kg', NaN)), 'kg'
            'Wheel assembly spin inertia (car.mass.wheelInertia_kgm2)', app.fmt(getfield_or(m, 'wheelInertia_kgm2', NaN)), 'kg m^2'};
        app.ui.dsUnsTable.Data = rows; src = sprintf('Car: %s.', app.design.carSrc);
        if exist('unsprungModel', 'file') ~= 2
            app.design.U = [];
            app.dsMsg('unsprung', [src ' unsprungModel: pending (not on the path yet) - the car''s current values are shown.'], 'pending');
            app.axesNote(app.ui.dsUnsAx, 'unsprungModel: pending'); return
        end
        try
            U = unsprungModel(dc);
        catch ME
            app.dsMsg('unsprung', [src ' unsprungModel failed: ' ME.message], 'error'); return
        end
        app.design.U = U; app.ui.dsUnsTable.Data = [rows; structRows(U); cornerRows(U)];
        app.dsMsg('unsprung', [src ' Rows 1-2: the car as it stands; U.*: unsprungModel(car), built up from the parts (vizUnsprung: by component).']);
        app.designViz('vizUnsprung', app.ui.dsUnsAx, U);
    end

    function onDsApplyUnsprung(app)
        % the unsprung model of the ACTIVE car (its own hardpoints and brakes - the tab shows the design car's) written into
        % that car: applyUnsprungModel(car) when the suite has it (the pipeline's route, tests/dev/dev_mr004_stage3.m), else
        % the scalar car.mass fields the lap sims read (corner means: transientBuildModel.m uses one value for all corners)
        if exist('unsprungModel', 'file') ~= 2, app.dsMsg('unsprung', 'unsprungModel: not on the path.', 'pending'); return, end
        viaApply = exist('applyUnsprungModel', 'file') == 2;
        try
            if viaApply
                c2 = applyUnsprungModel(app.car); how = 'applyUnsprungModel(car)';
            else
                U = unsprungModel(app.car); c2 = app.car; how = 'unsprungModel(car), corner means';
                c2.mass.unsprungPerCorner_kg = mean([U.corner.mass_kg]); c2.mass.wheelInertia_kgm2 = mean([U.corner.wheelInertia_kgm2]);
                c2.mass.unsprungCgHeight_m = mean([U.corner.cgHeight_m]);
            end
        catch ME
            app.dsMsg('unsprung', ['Apply to car failed: ' ME.message], 'error'); return
        end
        app.car = app.rederiveTotals(c2); app.refreshParamTable(); app.markCarChanged();
        m = app.car.mass; w = '';
        if ~viaApply && logical(getfield_or(m, 'useComponents', false))
            w = ' The mass table is live: the transient model takes the unsprung MASSES from its corner rows (massProperties) - edit those rows to match.';
        end
        app.dsMsg('unsprung', sprintf('Applied to the active car (%s): unsprung %s kg per corner, wheel spin inertia %s kg m^2, unsprung CG %s m.%s', how, ...
            app.fmt(getfield_or(m, 'unsprungPerCorner_kg', NaN)), app.fmt(getfield_or(m, 'wheelInertia_kgm2', NaN)), ...
            app.fmt(getfield_or(m, 'unsprungCgHeight_m', NaN)), w), ternary(isempty(w), 'ok', 'pending'));
        app.setStatus('Unsprung model applied to the car (Vehicle > Save car to keep it).');
    end

    % --- CAD export
    function refreshDsCad(app)
        notes = {}; tbls = {'_tab_lengths.csv', app.ui.dsTabTable; '_mounting_points.csv', app.ui.dsMountTable};
        for k = 1:size(tbls, 1)
            f = app.dsFile(tbls{k, 1}); h = tbls{k, 2};
            try
                h.Data = readtable(f, 'TextType', 'char');
            catch ME
                h.Data = []; notes{end+1} = sprintf('Cannot read %s: %s', f, ME.message); %#ok<AGROW>
            end
        end
        app.styleDsTabs();
        if isempty(notes)
            app.dsMsg('cad', sprintf('%s_tab_lengths.csv and %s_mounting_points.csv (pipeline record). Export writes the SolidWorks variable file from the design car, S and B.', app.design.name, app.design.name));
        else
            app.dsMsg('cad', strjoin(notes, ' | '), 'error');
        end
    end

    function styleDsTabs(app)
        t = app.ui.dsTabTable; removeStyle(t);
        if istable(t.Data) && ismember('pass_8_25', t.Data.Properties.VariableNames)
            bad = find(~t.Data.pass_8_25); if ~isempty(bad), addStyle(t, uistyle('BackgroundColor', [0.55 0.15 0.15]), 'row', bad); end
        end
    end

    function onDsExport(app, file)
        % cad/exportFrameVariables: the one SolidWorks variable file of the iteration; file = a path skips the dialog
        if isempty(app.design) || isempty(app.design.folder), return, end
        if nargin < 2 || isempty(file)
            [f, pth] = uiputfile('*.txt', 'SolidWorks variable file', sprintf('%s_variables_%s.txt', app.design.name, char(datetime('now', 'Format', 'yyyy-MM-dd'))));
            if isequal(f, 0), return, end
            file = fullfile(pth, f);
        end
        L = app.dsLayout('cad'); if isempty(L), return, end
        if ~isfield(L, 'B'), app.dsMsg('cad', sprintf('No base layout B in %s_layout.mat', app.design.name), 'error'); return, end
        dc = app.designCar('cad'); if isempty(dc), return, end
        try
            out = exportFrameVariables(dc, L.S, L.B, file);
        catch ME
            app.dsMsg('cad', ['exportFrameVariables failed: ' ME.message], 'error'); if app.fig.Visible == "on", uialert(app.fig, ME.message, 'Export failed'); end; return
        end
        app.ui.dsTabTable.Data = out.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}); app.styleDsTabs();
        % the frame optimiser's tube schedule / mount braces (SKU*, BRACE*) and the packaging envelopes (ENV_*), appended as
        % tests/dev/dev_mr004_stage3.m does - exportFrameVariables writes the geometry and the frame switches only
        R = app.design.members; rSrc = app.design.membersSrc; extra = {}; st = 'ok';
        if isempty(R) && isfile(app.dsFile('_frame.mat'))
            try, Fr = load(app.dsFile('_frame.mat'), 'R'); R = Fr.R; rSrc = [app.design.name '_frame.mat']; catch, R = []; end
        end
        try
            if isstruct(R) && isfield(R, 'members') && istable(R.members)
                nS = appendFrameSkuVariables(file, R); extra{end + 1} = sprintf('%d tube sizes + %d mount braces from %s', nS, height(tableOr(R, 'braces')), rSrc);
            end
            if istable(app.design.pkg)
                nE = appendEnvelopeVariables(file, app.design.pkg); if nE > 0, extra{end + 1} = sprintf('%d packaging envelopes (Packaging tab)', nE); end
            end
        catch ME
            extra{end + 1} = ['appending the frame / envelope variables failed: ' ME.message]; st = 'error';
        end
        if isempty(extra), ex = ' No frame result / packaging envelopes to append (open Frame members / Packaging first).'; else, ex = [' Appended: ' strjoin(extra, '; ') '.']; end
        app.dsMsg('cad', sprintf('Wrote %s: %d variables from %s, S and B.%s Tab lengths: this export; mounting points: the pipeline CSV.', out.file, out.n, app.design.carSrc, ex), st);
        app.setStatus(['SolidWorks variable file written: ' out.file]);
    end

    %% -------------------------------------------------------------- Rules
    function buildRulesPage(app)
        p = app.pages.rules;
        g = uigridlayout(p, [2 1]); g.RowHeight = {40, '1x'};
        tb = uigridlayout(g, [1 5]); tb.ColumnWidth = {120, 120, 130, 130, '1x'}; tb.Padding = [0 0 0 0];
        uibutton(tb, 'Text', 'Check rules', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~, ~) app.onCheckRules());
        uibutton(tb, 'Text', 'Export CSV', 'ButtonPushedFcn', @(~, ~) app.exportRules());
        uibutton(tb, 'Text', 'Export summary', 'ButtonPushedFcn', @(~, ~) app.exportSummary());
        uibutton(tb, 'Text', 'Print to console', 'ButtonPushedFcn', @(~, ~) printRules(app.rulesReport));
        app.ui.rulesInfo = uilabel(tb, 'Text', 'Formula SAE Rules 2027 V1.0 - only the rules the models can evaluate; CHECK rows are design screens, not rules.');
        app.ui.rulesTable = uitable(g, 'ColumnName', {'Status', 'Rule', 'Check', 'Value', 'Limit', 'Note', 'Kind'}, 'RowName', {}, 'ColumnWidth', {60, 130, 'auto', 80, 80, 220, 50});
    end
    function onCheckRules(app)
        out = app.runWithProgress(@(prog) app.runRules(prog), 'Checking rules');
        if isempty(out), return, end
        app.rulesReport = out;
        T = out.table; app.ui.rulesTable.Data = T;
        removeStyle(app.ui.rulesTable);
        if any(T.status == "FAIL"), addStyle(app.ui.rulesTable, uistyle('BackgroundColor', [0.55 0.15 0.15]), 'row', find(T.status == "FAIL")); end
        if any(T.status == "CHECK"), addStyle(app.ui.rulesTable, uistyle('BackgroundColor', [0.55 0.45 0.10]), 'row', find(T.status == "CHECK")); end
        if out.allPass, s = 'ALL GATED RULES PASS'; else, s = sprintf('%d GATED RULE(S) FAIL', out.nFailed); end
        app.ui.rulesInfo.Text = sprintf('%s (%d gated). CHECK rows are design screens.', s, out.nChecked);
        app.setStatus(['Rules: ' s]);
    end
    function rep = runRules(app, prog)
        prog(0.1, 'Kinematics'); app.ensureDerived('standard');
        prog(0.5, 'Vehicle, brakes, chassis');
        o = struct(); if ~isempty(app.results) && isfield(app.results, 'accel'), o.results = app.results; end
        rep = checkRules(app.car, o); prog(1, 'Done');
    end
    function exportRules(app)
        if isempty(app.rulesReport), return, end
        [f, pth] = uiputfile('*.csv', 'Export rules', 'rules_check.csv'); if isequal(f, 0), return, end
        writetable(app.rulesReport.table, fullfile(pth, f)); app.setStatus(['Wrote ' fullfile(pth, f)]);
    end
    function exportSummary(app)
        [f, pth] = uiputfile('*.txt', 'Export summary', 'car_summary.txt'); if isequal(f, 0), return, end
        fid = fopen(fullfile(pth, f), 'w'); c = onCleanup(@() fclose(fid));
        fprintf(fid, 'MRSolve legacy-app summary  %s\n\n', char(datetime('now')));
        R = carRegistry();
        for k = 1:height(R), fprintf(fid, '%-40s %12s %-8s [%s]\n', R.label(k), app.fmt(getNested(app.car, char(R.path(k)), NaN)), R.units(k), R.tag(k)); end
        if isfield(app.car, 'derived')
            fprintf(fid, '\nDerived:\n'); D = app.ui.derivedTable.Data;
            for k = 1:size(D, 1), fprintf(fid, '%-40s %10s %10s %s\n', D{k, :}); end
        end
        if ~isempty(app.results) && isfield(app.results, 'summary'), fprintf(fid, '\nEvents:\n'); fprintf(fid, '%s\n', formattedDisplayText(app.results.summary)); end
        if ~isempty(app.rulesReport), fprintf(fid, '\nRules:\n'); fprintf(fid, '%s\n', formattedDisplayText(app.rulesReport.table)); end
        app.setStatus(['Wrote ' fullfile(pth, f)]);
    end

    function exportPage(app, which)
        pth = uigetdir(pwd, 'Folder for PNG exports'); if isequal(pth, 0), return, end
        switch which
            case 'suspension'
                exportgraphics(app.ui.cornerAx, fullfile(pth, 'corner.png'), 'Resolution', 150);
                if ~isempty(app.ui.kinPanel.Children), exportgraphics(app.ui.kinPanel, fullfile(pth, 'kinematics_dashboard.png'), 'Resolution', 150); end
                exportgraphics(app.ui.pkgAxF, fullfile(pth, 'clearance_front.png'), 'Resolution', 150);
                exportgraphics(app.ui.pkgAxR, fullfile(pth, 'clearance_rear.png'), 'Resolution', 150);
        end
        app.setStatus(['PNGs written to ' pth]);
    end

    function onExportCad(app)
        [f, pth] = uiputfile('*.xlsx', 'Export hardpoints for CAD', sprintf('hardpoints_%s.xlsx', char(datetime('now', 'Format', 'yyyy-MM-dd'))));
        if isequal(f, 0), return, end
        try
            out = hardpointsToXlsx(app.car, fullfile(pth, f));
            app.setStatus(sprintf('CAD hardpoints written: %s (%d points, %d global variables)', out.file, height(out.coordinates), height(out.variables)));
        catch ME
            uialert(app.fig, ME.message, 'Export failed');
        end
    end

    function onImportCad(app)
        [f, pth] = uigetfile('*.xlsx', 'Import hardpoints from CAD'); if isequal(f, 0), return, end
        try
            [c2, info] = hardpointsFromXlsx(fullfile(pth, f), app.car);
        catch ME
            uialert(app.fig, ME.message, 'Import failed'); return
        end
        msg = sprintf('%d points read', numel(info.matched));
        if ~isempty(info.kept), msg = sprintf('%s; %d kept from the current car (not in the sheet)', msg, numel(info.kept)); end
        if ~isempty(info.ignored), msg = sprintf('%s; %d sheet rows ignored (%s)', msg, numel(info.ignored), strjoin(info.ignored, ', ')); end
        app.car = c2; app.refreshParamTable(); app.markCarChanged(); app.refreshDerivedTable();
        app.setStatus(['CAD import: ' msg '. Solve the kinematics to see the new geometry.']);
    end

    %% ------------------------------------------------------------ helpers
    function t = groupTable(app, parent, group)
        R = carRegistry(); R = R(R.group == group, :);
        vals = arrayfun(@(k) app.fmt(getNested(app.car, char(R.path(k)), NaN)), 1:height(R), 'UniformOutput', false)';
        T = table(R.label, vals, R.units, R.tag, R.tip, 'VariableNames', {'Parameter', 'Value', 'Units', 'Source', 'Notes'});
        t = uitable(parent, 'Data', T, 'ColumnEditable', [false true false false false], 'ColumnWidth', {220, 80, 60, 95, 'auto'}, 'RowName', {});
        t.UserData = R.path;
        t.CellEditCallback = @(s, e) app.onGroupEdit(s, e);
    end
    function onGroupEdit(app, src, ev)
        k = ev.Indices(1); path = char(src.UserData(k));
        new = ev.NewData; if ischar(new) || isstring(new), new = str2double(new); end
        if isnan(new), src.Data.Value{k} = ev.PreviousData; return, end
        app.car = setNested(app.car, path, new); app.car = app.rederiveTotals(app.car);
        app.refreshParamTable(); app.markCarChanged();
        app.setStatus(sprintf('%s = %s', path, app.fmt(new)));
        switch src
            case app.ui.tireTable, app.refreshTires();
            case app.ui.aeroTable, app.refreshAero();
            otherwise, app.refreshPowertrain();
        end
    end
end

methods (Static)
    function k = key(name)
        k = lower(regexprep(name, '\s+', ''));
        k = regexprep(k, '^lapsim$', 'lapSim');
    end
    function s = fmt(v)
        if iscell(v), if isempty(v), s = '-'; else, s = MRSolveLegacyApp.fmt(v{1}); end, return, end
        if isempty(v), s = '-';
        elseif ischar(v) || isstring(v), s = char(v);
        elseif islogical(v), s = char(string(v));
        elseif numel(v) > 1, s = mat2str(v, 4);
        elseif isnan(v), s = '-';
        elseif abs(v) >= 1000, s = sprintf('%.0f', v);
        elseif abs(v) >= 10, s = sprintf('%.2f', v);
        else, s = sprintf('%.4g', v);
        end
    end
    function s = passStr(ok)
        if ok, s = 'PASS'; else, s = 'FAIL'; end
    end
    function [keys, titles] = dsTabList()
        % the Design page's sub-tabs: state keys (app.design.drawn / status) and tab titles
        keys = {'points', 'rules', 'weld', 'members', 'pkg', 'unsprung', 'cad'};
        titles = {'Points', 'Frame rules', 'Weldability', 'Frame members', 'Packaging', 'Unsprung', 'CAD export'};
    end
    function T = uiTable(T)
        % a table a uitable can show: each multi-column numeric variable becomes one text column '[x y z]'
        for v = T.Properties.VariableNames
            x = T.(v{1});
            if (isnumeric(x) || islogical(x)) && size(x, 2) > 1
                s = cell(size(x, 1), 1); for r = 1:size(x, 1), s{r} = mat2str(x(r, :), 4); end
                T.(v{1}) = s;
            end
        end
    end
end
end

function v = lk(d, axle, field)
% a linkage metric of car.derived (NaN when the derived state predates it)
L = getfield_or(d, ['linkage' axle], struct());
v = getfield_or(L, field, NaN);
end

function v = lk2(d, axle, field)
% a two-element linkage metric shown as "upper / lower"
L = getfield_or(d, ['linkage' axle], struct());
x = getfield_or(L, field, [NaN NaN]);
v = sprintf('%.1f / %.1f', x(1), x(2));
end

function r = suiteRootDir()
% the suite root (app/ is one level below it)
r = fileparts(fileparts(mfilename('fullpath')));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end

function P = envelopesFromCsv(C)
% chassis/packagingEnvelopes' table P from <NAME>_envelopes.csv (writetable split each 1 x 3 column into _1 .. _3); a
% column the CSV does not carry comes back NaN / empty (MR004's CSV has no massTableCoM: tests/dev/dev_mr004_stage3.m)
v = C.Properties.VariableNames; n = height(C);
g = @(nm) csvTriple(C, v, nm, n);
tx = @(nm) csvText(C, v, nm, n);
sh = nan(n, 1); if ismember('shift_mm', v), sh = C.shift_mm; end
P = table(C.name, g('size_mm'), g('centre'), g('lo'), g('hi'), g('massTableCoM'), sh, tx('region'), tx('basis'), ...
    'VariableNames', {'name', 'size_mm', 'centre', 'lo', 'hi', 'comMassTable', 'shift_mm', 'region', 'note'});
end

function x = csvTriple(C, v, nm, n)
% the 1 x 3 column nm of an envelope CSV (nm_1 .. nm_3), NaN when absent
c3 = strcat(nm, {'_1', '_2', '_3'});
if all(ismember(c3, v)), x = C{:, c3}; else, x = nan(n, 3); end
end

function x = csvText(C, v, nm, n)
% the text column nm of an envelope CSV, '' when absent
if ismember(nm, v), x = C.(nm); else, x = repmat({''}, n, 1); end
end

function [road, bad] = parseKerbs(s)
% the Lap Sim kerb list "X Y R H; X Y R H" (m, ground positions) -> transientBuildModel's car.transient.road (n, X, Y, R,
% H; up to 8 cosine bumps); '' = a flat road
road = struct('n', 0, 'X', zeros(1, 0), 'Y', zeros(1, 0), 'R', zeros(1, 0), 'H', zeros(1, 0)); bad = false;
v = sscanf(strrep(char(s), ';', ' '), '%f');
if isempty(v), bad = ~isempty(strtrim(char(s))); return, end
if mod(numel(v), 4) ~= 0 || numel(v) > 32 || any(~isfinite(v)), bad = true; return, end
K = reshape(v, 4, []).';
if any(K(:, 3) <= 0), bad = true; return, end
road = struct('n', size(K, 1), 'X', K(:, 1).', 'Y', K(:, 2).', 'R', K(:, 3).', 'H', K(:, 4).');
end

function s = actG(g)
% an evaluateActuationR constraint value for the optimizer table (g <= 0 passes); -1 exactly = not checked (no input)
if isempty(g) || ~isfinite(g(1)), s = '-'; elseif g(1) == -1, s = 'not checked'; else, s = sprintf('%.1f', g(1)); end
end

function T = tableOr(S, f)
% S.(f) when it is a table, else an empty table
T = table(); if isstruct(S) && isfield(S, f) && istable(S.(f)), T = S.(f); end
end

function n = nnzCol(T, f)
% how many rows of T have column f true (0 when the column is missing)
n = 0; if istable(T) && ismember(f, T.Properties.VariableNames), n = nnz(logical(T.(f))); end
end

function T = noteTable(msg)
T = table({msg}, 'VariableNames', {'note'});
end

function T = footCheckOf(R)
% frameMacroModel's FM.footCheck of an optimiser result (loadPoint, cadFootToTube_mm, cadFootToProjection_mm)
T = table();
if isstruct(R) && isfield(R, 'FM') && isstruct(R.FM) && isfield(R.FM, 'footCheck') && istable(R.FM.footCheck), T = R.FM.footCheck; end
end

function T = altTable(A)
% R.alternatives (one struct per tube family: points, mass_kg, K (frame FE), skus, stuck) as table rows
T = table();
if ~isstruct(A), return, end
for f = fieldnames(A)'
    a = A.(f{1}); s = cellstr(getfield_or(a, 'skus', {}));
    T = [T; table(f(1), getfield_or(a, 'points', NaN), getfield_or(a, 'mass_kg', NaN), getfield_or(a, 'K', NaN), getfield_or(a, 'stuck', NaN), ...
        numel(s), {strjoin(s(:)', ', ')}, 'VariableNames', {'family', 'points', 'mass_kg', 'K_FE_NmPerDeg', 'stuck', 'nSkus', 'skus'})]; %#ok<AGROW>
end
end

function HS = hotspotTable(R, n)
% the n (15) most-utilised beam elements of an optimiser result - the table tests/dev/dev_mr004_stage3.m writes as
% <NAME>_FEA_hotspots.csv (member, nodeA_mm, nodeB_mm, staticRatio, bucklingRatio, fatigueRatio, governs, staticCase);
% R.elementRatios is on the full beam model R.FM (every brace candidate included; unused ones carry 0)
if nargin < 2, n = 15; end
HS = table();
if ~isstruct(R) || ~isfield(R, 'elementRatios') || ~istable(R.elementRatios) || ~isfield(R, 'FM') || ~isstruct(R.FM) || ~isfield(R.FM, 'E'), return, end
ER = R.elementRatios; Xn = R.FM.X; En = R.FM.E;
if height(ER) ~= size(En, 1) || ~all(ismember({'static', 'buckling', 'fatigue', 'staticCase'}, ER.Properties.VariableNames)), return, end
rm = max([ER.static, ER.buckling, ER.fatigue], [], 2); [~, o] = sort(rm, 'descend'); o = o(1:min(n, numel(o)));
elName = R.FM.members.name(R.FM.elMember);
kind = repmat({'static'}, numel(o), 1);
kind(ER.buckling(o) >= max(ER.static(o), ER.fatigue(o))) = {'buckling'};
kind(ER.fatigue(o) >= max(ER.static(o), ER.buckling(o))) = {'fatigue'};
HS = table(elName(o), round(Xn(En(o, 1), :)), round(Xn(En(o, 2), :)), round(ER.static(o), 2), round(ER.buckling(o), 2), round(ER.fatigue(o), 2), ...
    kind, ER.staticCase(o), 'VariableNames', {'member', 'nodeA_mm', 'nodeB_mm', 'staticRatio', 'bucklingRatio', 'fatigueRatio', 'governs', 'staticCase'});
end

function T = settingsTable(R)
% R's stiffness / points scalars, R.settings and R.fatigue as {quantity, value} rows
if ~isstruct(R), T = noteTable('After Optimise members, or from a saved <NAME>_frame.mat.'); return, end
rows = cell(0, 2);
for f = {'family', 'mass_kg', 'K_NmPerDeg', 'Kcar_NmPerDeg', 'Kscale', 'pointsDelta'}
    if isfield(R, f{1}), rows(end + 1, :) = {['R.' f{1}], MRSolveLegacyApp.fmt(R.(f{1}))}; end %#ok<AGROW>
end
for s = {'settings', 'fatigue'}
    if ~isfield(R, s{1}) || ~isstruct(R.(s{1})), continue, end
    S = R.(s{1});
    for f = fieldnames(S)'
        x = S.(f{1});
        if (isnumeric(x) || islogical(x)) && numel(x) <= 6 || ischar(x) || (isstring(x) && isscalar(x))
            rows(end + 1, :) = {sprintf('R.%s.%s', s{1}, f{1}), MRSolveLegacyApp.fmt(x)}; %#ok<AGROW>
        end
    end
end
if ~isfield(R, 'fatigue') || ~isstruct(R.fatigue), rows(end + 1, :) = {'R.fatigue', 'none: no lap-spectrum fatigue check in this result'}; end
T = cell2table(rows, 'VariableNames', {'quantity', 'value'});
end

function T = kerbTable(K)
% structure/kerbStrikeLoads output as {quantity, value, units} rows
if ~isstruct(K) || ~isfield(K, 'factor')
    T = noteTable('Press Kerb loads (structure/kerbStrikeLoads: the 36-state transient over a kerb, 30-60 s).'); return
end
f = @(nm, d) getfield_or(K, nm, d); fm = @(x) MRSolveLegacyApp.fmt(x);
cap = f('curbLateralCap_g', [NaN NaN]); lc = min([2.0, cap(isfinite(cap))]);
rows = {'Strike speed (95th-percentile endurance speed)', fm(f('V_mps', NaN)), 'm/s'
    'Kerb height / cosine length', sprintf('%.0f mm / %.2f m', 1000 * f('height_m', NaN), f('length_m', NaN)), ''
    'Tyre-equivalent vertical factor front / rear', sprintf('%.2f / %.2f', K.factor(1), K.factor(end)), 'g (placeholder 3.0)'
    'factorMax -> loadFactors.bumpG and curbVerticalG', fm(f('factorMax', max(K.factor))), 'g'
    'Link-limited curb lateral cap front / rear', sprintf('%.2f / %.2f', cap(1), cap(end)), 'g'
    'loadFactors.curbLateralG used (min of 2.0 and the caps)', fm(lc), 'g (placeholder 2.0)'
    'Peak FzLink FL FR RL RR', mat2str(round(f('peakFzLink_N', nan(1, 4)))), 'N'
    'Min tyre Fz FL FR RL RR', mat2str(round(f('minTyreFz_N', nan(1, 4)))), 'N (< 0: a wheel off the ground)'};
if isfield(K, 'curbLateralNote'), rows(end + 1, :) = {'Curb lateral cap failed', K.curbLateralNote, ''}; end
T = cell2table(rows, 'VariableNames', {'quantity', 'value', 'units'});
end

function s = kerbNote(K)
% one sentence on the kerb-strike loads in hand ('' without)
s = '';
if isstruct(K) && isfield(K, 'factor')
    cap = getfield_or(K, 'curbLateralCap_g', [NaN NaN]);
    s = sprintf(' Kerb strike %.1f m/s: vertical factor F %.2f / R %.2f, curb lateral cap %s g - used by the next Optimise run.', ...
        getfield_or(K, 'V_mps', NaN), K.factor(1), K.factor(end), mat2str(cap, 3));
end
end

function car = applyKerbFactors(car, K)
% the rare design cases from the car's own transient (structure/kerbStrikeLoads.m), as tests/dev/dev_mr004_stage3.m
% withKerbFactors: bumpG = curbVerticalG = factorMax, curbLateralG = min(2.0, the link-limited caps)
d0 = structureDefaults();
st = getfield_or(car, 'structure', d0);
if ~isfield(st, 'loadFactors'), st.loadFactors = d0.loadFactors; end
cap = getfield_or(K, 'curbLateralCap_g', [NaN NaN]); lc = min([2.0, cap(isfinite(cap))]);
st.loadFactors.bumpG = K.factorMax; st.loadFactors.curbVerticalG = K.factorMax; st.loadFactors.curbLateralG = lc;
car.structure = st;
end

function nSku = appendFrameSkuVariables(vf, R)
% the optimiser's tube schedule and mount braces for the MR004 macro, appended to a variable file exactly as
% tests/dev/dev_mr004_stage3.m appendCadVariables: SKU<n>_OD / _WALL (n = 1..N_SKU, light -> heavy), SKU_<MEMBER> = n
% (member = the frame-model pair name in upper case, non-alphanumerics -> _; 0 = removed), SKU_CLASS_<A|B|C|NS> (the
% class's most used size), BRACE<k>_AX..BZ (left side, mirrored by the macro) with BRACE<k>_SKU, N_BRACE
Mt = R.members(~logical(R.members.removed) & ~strcmp(R.members.sku, 'engine'), :);
[u, ~, iu] = unique(Mt.sku, 'stable'); odu = accumarray(iu, Mt.od_mm, [], @max); wu = accumarray(iu, Mt.wall_mm, [], @max);
[~, o] = sort(odu .^ 2 - (odu - 2 * wu) .^ 2); rnk = zeros(numel(u), 1); rnk(o) = 1:numel(u);
fid = fopen(vf, 'a'); if fid < 0, error('FSAE:export', 'Cannot append to %s', vf); end
c = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '"N_SKU" = %d\n', numel(u));
for k = 1:numel(u), fprintf(fid, '"SKU%d_OD" = %.4f\n"SKU%d_WALL" = %.4f\n', rnk(k), odu(k), rnk(k), wu(k)); end
key = @(s) upper(regexprep(regexprep(s, '_[LR]$', ''), '\W+', '_'));
done = {};
for k = 1:height(Mt)
    kk = key(Mt.member{k}); if any(strcmp(done, kk)), continue, end
    done{end + 1} = kk; fprintf(fid, '"SKU_%s" = %d\n', kk, rnk(iu(k))); %#ok<AGROW>
end
Rm = R.members(logical(R.members.removed) & ~logical(R.members.brace), :);
for k = 1:height(Rm), kk = key(Rm.member{k}); if ~any(strcmp(done, kk)), done{end + 1} = kk; fprintf(fid, '"SKU_%s" = 0\n', kk); end, end %#ok<AGROW>
for cl = {'A', 'B', 'C', 'NS'}
    m = strcmp(Mt.ruleClass, cl{1}); if ~any(m), continue, end
    [uu, ~, ic] = unique(Mt.sku(m)); [~, im] = max(accumarray(ic, 1));
    fprintf(fid, '"SKU_CLASS_%s" = %d\n', cl{1}, rnk(find(strcmp(u, uu{im}), 1)));
end
B = tableOr(R, 'braces'); nb = 0;
for k = 1:height(B)
    nb = nb + 1; a = B.from(k, :); b = B.to(k, :); s = Mt.sku(strcmp(regexprep(Mt.member, '_[LR]$', ''), B.pair{k}));
    si = 0; if ~isempty(s), si = rnk(find(strcmp(u, s{1}), 1)); end
    fprintf(fid, '"BRACE%d_AX" = %.4f\n"BRACE%d_AY" = %.4f\n"BRACE%d_AZ" = %.4f\n"BRACE%d_BX" = %.4f\n"BRACE%d_BY" = %.4f\n"BRACE%d_BZ" = %.4f\n"BRACE%d_SKU" = %d\n', ...
        nb, a(1), nb, a(2), nb, a(3), nb, b(1), nb, b(2), nb, b(3), nb, si);
end
fprintf(fid, '"N_BRACE" = %d\n', nb);
nSku = numel(u);
end

function n = appendEnvelopeVariables(vf, P)
% packaging envelopes (lo / hi boxes) as ENV_<NAME>_<X|Y|Z><0|1>, as tests/dev/dev_mr004_stage3.m; rows without free
% space are skipped; returns how many were written
n = 0;
if ~istable(P) || ~all(ismember({'name', 'lo', 'hi'}, P.Properties.VariableNames)) || size(P.lo, 2) ~= 3 || size(P.hi, 2) ~= 3, return, end
fid = fopen(vf, 'a'); if fid < 0, error('FSAE:export', 'Cannot append to %s', vf); end
c = onCleanup(@() fclose(fid)); %#ok<NASGU>
axn = 'XYZ'; nm0 = cellstr(P.name);
for i = 1:height(P)
    if any(~isfinite(P.lo(i, :))) || any(~isfinite(P.hi(i, :))), continue, end
    nm = upper(regexprep(nm0{i}, '\W+', '_'));
    for a = 1:3, fprintf(fid, '"ENV_%s_%s0" = %.4f\n"ENV_%s_%s1" = %.4f\n', nm, axn(a), P.lo(i, a), nm, axn(a), P.hi(i, a)); end
    n = n + 1;
end
end

function rows = structRows(U)
% the scalar / short-vector / text fields of a result struct as {name, value, units} rows (units from the _suffix)
rows = cell(0, 3);
if ~isstruct(U) || isempty(U), return, end
for f = fieldnames(U)'
    x = U(1).(f{1});
    if (isnumeric(x) || islogical(x)) && ~isempty(x) && numel(x) <= 6, s = MRSolveLegacyApp.fmt(x);
    elseif ischar(x) || (isstring(x) && isscalar(x)), s = char(x);
    else, continue
    end
    u = regexp(f{1}, '_(\w+)$', 'tokens', 'once'); if isempty(u), u = {''}; end
    rows(end+1, :) = {['U.' f{1}], s, u{1}}; %#ok<AGROW>
end
end

function rows = cornerRows(U)
% one {name, value, units} row per corner of an unsprungModel result: mass / spin inertia / CG height
rows = cell(0, 3);
if ~isstruct(U) || ~isfield(U, 'corner'), return, end
nm = {'FL', 'FR', 'RL', 'RR'};
for k = 1:numel(U.corner)
    c = U.corner(k); n = getfield_or(c, 'name', nm{min(k, 4)}); if isempty(n), n = nm{min(k, 4)}; end
    rows(end+1, :) = {sprintf('U.corner %s: mass / spin inertia / CG height', n), sprintf('%.2f / %.3f / %.3f', ...
        getfield_or(c, 'mass_kg', NaN), getfield_or(c, 'wheelInertia_kgm2', NaN), getfield_or(c, 'cgHeight_m', NaN)), 'kg / kg m^2 / m'}; %#ok<AGROW>
end
end

function deleteIfFile(f)
if isfile(f), delete(f); end
end
