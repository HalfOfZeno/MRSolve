function out = animateEvent(car, event, opts)
%ANIMATEEVENT Play the posed CAD car through a dynamic event (24 Oct 2026):
% the transient 7-DOF model drives the manoeuvre, viz/cad/cadViewer.m draws
% the car with the grip-insight overlays at every logged step, and a side
% panel shows the live G-G point, the friction-circle use of each tyre and
% the balance - so the team can SEE which tyre limits the car and why.
%
%   out = animateEvent(car, event)
%   out = animateEvent(car, event, opts)
%     event        'stepSteer' | 'slalom' | 'trailBrake' | 'skidpad' | 'lap'
%                  (or a maneuverSim / transientLapSim result struct, or a
%                  maneuver* output with .res - replayed as is)
%     opts.V_mps       entry speed (stepSteer / slalom: 15 / 13 m/s)
%     opts.ay_g        step-steer target lateral g (0.8)
%     opts.spacing_m   slalom cone spacing (9.14, D.11.1.1.e)
%     opts.R_m         trail-brake corner radius (12); skidpad: the D.10 circle
%                      (15.25 m inner + 1.5 m lane -> 8.6 m centre radius)
%     opts.track       'lap': a build_track track (default generateRuleTrack
%                      ('autocross', struct('seed', opts.seed)))
%     opts.show        cadViewer overlays (default {'forces','gripUse','loadHeat','slip','camber'})
%     opts.camera      'chase' (default) | 'fixed' | 'top'
%     opts.fps         playback frames per second (30); opts.speed  playback
%                      factor (1 = real time); opts.maxFrames caps the frames
%     opts.file        write 'name.mp4' (VideoWriter MPEG-4) or 'name.gif'
%     opts.headless    true: invisible figure (default true when opts.file is
%                      given or no desktop)
%     opts.stride      log samples per frame (default from fps / speed)
%   out.frames   frames played;  out.file;  out.res (the time history)
%   out.insight  plain-language lines: first tyre to reach its limit and when,
%                peak grip use per wheel, inside-rear unloading, the balance
%   out.limits   table: wheel, peakUtil, tAtPeak_s, minFzRatio, firstAtLimit_s
%
% READING IT. Each wheel's bar is |F| / (mu Fz) - the friction-circle use.
% The car is at the limit the moment the first bar reaches the red ring; the
% overlays show what got it there: lateral load transfer unloading the inside
% tyres (loadHeat), the outer wheel losing camber as the body rolls (camber),
% the slip angle running past the tyre's peak (slip), and the longitudinal
% force stealing lateral capacity under trail braking (forces).
if nargin < 3 || isempty(opts), opts = struct(); end
if nargin < 2 || isempty(event), event = 'stepSteer'; end
if nargin < 1 || isempty(car), car = carDefault(); end
car = carDerive(car);
fps = getfield_or(opts, 'fps', 30); speed = getfield_or(opts, 'speed', 1);
file = getfield_or(opts, 'file', '');
headless = getfield_or(opts, 'headless', ~isempty(file) || ~usejava('desktop'));
maxFrames = getfield_or(opts, 'maxFrames', inf);
show = getfield_or(opts, 'show', {'forces', 'gripUse', 'loadHeat', 'slip', 'camber'});

% ---- 1. the time history -------------------------------------------------
if isstruct(event)
    if isfield(event, 'res'), L = event.res; elseif isfield(event, 'transient'), L = event.transient; else, L = event; end
    name = getfield_or(opts, 'title', 'replay');
else
    switch lower(event)
        case 'stepsteer'
            o = maneuverStepSteer(car, getfield_or(opts, 'V_mps', 15), getfield_or(opts, 'ay_g', 0.8), struct('log_dt', 0.01));
            L = o.res; name = sprintf('step steer %.1f deg at %.0f km/h', o.delta_deg, 3.6 * o.V);
        case 'slalom'
            o = maneuverSlalom(car, getfield_or(opts, 'V_mps', 13), getfield_or(opts, 'spacing_m', 9.14), struct('log_dt', 0.01));
            L = o.res; name = sprintf('slalom %.2f m at %.0f km/h', o.spacing_m, 3.6 * o.V);
        case 'trailbrake'
            o = maneuverTrailBrake(car, getfield_or(opts, 'R_m', 12), struct('log_dt', 0.01));
            L = o.res; name = sprintf('trail braking into a %.0f m corner', getfield_or(opts, 'R_m', 12));
        case 'skidpad'
            R = getfield_or(opts, 'R_m', 15.25 / 2 + 1.5 / 2);     % D.10.1: 15.25 m inner circle, 3 m lane -> centre radius 8.6 m
            L = skidpadHistory(car, R, opts); name = sprintf('skidpad, %.2f m radius', R);
        case 'lap'
            tr = getfield_or(opts, 'track', []);
            if isempty(tr), tr = generateRuleTrack('autocross', struct('seed', getfield_or(opts, 'seed', 7))); end
            res = transientLapSim(tr, car, struct('log_dt', 0.01));
            L = res.transient; name = sprintf('transient lap, %.0f m course, %.2f s', tr.length, res.lap_time);
        otherwise
            error('animateEvent:event', 'event must be stepSteer | slalom | trailBrake | skidpad | lap');
    end
end
n = numel(L.t);
dtLog = median(diff(L.t));
stride = getfield_or(opts, 'stride', max(1, round(speed / (fps * dtLog))));
idx = 1:stride:n;
if numel(idx) > maxFrames, idx = idx(round(linspace(1, numel(idx), maxFrames))); end

% ---- 2. the scene ---------------------------------------------------------
pal = vizPalette();
fig = figure('Color', pal.bg, 'Visible', ternary(headless, 'off', 'on'), 'Position', [60 60 1500 800], 'Name', ['animateEvent: ' name]);
axCar = axes('Parent', fig, 'Position', [0.02 0.05 0.62 0.9]);
H = cadViewer(axCar, car, struct('show', {show}, 'title', name));
axGG = axes('Parent', fig, 'Position', [0.70 0.56 0.27 0.38]); hold(axGG, 'on'); grid(axGG, 'on'); axis(axGG, 'equal');
styleAx(axGG, pal); xlabel(axGG, 'lateral g', 'Color', pal.axisLine); ylabel(axGG, 'longitudinal g', 'Color', pal.axisLine);
title(axGG, 'G-G (trail = last 1 s)', 'Color', pal.text, 'FontWeight', 'normal');
gMax = max(1.2, 1.1 * max(hypot(L.ax, L.ay)) / 9.81);
th = linspace(0, 2*pi, 90); plot(axGG, gMax * cos(th) / 1.1, gMax * sin(th) / 1.1, ':', 'Color', pal.gridLine);
xlim(axGG, [-gMax gMax]); ylim(axGG, [-gMax gMax]);
hTrail = plot(axGG, NaN, NaN, '-', 'Color', [0.6 0.6 0.7], 'LineWidth', 1);
hDot = plot(axGG, NaN, NaN, 'o', 'MarkerFaceColor', [0.95 0.75 0.2], 'MarkerEdgeColor', 'w', 'MarkerSize', 9);
axBar = axes('Parent', fig, 'Position', [0.70 0.30 0.27 0.19]); hold(axBar, 'on'); styleAx(axBar, pal);
hBars = bar(axBar, 1:4, zeros(1, 4), 0.6, 'FaceColor', 'flat', 'EdgeColor', 'none');
yline(axBar, 1, '--', 'Color', [0.95 0.3 0.3], 'Label', 'limit', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
set(axBar, 'XTick', 1:4, 'XTickLabel', {'FL', 'FR', 'RL', 'RR'}); ylim(axBar, [0 1.25]);
ylabel(axBar, '|F| / (\mu F_z)', 'Color', pal.axisLine); title(axBar, 'friction-circle use per tyre', 'Color', pal.text, 'FontWeight', 'normal');
axTxt = axes('Parent', fig, 'Position', [0.70 0.04 0.27 0.20], 'Visible', 'off');
hTxt = text(axTxt, 0, 1, '', 'Color', pal.text, 'VerticalAlignment', 'top', 'FontName', 'Consolas', 'FontSize', 10, 'Interpreter', 'none');

% ---- 3. the writer ----------------------------------------------------------
vw = []; gif = false;
if ~isempty(file)
    [~, ~, ext] = fileparts(file);
    if strcmpi(ext, '.gif'), gif = true;
    else, vw = VideoWriter(file, 'MPEG-4'); vw.FrameRate = fps; open(vw); end
end

% ---- 4. play ------------------------------------------------------------------
mu = getfield_or(car.tires, 'muyAssumed', 1.4);
FzStatic = L.Fz(:, 1);
camera = getfield_or(opts, 'camera', 'chase');
peakUtil = zeros(4, 1); tPeak = zeros(4, 1); firstLimit = nan(4, 1); minFzRatio = ones(4, 1);
labels = {'FL', 'FR', 'RL', 'RR'};
frames = 0;
for i = idx
    st = struct('roll_deg', L.phi_deg(i), 'pitch_deg', L.theta_deg(i), 'heave_mm', 1000 * L.z(i), ...
        'yaw_deg', rad2deg(L.psi(i)), 'x_mm', 1000 * L.X(i), 'y_mm', 1000 * L.Y(i), ...
        'travel_mm', L.travel_mm(:, i)', 'steer_deg', L.delta_deg(i), 'V_mps', L.V(i));
    ld = struct('Fx', L.Fx(:, i)', 'Fy', L.Fy(:, i)', 'Fz', L.Fz(:, i)', 'util', L.util(:, i)', ...
        'alpha_deg', L.alpha_deg(:, i)', 'camber_deg', L.camber_deg(:, i)', 'mu', mu, 'ax_g', L.ax(i) / 9.81, 'ay_g', L.ay(i) / 9.81);
    H.update(st, ld);
    u = L.util(:, i);
    for w = 1:4
        if u(w) > peakUtil(w), peakUtil(w) = u(w); tPeak(w) = L.t(i); end
        if isnan(firstLimit(w)) && u(w) >= 0.98, firstLimit(w) = L.t(i); end
        minFzRatio(w) = min(minFzRatio(w), L.Fz(w, i) / max(FzStatic(w), 1));
    end
    % side panels
    sel = L.t >= L.t(i) - 1 & L.t <= L.t(i);
    set(hTrail, 'XData', L.ay(sel) / 9.81, 'YData', L.ax(sel) / 9.81);
    set(hDot, 'XData', L.ay(i) / 9.81, 'YData', L.ax(i) / 9.81);
    set(hBars, 'YData', u');
    hBars.CData = cell2mat(arrayfun(@(x) useColour(x), u, 'UniformOutput', false));
    [~, wLim] = max(u);
    bal = ternary(L.utilFront(i) > L.utilRear(i), 'front axle nearer its limit (understeer)', 'rear axle nearer its limit (oversteer)');
    set(hTxt, 'String', sprintf(['t = %5.2f s   V = %5.1f km/h\nay = %+5.2f g   ax = %+5.2f g\nroll %+5.2f deg  pitch %+5.2f deg  sideslip %+5.2f deg\n' ...
        'steer %+5.1f deg (road wheel)\nmost loaded tyre: %s at %.0f %% of its limit\n%s'], ...
        L.t(i), 3.6 * L.V(i), L.ay(i) / 9.81, L.ax(i) / 9.81, L.phi_deg(i), L.theta_deg(i), L.beta_deg(i), L.delta_deg(i), labels{wLim}, 100 * u(wLim), bal));
    % camera
    cx = 1000 * L.X(i); cy = 1000 * L.Y(i); hd = L.psi(i);
    switch camera
        case 'chase'
            set(axCar, 'CameraTarget', [cx cy 300], 'CameraPosition', [cx - 4500 * cos(hd) + 2500 * sin(hd), cy - 4500 * sin(hd) - 2500 * cos(hd), 1900], 'CameraViewAngle', 28);
        case 'top'
            set(axCar, 'CameraTarget', [cx cy 0], 'CameraPosition', [cx cy 9000], 'CameraUpVector', [cos(hd) sin(hd) 0], 'CameraViewAngle', 25);
        otherwise
            set(axCar, 'CameraTarget', [cx cy 300], 'CameraViewAngle', 28);
    end
    drawnow limitrate;
    frames = frames + 1;
    if ~isempty(vw) || gif
        fr = getframe(fig);
        if gif
            [A, map] = rgb2ind(fr.cdata, 256);
            if frames == 1, imwrite(A, map, file, 'gif', 'LoopCount', inf, 'DelayTime', 1 / fps);
            else, imwrite(A, map, file, 'gif', 'WriteMode', 'append', 'DelayTime', 1 / fps); end
        else
            writeVideo(vw, fr);
        end
    end
end
if ~isempty(vw), close(vw); end

% ---- 5. insight --------------------------------------------------------------
out = struct('frames', frames, 'file', file, 'res', L, 'name', name, 'fig', fig);
out.limits = table(labels', peakUtil, tPeak, minFzRatio, firstLimit, 'VariableNames', {'wheel', 'peakUtil', 'tAtPeak_s', 'minFzRatio', 'firstAtLimit_s'});
lines = {};
[pk, wk] = max(peakUtil);
lines{end+1} = sprintf('%s: %d frames over %.2f s.', name, frames, L.t(end));
if any(isfinite(firstLimit))
    [tf, wf] = min(firstLimit);
    lines{end+1} = sprintf('First tyre at its friction limit: %s at t = %.2f s (%.0f %% use).', labels{wf}, tf, 100 * peakUtil(wf));
else
    lines{end+1} = sprintf('No tyre reached its friction limit; the closest was %s at %.0f %% (t = %.2f s).', labels{wk}, 100 * pk, tPeak(wk));
end
lines{end+1} = sprintf('Peak grip use FL/FR/RL/RR: %.0f / %.0f / %.0f / %.0f %%.', 100 * peakUtil);
[mr, wr] = min(minFzRatio);
lines{end+1} = sprintf('Most unloaded tyre: %s down to %.0f %% of its static load%s.', labels{wr}, 100 * mr, ternary(mr < 0.1, ' - effectively lifted (the load transfer has used up that tyre)', ''));
if isfield(L, 'utilFront')
    fr = mean(L.utilFront(L.utilFront > 0.5 | L.utilRear > 0.5)); rr = mean(L.utilRear(L.utilFront > 0.5 | L.utilRear > 0.5));
    if isfinite(fr) && isfinite(rr)
        lines{end+1} = sprintf('In the loaded part of the event the front axle averaged %.0f %% use and the rear %.0f %%: %s.', 100 * fr, 100 * rr, ...
            ternary(fr > rr, 'limit understeer - the front saturates first', 'limit oversteer - the rear saturates first'));
    end
end
camOut = max(L.camber_deg, [], 2);
lines{end+1} = sprintf('Camber to ground on the loaded outside wheels went as positive as %+.1f deg (SAE; the roll camber the geometry could not hold).', max(camOut));
out.insight = lines;
if headless && isempty(getfield_or(opts, 'keepFigure', [])), close(fig); out.fig = []; end
end

function L = skidpadHistory(car, R, opts)
% a steady circle on the transient model: the driver follows a constant-radius
% path at the QSS skidpad speed, two laps logged
veh = build_vehicle(car); ggv = build_ggv(veh, 0:0.5:30);
ay = interp1(ggv.V, ggv.ay_max, sqrt(R * 9.81 * 1.2), 'linear', 'extrap');
V = sqrt(R * ay) * getfield_or(opts, 'skidpadSpeedFrac', 0.97);
lead = 10; nPts = 400; sArc = 2 * 2 * pi * R;
s = [linspace(0, lead, 20), lead + linspace(0, sArc, nPts)]';
x = zeros(size(s)); y = x; hdg = x; kap = x;
x(1:20) = s(1:20);
ang = (s(21:end) - lead) / R;
x(21:end) = lead + R * sin(ang); y(21:end) = R * (1 - cos(ang)); hdg(21:end) = ang; kap(21:end) = 1 / R;
path = struct('x', x, 'y', y, 'heading', hdg, 'kappa', kap, 's', s);
man = struct('name', 'skidpad', 'V0', V, 'tEnd', (lead + sArc) / V + 1, 'path', path, 'speedFcn', @(t, sq) V);
L = maneuverSim(car, man, struct('veh', veh, 'log_dt', 0.01));
end

function styleAx(ax, pal)
ax.Color = pal.axesBg; ax.XColor = pal.axisLine; ax.YColor = pal.axisLine; ax.GridColor = pal.gridLine; ax.GridAlpha = 0.35;
end

function c = useColour(u)
u = min(max(u, 0), 1.2);
if u < 0.7, c = [0.30 0.80 0.45];
elseif u < 0.95, f = (u - 0.7) / 0.25; c = (1 - f) * [0.30 0.80 0.45] + f * [0.96 0.65 0.20];
else, f = min((u - 0.95) / 0.15, 1); c = (1 - f) * [0.96 0.65 0.20] + f * [0.95 0.25 0.25]; end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
