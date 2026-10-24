function out = optimalDrivingReport(car, track, opts)
%OPTIMALDRIVINGREPORT Centreline vs racing line (vs the transient driver on
% the line): where the time comes from, in numbers and one figure.
% "Optimal driving" in this suite has three parts (24 Oct 2026):
%   1. the SPEED PROFILE on a fixed path - lap_sim.m's apex-speed /
%      backward / forward integration IS the minimum-time solution for a
%      point mass on that path (grip-limited at the apexes, accel / brake
%      limited between them);
%   2. the PATH - lapsim/computeRacingLine.m chooses the line inside the
%      lane for this car's GGV (minimum curvature, then speed-weighted);
%   3. the DRIVER - the transient preview driver (car.driver: skill,
%      preview, steer rate, reaction lag) approximates 1 + 2 as a human
%      would, on the 7-DOF two-track model.
%
%   out = optimalDrivingReport(car, track)
%   out = optimalDrivingReport(car, track, opts)
%     car        : car struct ([] = carDefault)
%     track      : an Autocross / Endurance track (generateRuleTrack, tracks_fsae
%                  autocross_example / endurance_example, build_track + .width)
%     opts.veh, opts.ggv  reuse a built vehicle / envelope
%     opts.racingLine     struct of car.sim.racingLine overrides (method, maxIter, margin_m ...)
%     opts.transient      also run transientLapSim on the racing line (default false; slow)
%     opts.transientOpts  passed to transientLapSim (dt, useMex, ...)
%     opts.n_loops        lap_sim passes (default car.sim.n_loops)
%     opts.file           PNG path for the figure (default: not saved)
%     opts.title          figure title
%
%   out.centreline / out.racingLine : lap_sim results (fields s, V, t, dt ...)
%   out.trackCentreline, out.trackRacingLine (the line, with .racingLine info)
%   out.transient (when opts.transient): transientLapSim result on the line
%   out.lapTimeCentreline_s, lapTimeRacingLine_s, gain_s, gainPct,
%   out.lapTimeTransient_s, driverLoss_s (transient minus QSS on the line)
%   out.features : table per track feature (type, s0, s1, time on the
%                  centreline, time on the line, gain, max |offset|) when
%                  track.features exists; otherwise corners vs straights
%   out.byType   : the same aggregated per feature type (slalom, hairpin,
%                  turn, straight, chicane ...), sorted by gain
%   out.speed    : struct(s, Vcentre, Vline, [Vtransient]) on the centreline
%                  distance (node i of the line is node i of the centreline)
%   out.fig      : the figure handle (created invisible), out.file when saved
%   out.lines    : plain-language summary
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 3 || isempty(opts), opts = struct(); end
if nargin < 2 || isempty(track), error('optimalDrivingReport:track', 'Pass an Autocross / Endurance track struct (generateRuleTrack / tracks_fsae).'); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, car.sim.V_grid_mps); end
n_loops = getfield_or(opts, 'n_loops', getfield_or(car.sim, 'n_loops', 3));
rl = getfield_or(getfield_or(car, 'sim', struct()), 'racingLine', struct());
rlOv = getfield_or(opts, 'racingLine', struct());
fn = fieldnames(rlOv); for k = 1:numel(fn), rl.(fn{k}) = rlOv.(fn{k}); end
closed = isfield(track, 'closed') && ~isempty(track.closed) && track.closed;
if ~isfield(track, 'width') || isempty(track.width)
    if closed, track.width = 4.5; else, track.width = 3.5; end
end

% ---- 1. centreline, 2. racing line (QSS), 3. transient driver on the line
resC = lap_sim(track, veh, ggv, n_loops);
[trackRL, info] = computeRacingLine(track, veh, ggv, rl, struct('n_loops', n_loops));
resRL = lap_sim(trackRL, veh, ggv, n_loops);
out = struct();
out.trackCentreline = track; out.trackRacingLine = trackRL;
out.centreline = resC; out.racingLine = resRL; out.lineInfo = info;
out.lapTimeCentreline_s = resC.lap_time; out.lapTimeRacingLine_s = resRL.lap_time;
out.gain_s = resC.lap_time - resRL.lap_time; out.gainPct = 100 * out.gain_s / max(resC.lap_time, eps);
out.lapTimeTransient_s = NaN; out.driverLoss_s = NaN; out.transient = [];
if getfield_or(opts, 'transient', false)
    to = getfield_or(opts, 'transientOpts', struct());
    to.veh = veh; to.ggv = ggv; to.qss = resRL;
    out.transient = transientLapSim(trackRL, car, to);
    out.lapTimeTransient_s = out.transient.lap_time;
    out.driverLoss_s = out.transient.lap_time - resRL.lap_time;
end

% ---- where the gain comes from: per feature (node i of the line <-> node i of the centreline)
sC = track.s(:)'; N = numel(sC);
off = abs(info.offset_m(:)');
if isfield(track, 'features') && istable(track.features) && height(track.features) > 0
    F = track.features;
    keep = ~strcmp(string(F.type), "course");
    F = F(keep, :);
    nF = height(F);
    tC = zeros(nF, 1); tL = zeros(nF, 1); mo = zeros(nF, 1);
    for k = 1:nF
        idx = sC >= F.s0(k) - 1e-9 & sC < F.s1(k) - 1e-9;
        tC(k) = sum(resC.dt(idx)); tL(k) = sum(resRL.dt(idx));
        if any(idx), mo(k) = max(off(idx)); end
    end
    feat = table(string(F.type), F.s0, F.s1, tC, tL, tC - tL, mo, ...
        'VariableNames', {'type', 's0', 's1', 'timeCentreline_s', 'timeLine_s', 'gain_s', 'maxOffset_m'});
else
    % no feature table: corners (|R| < 60 m) vs straights, as contiguous runs
    isCorner = abs(track.kappa(:)') > 1/60;
    edges = [1, find(diff(isCorner) ~= 0) + 1, N + 1];
    nR = numel(edges) - 1;
    typ = strings(nR, 1); s0 = zeros(nR, 1); s1 = zeros(nR, 1); tC = zeros(nR, 1); tL = zeros(nR, 1); mo = zeros(nR, 1);
    for k = 1:nR
        idx = edges(k):edges(k+1)-1;
        if isCorner(idx(1)), typ(k) = "corner"; else, typ(k) = "straight"; end
        s0(k) = sC(idx(1)); s1(k) = sC(idx(end));
        tC(k) = sum(resC.dt(idx)); tL(k) = sum(resRL.dt(idx)); mo(k) = max(off(idx));
    end
    feat = table(typ, s0, s1, tC, tL, tC - tL, mo, ...
        'VariableNames', {'type', 's0', 's1', 'timeCentreline_s', 'timeLine_s', 'gain_s', 'maxOffset_m'});
end
out.features = feat;
types = unique(feat.type, 'stable');
nT = numel(types); cnt = zeros(nT, 1); gT = zeros(nT, 1); tCT = zeros(nT, 1); tLT = zeros(nT, 1);
for k = 1:nT
    m = feat.type == types(k);
    cnt(k) = nnz(m); gT(k) = sum(feat.gain_s(m)); tCT(k) = sum(feat.timeCentreline_s(m)); tLT(k) = sum(feat.timeLine_s(m));
end
byType = table(types, cnt, tCT, tLT, gT, 'VariableNames', {'type', 'count', 'timeCentreline_s', 'timeLine_s', 'gain_s'});
byType = sortrows(byType, 'gain_s', 'descend');
out.byType = byType;
out.speed = struct('s', sC, 'Vcentre', resC.V(:)', 'Vline', resRL.V(:)');
if ~isempty(out.transient), out.speed.Vtransient = out.transient.V(:)'; end

% ---- the figure (invisible): both lines on the map coloured by speed + V vs s + gain per type
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1250 820]);
ttl = getfield_or(opts, 'title', sprintf('Optimal driving - %s', getfield_or(track, 'event', 'track')));
ax1 = subplot(2, 2, [1 3], 'Parent', fig); hold(ax1, 'on');
nx = -sin(track.heading(:)'); ny = cos(track.heading(:)'); hw = track.width / 2;
plot(ax1, track.x + hw * nx, track.y + hw * ny, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.8);
plot(ax1, track.x - hw * nx, track.y - hw * ny, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.8);
plot(ax1, track.x, track.y, '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8);
scatter(ax1, trackRL.x, trackRL.y, 14, resRL.V * 3.6, 'filled');
cb = colorbar(ax1); cb.Label.String = 'speed on the racing line, km/h';
axis(ax1, 'equal'); grid(ax1, 'on'); box(ax1, 'on');
xlabel(ax1, 'x, m'); ylabel(ax1, 'y, m');
title(ax1, sprintf('%s: centreline %.2f s, racing line %.2f s (gain %.2f s, %.1f %%)', ttl, resC.lap_time, resRL.lap_time, out.gain_s, out.gainPct));
legend(ax1, {'lane edge', 'lane edge', 'centreline', 'racing line'}, 'Location', 'best');
ax2 = subplot(2, 2, 2, 'Parent', fig); hold(ax2, 'on');
plot(ax2, sC, resC.V * 3.6, '-', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.0);
plot(ax2, sC, resRL.V * 3.6, '-', 'Color', [0.85 0.25 0.10], 'LineWidth', 1.2);
lg = {'centreline', 'racing line'};
if ~isempty(out.transient)
    plot(ax2, sC, out.transient.V * 3.6, '-', 'Color', [0.10 0.45 0.85], 'LineWidth', 1.0);
    lg{end+1} = sprintf('transient driver (%.2f s)', out.lapTimeTransient_s);
end
grid(ax2, 'on'); xlabel(ax2, 'distance along the centreline, m'); ylabel(ax2, 'speed, km/h');
legend(ax2, lg, 'Location', 'best'); title(ax2, 'Speed vs distance');
ax3 = subplot(2, 2, 4, 'Parent', fig);
barh(ax3, byType.gain_s);
set(ax3, 'YTick', 1:height(byType), 'YTickLabel', cellstr(byType.type));
grid(ax3, 'on'); xlabel(ax3, 'time gained by the racing line, s');
title(ax3, 'Where the gain comes from (per feature type)');
out.fig = fig;
file = getfield_or(opts, 'file', '');
if ~isempty(file)
    [fdir, ~, ~] = fileparts(file);
    if ~isempty(fdir) && ~exist(fdir, 'dir'), mkdir(fdir); end
    print(fig, file, '-dpng', '-r130');
    out.file = file;
end

% ---- plain language
L = {};
L{end+1} = sprintf('Centreline lap %.2f s; racing line %.2f s: line choice alone is worth %.2f s (%.1f %%) to a perfect driver.', ...
    resC.lap_time, resRL.lap_time, out.gain_s, out.gainPct);
L{end+1} = sprintf('Line: method ''%s'', max offset %.2f m of %.2f m allowed (lane %.1f m, margin %.2f m = 0.3 m + half the car).', ...
    info.method, max(off), max(track.width / 2 - info.margin_m, 0), track.width, info.margin_m);
if info.fellBackToCentreline
    L{end+1} = 'No candidate line beat the centreline on this track - the centreline was kept (gain 0).';
end
for k = 1:min(3, height(byType))
    L{end+1} = sprintf('  %s (%d): %.2f s -> %.2f s, gain %.2f s.', byType.type(k), byType.count(k), byType.timeCentreline_s(k), byType.timeLine_s(k), byType.gain_s(k)); %#ok<AGROW>
end
if ~isempty(out.transient)
    L{end+1} = sprintf('Transient driver on the line: %.2f s, i.e. %.2f s slower than the QSS point mass (preview %.2f s, reaction %.2f s, handwheel %.0f deg/s, skill %.2f).', ...
        out.lapTimeTransient_s, out.driverLoss_s, out.transient.transient.summary.driverPreviewTime_s, ...
        out.transient.transient.summary.driverReactionDelay_s, out.transient.transient.summary.driverSteerRateMax_degps, ...
        out.transient.transient.summary.driverSkill);
end
L{end+1} = 'The QSS forward / backward passes are already the minimum-time speed profile on a fixed path; the line is the other half of optimal driving; the transient driver is how a human approximates both.';
out.lines = L;
end
