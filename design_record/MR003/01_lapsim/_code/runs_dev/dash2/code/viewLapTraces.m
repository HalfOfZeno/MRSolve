function V = viewLapTraces(out)
%VIEWLAPTRACES View payload of the import stage 'lapTraces' (stageLapTraces), schema 1 (20 Nov 2026): the scorer's laps
% with telemetry, plot-ready for the Lap & events page telemetry tab.
%   V = viewLapTraces(out)
% V .schema 1 .stage 'lapTraces' .specId .car .note .file .checkText
%   .laps  1 x n: .label ('accel' | 'skidpad' | 'autocross <course>' | 'endurance <course>') .event .slug .kind .weight
%          .lap_time_s .s .t .V .lat_g .long_g .throttle .brake .rpm .gear .x .y (columns; at most 4000 points: every
%          k-th point kept) .xySource .summary (n x 2 cellstr: quantity, value - simple statistics of the stored channels)
% Pure reshaping of out: no solver, scorer or file call (tests/app/test_viz_readonly.m).
V = struct('schema', 1, 'stage', 'lapTraces', 'specId', char(out.specId), 'car', char(out.car), 'note', char(out.note), ...
    'file', char(out.file), 'checkText', char(out.checkText));
ch = {'s', 't', 'V', 'lat_g', 'long_g', 'throttle', 'brake', 'rpm', 'gear', 'x', 'y'};
L = struct('label', {}, 'event', {}, 'slug', {}, 'kind', {}, 'weight', {}, 'lap_time_s', {}, 's', {}, 't', {}, 'V', {}, ...
    'lat_g', {}, 'long_g', {}, 'throttle', {}, 'brake', {}, 'rpm', {}, 'gear', {}, 'x', {}, 'y', {}, 'xySource', {}, 'summary', {});
for k = 1:numel(out.events)
    e = out.events(k); n = numel(e.s); st = max(1, ceil(n / 4000)); i = [1:st:n, n]; i = unique(i);
    r = struct('label', labelOf(e), 'event', char(e.event), 'slug', char(e.slug), 'kind', char(e.kind), 'weight', double(e.weight), ...
        'lap_time_s', double(e.lap_time_s));
    for c = ch, v = double(e.(c{1})(:)); r.(c{1}) = v(i); end
    r.xySource = char(e.xySource);
    dt = diff(double(e.t(:))); w = [dt; 0]; tt = sum(w);
    q = {'lap time (s)', sprintf('%.3f', e.lap_time_s); 'distance (m)', sprintf('%.1f', e.s(end) - e.s(1)); ...
        'top speed (km/h)', sprintf('%.1f', 3.6 * max(e.V)); 'lowest speed (km/h)', sprintf('%.1f', 3.6 * min(e.V)); ...
        'mean speed (km/h)', sprintf('%.1f', 3.6 * (e.s(end) - e.s(1)) / max(eps, e.t(end) - e.t(1))); ...
        'largest lateral (g)', sprintf('%.2f', max(abs(e.lat_g))); 'largest braking (g)', sprintf('%.2f', -min(e.long_g)); ...
        'largest acceleration (g)', sprintf('%.2f', max(e.long_g)); 'time at throttle >= 0.98 (%)', sprintf('%.1f', 100 * sum(w(e.throttle(:) >= 0.98)) / max(eps, tt)); ...
        'time braking > 0.05 (%)', sprintf('%.1f', 100 * sum(w(e.brake(:) > 0.05)) / max(eps, tt)); 'highest rpm', sprintf('%.0f', max(e.rpm)); ...
        'gears used', mat2str(unique(e.gear(:))'); 'track x / y', char(e.xySource)};
    if strcmp(r.event, 'autocross') || strcmp(r.event, 'endurance'), q = [q; {'course kind / weight', sprintf('%s / %.3g', r.kind, r.weight)}]; end %#ok<AGROW>
    r.summary = q;
    L(k) = r;
end
V.laps = L;
end

function s = labelOf(e)
s = char(e.event); if ~isempty(e.slug), s = [s ' ' char(e.slug)]; end
end
