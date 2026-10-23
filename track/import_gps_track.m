function [track, info] = import_gps_track(source, opts)
%IMPORT_GPS_TRACK Build a lap_sim-compatible track struct from REAL logged
%GPS coordinates -- a team's own data-acquisition log from an actual
%competition or test run, a phone GPS-logger app carried on foot around
%the course during a track walk, or any other real lat/lon trace of an
%actual venue -- instead of the procedural generator's synthetic shapes.
%
%   [track, info] = import_gps_track(source, opts)
%
%   source : EITHER a path to a plain delimited text file with (at least)
%            two numeric columns of GPS coordinates (comma, tab, or
%            whitespace delimited, no header row expected -- readmatrix
%            auto-detects the delimiter), OR an Nx2 numeric matrix of
%            coordinates already in memory. Only column 1 & 2 are read;
%            extra columns (timestamp, elevation, speed, ...) are
%            ignored. GPX/KML XML files are NOT parsed by this function
%            (see "SCOPE" below) -- export to a plain lat/lon CSV or TXT
%            first (most logger apps and DAQ tools can do this).
%   opts   : OPTIONAL struct, all fields optional:
%              .format        - 'lonlat' (default -- column 1 = longitude,
%                                column 2 = latitude; matches common GPS
%                                logger exports and NMEA-derived files) or
%                                'latlon' (column order swapped)
%              .width_m       - track corridor width [m] for
%                                plotting/animation and the racing-line
%                                optimizer's track-limit constraint (a
%                                GPS trace is a single centerline path
%                                with no width information of its own --
%                                this MUST be supplied; default 3.5 m,
%                                matching the FSAE Autocross rule minimum)
%              .close_loop    - true (default) to treat the trace as one
%                                closed lap and stitch the end back to the
%                                start (see "LOOP CLOSURE" below); false
%                                for a point-to-point / open trace
%              .close_search_start_frac - fraction (0-1) of the total raw
%                                path length to travel before starting to
%                                search for a return-to-start point, so
%                                the very first few logged points (still
%                                near the start line) aren't mistaken for
%                                the finish (default 0.5)
%              .close_max_gap_m - if the best candidate closing point is
%                                farther than this from the start, a
%                                WARNING is issued (not an error) since
%                                GPS accuracy and a slightly different
%                                entry/exit line both widen this gap
%                                naturally; the closure is still applied
%                                to the best candidate found (default 15)
%              .ds_mesh       - node spacing of the returned track [m]
%                                (default 1.0)
%              .smoothing_m   - FIXED smoothing cutoff wavelength along
%                                the track [m]; [] (default) = choose it
%                                from the data (generalised cross-
%                                validation) -- see step 4 below
%              .gps_noise_m   - optional 1-sigma position noise of the
%                                logger [m]; if given (and smoothing_m is
%                                []), the smoothing is set so the residual
%                                matches it -- more robust than cross-
%                                validation when the noise is correlated
%                                in time (typical of GPS drift)
%              .min_smoothing_m / .max_smoothing_m - bounds on the
%                                automatic cutoff wavelength [m]
%                                (defaults 3 / 80). Raise min_smoothing_m
%                                for a noisy phone logger; features shorter
%                                than the cutoff (e.g. a 9 m hairpin at a
%                                30 m cutoff) are rounded off.
%              .min_radius_m  - hard curvature clamp [m] guarding against
%                                any remaining noise spikes (default 3.0
%                                -- tighter than the procedural
%                                generator's 4.5 m rule-derived floor,
%                                since a REAL track/venue may legitimately
%                                have a tighter corner than the rules'
%                                nominal hairpin minimum; raise this if
%                                you know the true venue has no corner
%                                that tight and want stricter clamping)
%              .verbose       - print loop-closure/smoothing diagnostics
%                                (default true)
%
%   track  : struct with the SAME schema as generate_procedural_track.m
%            and build_track.m (s, kappa, ds, closed, length, x, y,
%            heading, width), so it plugs into lap_sim / build_ggv /
%            optimize_racing_line / every plotting and animation function
%            completely unchanged -- PLUS provenance fields so a plot
%            title or report can honestly state where the geometry came
%            from: track.source = 'gps_import', track.source_file (if a
%            file path was given), track.n_raw_points, track.gen_opts
%            (the fully-resolved options used).
%   info   : diagnostics struct: n_raw_points, raw_length_m (before
%            trimming), closure_gap_m (distance between the trace's first
%            point and the point it was closed against), n_trimmed_points
%            (raw points discarded after the closure point, e.g. a
%            pit-in tail), resampled_length_m.
%
% WHY THIS FUNCTION EXISTS -- THE STATE OF REAL FSAE TRACK DATA:
% Unlike a permanent racing circuit (Silverstone, Spa, ...), an FSAE
% Autocross or Endurance course is a fresh layout of pylons/cones set up
% on a paved lot or infield at each competition and torn down afterward.
% No competition organizer (SAE, FSG, FS UK, ...) publishes an official
% GPS/CAD file of a given year's course, and there is no centralized
% public archive of past layouts -- confirmed by search before writing
% this function: what exists instead is scattered, informal, per-team
% data (e.g. a car's own data-acquisition GPS log from a competition or
% test run, occasionally shared by individual teams in their own
% repositories). So "add historic circuits from previous events" cannot
% mean pulling from an official database, because none exists. What IS
% real and buildable is exactly what this function does: take an actual
% logged GPS trace -- from this team's own car, or any other real trace
% the team obtains -- and turn it into a simulate-able track. That is
% also precisely what OpenLAP/OpenTRACK (the tool this whole project is
% modeled on) means by its "logged data" track-generation mode, as
% opposed to its "segments" (hand-specified straights/corners) mode.
% Two realistic paths to get a REAL trace into this function:
%   1. The team's own data-acquisition system, if it logs GPS (many FSAE
%      cars' DAQ units do) -- export a lap's lat/lon stream to CSV/TXT.
%   2. A phone GPS-logger app (many are free) carried on foot around a
%      course during a track walk, or around a fixed permanent venue's
%      paved area (e.g. the skidpad/handling pad at a team's home track
%      or a competition venue) -- export to CSV/TXT the same way.
% A single real example file was located during development (a 2019
% Tampere Formula Student team's own GPS log, published in a small public
% GitHub repository, github.com/Rasori/GPS2curv, file Toijala.txt) as
% evidence this workflow is exactly what real teams already do -- it was
% NOT bundled into this codebase or used to generate a demo track here,
% specifically because reproducing ~280 rows of GPS coordinates through
% an AI web-fetch summary risked silently corrupting a handful of digits
% and calling the result "real data" would then be dishonest; download it
% directly from that repository (or supply your own log) to try this
% function on genuine logged data.
%
% LOOP CLOSURE: a real GPS trace of a closed lap almost never starts and
% ends at exactly the same (x,y) -- GPS fixes have position noise
% (typically a few meters), and a driver's or walker's exact entry/exit
% line at the start/finish rarely repeats exactly either. This function
% searches the trace (after skipping close_search_start_frac of its
% length, so it can't match trivially near the very start) for the point
% that comes closest back to the first point, trims everything after that
% (which is usually a "cooldown"/pit-in tail, not part of the lap), and
% then treats the trimmed sequence as spatially periodic -- exactly the
% same closure convention generate_procedural_track.m uses for its own
% (clean, spline-generated) closed loops.
%
% SCOPE / LIMITATIONS:
%   - Plain delimited text/CSV only. No GPX/KML XML parsing (add an XML
%     preprocessing step feeding this function's Nx2-matrix input mode if
%     that is needed -- MATLAB's gpxread, where the Mapping Toolbox is
%     available, is the natural place to plug that in).
%   - The lat/lon -> local (x,y) meters conversion is a simple
%     equirectangular (flat-Earth) projection anchored at the trace's own
%     mean latitude -- accurate to a small fraction of a percent over the
%     few-hundred-meter to low-kilometer scale of an FSAE track, but NOT
%     a general-purpose geodesy tool.
%   - Elevation/banking is not read or modeled (matches this whole
%     codebase's point-mass, flat-track assumption everywhere else).
%   - Track WIDTH is not something a single-line GPS trace can tell you
%     -- opts.width_m is a flat assumption, not derived from the data.
%
% See also: generate_procedural_track.m (synthetic tracks), build_track.m
% (hand-specified segment lists), demo_racing_line.m, lap_sim.m.

if nargin < 2 || isempty(opts)
    opts = struct();
end
d = struct( ...
    'format', 'lonlat', ...
    'width_m', 3.5, ...
    'close_loop', true, ...
    'close_search_start_frac', 0.5, ...
    'close_max_gap_m', 15, ...
    'ds_mesh', 1.0, ...
    'smoothing_m', [], ...
    'gps_noise_m', [], ...
    'min_smoothing_m', 3, ...
    'max_smoothing_m', 80, ...
    'min_radius_m', 3.0, ...
    'verbose', true);
fn = fieldnames(d);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = d.(fn{i});
    end
end

%% --- 1. Load raw coordinates ---
source_file = '';
if ischar(source) || isstring(source)
    source_file = char(source);
    raw = readmatrix(source_file);
else
    raw = source;
end
if size(raw, 2) < 2
    error('import_gps_track:badInput', ...
        'source must have at least 2 columns (got %d) -- expected (lon,lat) or (lat,lon) pairs.', size(raw, 2));
end
raw = raw(:, 1:2);
raw = raw(all(isfinite(raw), 2), :);   % drop any NaN/blank rows
n_raw = size(raw, 1);
if n_raw < 10
    error('import_gps_track:tooFewPoints', ...
        'Only %d valid coordinate rows found -- need at least ~10 for a usable track.', n_raw);
end

switch lower(opts.format)
    case 'lonlat'
        lon = raw(:, 1); lat = raw(:, 2);
    case 'latlon'
        lat = raw(:, 1); lon = raw(:, 2);
    otherwise
        error('import_gps_track:badFormat', 'opts.format must be ''lonlat'' or ''latlon'', got ''%s''.', opts.format);
end

%% --- 2. Lat/lon (deg) -> local East-North-Up meters, equirectangular approx ---
R_earth = 6371000;              % mean Earth radius [m] -- adequate at track scale
lat0 = mean(lat) * pi/180;
lon0 = mean(lon) * pi/180;
x_raw = (R_earth * cos(lat0) * (lon*pi/180 - lon0))';
y_raw = (R_earth * (lat*pi/180 - lat0))';

d_raw = hypot(diff(x_raw), diff(y_raw));
s_raw = [0, cumsum(d_raw)];
raw_length_m = s_raw(end);

%% --- 3. Loop closure: find the best return-to-start point ---
n_trimmed_points = 0;
closure_gap_m = NaN;
if opts.close_loop
    skip_dist = opts.close_search_start_frac * raw_length_m;
    search_from = find(s_raw >= skip_dist, 1, 'first');
    if isempty(search_from) || search_from >= n_raw
        search_from = round(n_raw/2);
    end
    dist_to_start = hypot(x_raw(search_from:end) - x_raw(1), y_raw(search_from:end) - y_raw(1));
    [closure_gap_m, rel_idx] = min(dist_to_start);
    close_idx = search_from + rel_idx - 1;

    if closure_gap_m > opts.close_max_gap_m
        warning('import_gps_track:looseClosure', ...
            ['Best loop-closure point is %.1f m from the start (> close_max_gap_m = %.1f m). ' ...
             'Proceeding anyway -- inspect the resulting track plot; a large gap usually means ' ...
             'either the trace never actually completes a lap, or opts.close_search_start_frac ' ...
             'needs adjusting.'], closure_gap_m, opts.close_max_gap_m);
    end

    n_trimmed_points = n_raw - close_idx;
    % fractional lap period (in fix-index units): where the path passes the
    % start point, between fixes close_idx-1 .. close_idx+1 -- used in
    % step 4 to resample one lap onto a seam-free uniform index grid
    period = close_idx - 1;
    bestd = inf;
    for c0 = max(close_idx - 1, 1) : min(close_idx, numel(x_raw) - 1)
        ax = x_raw(c0); ay = y_raw(c0); bx = x_raw(c0+1); by = y_raw(c0+1);
        L2 = (bx - ax)^2 + (by - ay)^2;
        f = 0;
        if L2 > 0, f = min(max(((x_raw(1) - ax)*(bx - ax) + (y_raw(1) - ay)*(by - ay)) / L2, 0), 1); end
        dd = hypot(ax + f*(bx - ax) - x_raw(1), ay + f*(by - ay) - y_raw(1));
        if dd < bestd, bestd = dd; period = c0 - 1 + f; end
    end
    x_keep = x_raw(1:min(close_idx + 1, end));  y_keep = y_raw(1:min(close_idx + 1, end));
    x_raw = x_raw(1:close_idx);
    y_raw = y_raw(1:close_idx);
    if opts.verbose
        fprintf('import_gps_track: closed loop at point %d/%d (gap %.2f m), trimmed %d trailing point(s).\n', ...
            close_idx, n_raw, closure_gap_m, n_trimmed_points);
    end
end

%% --- 4. Smooth the path (penalised least squares, automatic strength) ---
% REWRITTEN 2026-09-24 (independent review R3-L1). The previous version
% resampled the raw fixes along their own NOISY arc length and then took
% curvature by finite differences after 5-6 m moving averages; GPS noise
% of 1-2 m (typical, see header) inflated the length by up to 4x and the
% lap time by 65-400%, and denser logging made it worse. Now:
%  (a) x and y are smoothed as functions of the fix INDEX with a
%      Whittaker smoother (penalty on 3rd differences; exactly periodic for
%      a closed lap, via FFT) -- the parameterisation no longer depends on
%      the noisy distances;
%  (b) the smoothing strength is chosen from the data by generalised
%      cross-validation (or, if opts.gps_noise_m is given, so the residual
%      matches that noise level), bounded by opts.min_smoothing_m /
%      opts.max_smoothing_m (cutoff wavelengths along the track);
%  (c) curvature is evaluated ANALYTICALLY from the smooth curve
%      (kappa = (x'y'' - y'x'')/|r'|^3, trigonometric interpolation for a
%      closed lap, cubic spline for an open trace) and the arc length is
%      that of the smoothed curve.
if opts.close_loop
    % seam-free lap: resample the fixes (linearly, in INDEX space) onto
    % round(period) equal steps covering exactly one lap, so the periodic
    % smoother does not see a half-step "kink" where the lap closes
    nLap = max(round(period), 16);
    tLap = 1 + (0:nLap-1) * (period / nLap);
    x_raw = interp1(1:numel(x_keep), x_keep, tLap, 'linear', 'extrap');
    y_raw = interp1(1:numel(y_keep), y_keep, tLap, 'linear', 'extrap');
end
n = numel(x_raw);
pOrd = 3;                                            % penalty order
% typical fix spacing [m], from chords over kc fixes so that position noise
% (which inflates every one-step chord) barely biases it
kc = max(1, min(10, floor(n / 20)));
spacing = median(hypot(x_raw(1+kc:end) - x_raw(1:end-kc), y_raw(1+kc:end) - y_raw(1:end-kc))) / kc;
lamOf = @(Lc) (max(Lc, 1e-6) / spacing / (2*pi)) .^ (2*pOrd);   % cutoff wavelength [m] -> lambda
lamGrid = logspace(log10(lamOf(opts.min_smoothing_m)), log10(lamOf(opts.max_smoothing_m)), 60);

if opts.close_loop
    kk = [0:ceil(n/2)-1, -floor(n/2):-1];
    mu = (2 * sin(pi * kk / n)) .^ (2*pOrd);
    Xf = fft(x_raw);  Yf = fft(y_raw);
    P2 = (abs(Xf).^2 + abs(Yf).^2) / n;              % Parseval: residual power per mode
    rssOf = @(lam) sum(((lam * mu ./ (1 + lam * mu)).^2) .* P2);
    trOf  = @(lam) sum(1 ./ (1 + lam * mu));
else
    D = diff(speye(n), pOrd);  DtD = D' * D;
    muP = (2 * sin(pi * (0:n-1) / (2*n))) .^ (2*pOrd);   % open-chain eigenvalue approximation for the trace
    smoothOpen = @(lam, v) (speye(n) + lam * DtD) \ v(:);
    rssOf = @(lam) sum((x_raw(:) - smoothOpen(lam, x_raw)).^2 + (y_raw(:) - smoothOpen(lam, y_raw)).^2);
    trOf  = @(lam) sum(1 ./ (1 + lam * muP));
end
rss = arrayfun(rssOf, lamGrid);  tr = arrayfun(trOf, lamGrid);
if isempty(opts.smoothing_m)
    gam = 1.4;                                       % "robust" GCV inflation (Cummins et al. 2001):
    usable = (n - gam * tr) >= 0.02 * n;             % curbs GCV's tendency to under-smooth
    if isempty(opts.gps_noise_m)
        score = rss ./ (n - gam * tr).^2;                % generalised cross-validation
    else
        score = abs(rss ./ (2*(n - tr)) - opts.gps_noise_m^2);   % residual variance = noise^2
    end
    score(~usable) = inf;
    [~, kBest] = min(score);
    lambda = lamGrid(kBest);
else
    lambda = lamOf(opts.smoothing_m);                     % fixed, user-chosen cutoff wavelength
end
cutoff_m = 2*pi * spacing * lambda^(1/(2*pOrd));

%% --- 5. Evaluate the smooth curve finely, arc length, uniform resample ---
if opts.close_loop
    H = 1 ./ (1 + lambda * mu);
    M = max(16 * n, 4096);                               % fine evaluation points over one lap
    tf = (0:M-1) * (n / M);                              % parameter = fix index
    [xf, dxf, ddxf] = trigEval(H .* Xf, kk, n, M);
    [yf, dyf, ddyf] = trigEval(H .* Yf, kk, n, M);
else
    xs = smoothOpen(lambda, x_raw)';  ys = smoothOpen(lambda, y_raw)';
    ppx = spline(1:n, xs);  ppy = spline(1:n, ys);
    M = max(16 * n, 4096);
    tf = linspace(1, n, M);
    [xf, dxf, ddxf] = ppEval(ppx, tf);
    [yf, dyf, ddyf] = ppEval(ppy, tf);
end
speed = hypot(dxf, dyf);
kappa_f = (dxf .* ddyf - dyf .* ddxf) ./ max(speed, eps).^3;
if opts.close_loop
    s_f = [0, cumsum(0.5 * (speed(1:end-1) + speed(2:end)) .* diff(tf))];
    total_len = s_f(end) + 0.5 * (speed(end) + speed(1)) * (n - tf(end));   % wrap segment
    N = max(round(total_len / opts.ds_mesh), 16);
    s_nodes = (0:N-1) * (total_len / N);
else
    s_f = [0, cumsum(0.5 * (speed(1:end-1) + speed(2:end)) .* diff(tf))];
    total_len = s_f(end);
    N = max(round(total_len / opts.ds_mesh), 16);
    s_nodes = linspace(0, total_len, N + 1);             % open: keep the finish node
end
x = interp1(s_f, xf, s_nodes, 'linear', 'extrap');
y = interp1(s_f, yf, s_nodes, 'linear', 'extrap');
kappa_nodes = interp1(s_f, kappa_f, s_nodes, 'linear', 'extrap');
heading_nodes = interp1(s_f, unwrap(atan2(dyf, dxf)), s_nodes, 'linear', 'extrap');

%% --- 6. Curvature clamp and segment lengths ---
kappa_max = 1 / opts.min_radius_m;
kappa = max(min(kappa_nodes, kappa_max), -kappa_max);
if opts.close_loop
    ds = [diff(s_nodes), total_len - s_nodes(end)];
else
    ds = [diff(s_nodes), 0];
end
edge_heading = heading_nodes;

%% --- 7. Assemble the track struct (same schema as build_track.m /
%%        generate_procedural_track.m) ---
track = struct();
track.s        = s_nodes;
track.kappa    = kappa;
track.ds       = ds;
track.closed   = opts.close_loop;
track.length   = sum(ds);
track.x        = x;
track.y        = y;
track.heading  = edge_heading;
track.width    = opts.width_m;
track.gen_opts = opts;
track.source      = 'gps_import';
track.source_file = source_file;
track.n_raw_points = n_raw;

%% --- 8. Diagnostics ---
info = struct();
info.n_raw_points       = n_raw;
info.raw_length_m       = raw_length_m;
info.closure_gap_m      = closure_gap_m;
info.n_trimmed_points   = n_trimmed_points;
info.resampled_length_m = track.length;
info.smoothing_lambda   = lambda;
info.smoothing_cutoff_m = cutoff_m;     % effective cutoff wavelength along the track
info.fix_spacing_m      = spacing;

if opts.verbose
    fprintf('import_gps_track: %d raw points (%.0f m) -> %d resampled nodes (%.0f m), ds=%.2f m, smoothing cutoff %.1f m\n', ...
        n_raw, raw_length_m, numel(track.s), track.length, opts.ds_mesh, cutoff_m);
    kmax = max(abs(kappa));
    if kmax < 1e-6, rmin_str = 'none (straight)'; else, rmin_str = sprintf('%.1f m', 1/kmax); end
    fprintf('  curvature range: [%.4f, %.4f] 1/m  (min radius seen: %s)\n', ...
        min(kappa), max(kappa), rmin_str);
end

end

function [v, dv, ddv] = trigEval(C, kk, n, M)
% value and first/second derivatives (w.r.t. the fix index) of the
% trigonometric interpolant with FFT coefficients C, at M points per period
w = 2*pi * kk / n;
pad = @(c) placeModes(c, kk, M);
v   = real(ifft(pad(C)))                * (M / n);
dv  = real(ifft(pad(1i * w .* C)))      * (M / n);
ddv = real(ifft(pad(-(w.^2) .* C)))     * (M / n);
end

function out = placeModes(c, kk, M)
% put the n FFT modes (ordered as kk) into an M-point spectrum (zero padding)
out = zeros(1, M);
idx = mod(kk, M) + 1;
out(idx) = c;
end

function [v, dv, ddv] = ppEval(pp, t)
% cubic-spline value and derivatives at t (no toolbox needed)
[brk, co, L, ord] = unmkpp(pp);
v = ppval(pp, t);
d1 = mkpp(brk, co(:, 1:ord-1) .* repmat(ord-1:-1:1, L, 1));
dv = ppval(d1, t);
[b1, c1, L1, o1] = unmkpp(d1);
d2 = mkpp(b1, c1(:, 1:o1-1) .* repmat(o1-1:-1:1, L1, 1));
ddv = ppval(d2, t);
end
