function track = load_real_track(csvPath, opts)
%LOAD_REAL_TRACK A real FS/FSAE course from the MRSolve track library
% (tracks/data/<source>/<slug>.csv + .json) as a build_track.m-schema
% track struct, ready for lap_sim / build_ggv / the scoring ensemble.
%
%   track = load_real_track('data/fsg2023/fsg2023_layout.csv')
%   track = load_real_track(p, struct('asAutocross', true))   % closed loop run once from a standing start
%
%   opts.asAutocross  (default: true when the JSON discipline is autocross)
%                     run the course OPEN from a standing start: a closed
%                     loop gets its finish node at s = L, and a 0.30 m
%                     staging straight is added in front (timing_start_s,
%                     as generateRuleTrack does)
%   opts.width_m      lane width (default: measured median width from the
%                     JSON when present, else 3.0 m = FS 2027 D 6.1/D 7.1 minimum)
%   opts.staging_m    default 0.30
%
% CSV columns: s_m, kappa_1pm (+ = left; node i's value applies to the
% segment i -> i+1, exactly as build_track.m), x_m, y_m [, kappa_raw_1pm].
% Closed tracks: nodes s = 0 .. L-ds (ds wraps); open: s = 0 .. L.
% Returned fields: s, ds, kappa, closed, length, x, y, heading, width,
% timing_start_s, event, name, meta (the decoded JSON), source = 'real'.
if nargin < 2 || isempty(opts), opts = struct(); end
csvPath = char(csvPath);
A = readmatrix(csvPath, 'NumHeaderLines', 1);
jsonPath = [csvPath(1:end-4) '.json'];
meta = jsondecode(fileread(jsonPath));
s = A(:, 1)'; kap = A(:, 2)';
closed = logical(meta.closed);
L = meta.length_m;
isAX = strcmp(meta.discipline, 'autocross');
if isfield(opts, 'asAutocross'), isAX = opts.asAutocross; end
staging = 0.30; if isfield(opts, 'staging_m'), staging = opts.staging_m; end
w = 3.0;
if isfield(meta, 'width_m_median'), w = meta.width_m_median; end
if isfield(opts, 'width_m'), w = opts.width_m; end

if isAX
    if closed                                   % open the loop at s = 0: add the finish node
        s(end+1) = L; kap(end+1) = kap(1);
    end
    if staging > 0                              % staging straight in front (curvature 0)
        n0 = max(1, round(staging / 0.1));
        s = [(0:n0-1) * staging / n0, s + staging];
        kap = [zeros(1, n0), kap];
        L = L + staging;
    end
    closed = false;
end
track.s = s;
track.kappa = kap;
track.closed = closed;
track.length = L;
if closed
    track.ds = [diff(s), L - s(end)];
else
    track.ds = [diff(s), 0];
end
N = numel(s);
x = zeros(1, N); y = zeros(1, N); h = zeros(1, N);
for i = 2:N
    dth = kap(i-1) * track.ds(i-1);
    h(i) = h(i-1) + dth;
    x(i) = x(i-1) + track.ds(i-1) * cos(h(i-1) + dth/2);
    y(i) = y(i-1) + track.ds(i-1) * sin(h(i-1) + dth/2);
end
track.x = x; track.y = y; track.heading = h;     % re-integrated (plot frame starts heading +x)
track.width = w;
track.timing_start_s = isAX * staging;
track.event = meta.discipline;
track.name = meta.name;
track.meta = meta;
track.source = 'real';
if closed
    turn_deg = rad2deg(sum(track.kappa .* track.ds));
    track.closure_heading_error_deg = turn_deg - 360 * round(turn_deg / 360);
    xe = x(end) + track.ds(end) * cos(h(end) + kap(end) * track.ds(end) / 2);
    ye = y(end) + track.ds(end) * sin(h(end) + kap(end) * track.ds(end) / 2);
    track.closure_gap_m = hypot(xe - x(1), ye - y(1));
end
end
