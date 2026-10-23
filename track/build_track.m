function track = build_track(segments, ds_mesh, closed, transition_m)
%BUILD_TRACK Build a distance/curvature track model from a list of
% simple segments (straights and constant-radius corners), in the spirit
% of OpenTRACK's "shape" input mode.
%
%   track = build_track(segments, ds_mesh, closed)
%
%   segments : cell array of segment specs, each one of:
%       {'straight', length_m}
%       {'corner', radius_m, arc_deg}   radius_m > 0 = left-hand turn,
%                                       radius_m < 0 = right-hand turn
%   ds_mesh  : node spacing [m] (1-2 m recommended, per OpenTRACK guidance)
%   closed   : true for a closed circuit (Autocross/Endurance-style lap,
%              self-consistent start/finish speed); false for a
%              point-to-point run (Acceleration-style, starts at rest)
%   transition_m : OPTIONAL curvature transition length [m] (default 0).
%              Straight/arc segments meet with a STEP in curvature, so
%              braking ends exactly where a corner starts and acceleration
%              starts where it ends -- the car never brakes or accelerates
%              while cornering, and the combined (V, ay) envelope, trail
%              braking, equal-pressure braking and the differential's
%              corner-exit model never matter. A moving average of the
%              curvature over transition_m replaces each step with a
%              linear ramp (a clothoid-like entry/exit, the way a driver
%              winds the steering on and off) while keeping every
%              segment's total heading change (added 2026-09-24,
%              independent review R3-L3).
%
% Returns track.s (node distance), track.ds (segment length node i -> i+1,
% wrapping to node 1 if closed; an open track's last node is the finish at
% s = length, with ds = 0), track.kappa (signed curvature 1/m; node i's
% value applies to the segment i -> i+1),
% track.x, track.y (plan-view coordinates, heading starts at 0, for
% plotting only), track.closed, track.length.

if nargin < 3, closed = false; end
if nargin < 4 || isempty(transition_m), transition_m = 0; end

n_seg = numel(segments);
seg_length = zeros(1, n_seg);
seg_s   = cell(1, n_seg);
seg_kap = cell(1, n_seg);

for k = 1:n_seg
    seg = segments{k};
    switch lower(seg{1})
        case 'straight'
            L = seg{2};
            n = max(round(L/ds_mesh), 1);
            ds_local = L/n;
            seg_s{k}   = (0:n-1) * ds_local;
            seg_kap{k} = zeros(1, n);
        case 'corner'
            R = seg{2};
            arc_deg = seg{3};
            L = abs(R) * deg2rad(arc_deg);
            n = max(round(L/ds_mesh), 1);
            ds_local = L/n;
            seg_s{k}   = (0:n-1) * ds_local;
            seg_kap{k} = sign(R)/abs(R) * ones(1, n);
        otherwise
            error('build_track:badSegment', 'Unknown segment type "%s"', seg{1});
    end
    seg_length(k) = L;
end

s_nodes = [];
kappa_nodes = [];
for k = 1:n_seg
    base = sum(seg_length(1:k-1));
    s_nodes = [s_nodes, base + seg_s{k}]; %#ok<AGROW>
    kappa_nodes = [kappa_nodes, seg_kap{k}]; %#ok<AGROW>
end

if transition_m > 0
    % exact boxcar average of the piecewise-constant curvature over
    % transition_m, evaluated at each node's segment midpoint: with the
    % heading Theta(s) = integral of kappa (piecewise linear through the
    % segment ends), kappa_T(s) = (Theta(s + T/2) - Theta(s - T/2)) / T --
    % mesh-independent, and the total heading change is unchanged
    T = transition_m;
    kseg = zeros(1, n_seg);
    for k = 1:n_seg
        kseg(k) = seg_kap{k}(1);
    end
    sb = [0, cumsum(seg_length)];  Lt = sb(end);
    thb = [0, cumsum(kseg .* seg_length)];  thT = thb(end);
    if closed                                        % periodic extension, one lap each side
        sE = [sb(1:end-1) - Lt, sb(1:end-1), sb + Lt];
        tE = [thb(1:end-1) - thT, thb(1:end-1), thb + thT];
    else                                             % open: straight-line extension of the end curvatures
        sE = [-Lt, sb, 2*Lt];
        tE = [-kseg(1) * Lt, thb, thT + kseg(end) * Lt];
    end
    dsn = diff([s_nodes, Lt]);
    sm = s_nodes + dsn / 2;
    kappa_nodes = (interp1(sE, tE, sm + T/2) - interp1(sE, tE, sm - T/2)) / T;
end
if ~closed
    % open (point-to-point) track: add the FINISH node at s = length, so
    % the last segment is actually driven (nodes sit at segment starts;
    % without this an open 75 m run ended at 75 - ds_mesh -- review R1-L9).
    % Its curvature is carried over from the last segment (telemetry only).
    s_nodes(end+1) = sum(seg_length);
    kappa_nodes(end+1) = kappa_nodes(end);
end
track.s = s_nodes;
track.kappa = kappa_nodes;
track.closed = closed;
track.length = sum(seg_length);

N = numel(track.s);
ds = diff(track.s);
if closed
    ds_wrap = track.length - track.s(end);
    track.ds = [ds, ds_wrap];
else
    track.ds = [ds, 0];
end

% --- plan-view coordinates for plotting (heading starts pointing +x) ---
x = zeros(1, N); y = zeros(1, N); heading = zeros(1, N);
for i = 2:N
    dtheta = track.kappa(i-1) * track.ds(i-1);
    heading(i) = heading(i-1) + dtheta;
    x(i) = x(i-1) + track.ds(i-1) * cos(heading(i-1) + dtheta/2);
    y(i) = y(i-1) + track.ds(i-1) * sin(heading(i-1) + dtheta/2);
end
track.x = x;
track.y = y;
track.heading = heading;
% closure diagnostics (2026-09-24, review R2-L4): the lap simulation only
% uses s/ds/kappa, so a "closed" layout that does not close in the plane
% still gives correct lap times, but its plots/animation will show a gap.
if closed
    turn_deg = rad2deg(sum(track.kappa .* track.ds));          % total heading change over the lap
    track.closure_heading_error_deg = turn_deg - 360 * round(turn_deg / 360);
    xe = x(end) + track.ds(end) * cos(heading(end) + track.kappa(end) * track.ds(end) / 2);
    ye = y(end) + track.ds(end) * sin(heading(end) + track.kappa(end) * track.ds(end) / 2);
    track.closure_gap_m = hypot(xe - x(1), ye - y(1));
end

end
